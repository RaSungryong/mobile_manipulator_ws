#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Top-speed test of the mobile base — the KTL item 3 run (2026-12-10).

User's definition (docs/ktl_mobilerobot_test/05_decisions_kr.md D-05, D-06):
the robot is put at a start point by hand, the script is started, the base
accelerates in a straight line, starts decelerating the moment the top
speed is reached and stops safely. First at a low top speed, raised in
steps only while nothing goes wrong.

Why this is not `MobileController.drive_distance`: that move is capped at
`max_linear_speed` (0.1 m/s), ramps at `linear_accel` (0.05 m/s^2) and
commands no angular velocity at all, so nothing holds the heading — 1 deg
of drift over 5 m is 9 cm. This module is a separate, test-only motion
with its own limits (`robot.yaml robot.speed_test`); the ordinary
navigation settings are not touched by it.

It runs INSIDE mobile_node (`/mobile/move_cmd` type `speed_test`), through
the controller's own `_publish_vel` — mobile_node stays the sole publisher
of /cmd_vel.

The run
-------
    accel   the COMMAND ramps at `accel` toward target * (1 + cmd_margin)
            until the MEASURED speed has reached the target. The command is
            not the criterion: the base executes it late (0.08-0.25 s
            measured for the drive at low speed, never measured at speed)
            and a wheel-radius error scales it, so "commanded 1.0" is not
            "ran 1.0".
    hold    optional (`hold_s`, default 0): keep the command for that long.
    decel   the command ramps down at `decel` to zero.
    settle  zero command until the measured speed is ~0 (the base still
            executes the tail of the commands), then the result.

Measured speed = odometry distance / time: the along-track distance of
/odom over `speed_window_s` (0.2 s), from the driver's own message stamps.
It trails the true speed by half the window while accelerating, so the
peak it reports is never above what the base ran. /odom's twist is
recorded beside it. Both come from the wheel encoders — a tape measure
over the travelled distance is the independent check of their scale.

Ends without reaching the target (result ok = False, no abort):
    not_reached     the command sat at its ceiling for `hold_max_s`
    distance_limit  stopping from here would use up `max_distance_m`
    time_limit

Aborts
------
    hard (zero command at once): stop requested (STOP ALL, /mobile/cancel,
        /mobile/stop, a new TASK, the e-stop edge), /odom older than
        `odom_stale_s`, /odom not advancing while commanded, shutdown.
    soft (ramp down at `abort_decel_mps2`): heading off by more than
        `yaw_abort_deg`, off the start line by more than `lateral_abort_m`,
        measured speed above `overspeed_factor` x target. Checked while
        decelerating too: a run that reached its speed and then left the
        line is braked harder and reported as aborted, not as a pass.
After either, the loop keeps recording until the base is at rest, so the
log shows how far it travelled after the stop — the stopping distance at
that speed, which nobody had measured before these runs.

Heading hold: start heading and start line from /odom; a yaw reference
proportional to the lateral offset (bounded), a PI loop on yaw (the
integral answers a wheel imbalance, which is a constant turn rate), angular
rate bounded. Gains are low on purpose — the base executes angular
commands ~0.55 s late.
"""

import collections
import csv
import math
import os
import time

import rospy

DEFAULTS = {
    'enabled': False,           # robot.yaml must switch the feature on
    'max_speed_mps': 1.0,       # highest TARGET accepted
    'min_speed_mps': 0.05,
    'default_accel_mps2': 0.3,
    'min_accel_mps2': 0.05,
    'max_accel_mps2': 0.6,
    'max_distance_m': 8.0,      # highest travel budget accepted
    'cmd_margin': 0.10,         # command ceiling = target * (1 + this)
    'hold_max_s': 2.0,          # command at the ceiling this long -> not_reached
    'hold_s_max': 3.0,          # longest hold at speed a request may ask for
    'margin_s': 1.0,            # time at speed allowed for in the distance estimate
    'latency_s': 0.3,           # command -> motion delay assumed when braking
    'rate_hz': 50.0,
    'speed_window_s': 0.2,
    'confirm_samples': 2,       # consecutive odom samples at/above the target
    'odom_stale_s': 0.3,
    'yaw_abort_deg': 5.0,
    'lateral_abort_m': 0.15,
    'overspeed_factor': 1.25,
    'stall_grace_s': 1.5,
    'stall_eps_m': 0.01,
    'stall_min_cmd_mps': 0.10,
    'abort_decel_mps2': 1.0,
    'k_yaw': 1.0,               # 1/s
    'k_yaw_i': 0.4,             # 1/s^2 — integral on the yaw error: a wheel
                                # imbalance is a CONSTANT turn rate, which a
                                # P loop alone answers with a constant offset
    'yaw_i_max_radps': 0.1,     # bound on the integral's share of the rate
    'k_lat': 0.5,               # rad/m
    'yaw_ref_max_deg': 3.0,
    'max_angular_radps': 0.3,
    'steer_min_cmd_mps': 0.05,  # no steering below this command (no pivot at rest)
    'settle_speed_mps': 0.02,
    'settle_s': 0.5,
    'settle_timeout_s': 5.0,
    'start_still_mps': 0.01,
}

CSV_COLS = ['t_s', 'phase', 'cmd_v', 'cmd_w', 'v_meas', 'v_twist', 's_m',
            'lateral_m', 'yaw_err_deg', 'odom_age_s']


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def limits_from_cfg(cfg):
    """The `robot.speed_test` block of robot.yaml over DEFAULTS."""
    block = ((cfg or {}).get('robot', {}) or {}).get('speed_test', {}) or {}
    lim = dict(DEFAULTS)
    for k, v in block.items():
        if k in lim and v is not None:
            lim[k] = type(DEFAULTS[k])(v) if not isinstance(DEFAULTS[k], bool) else bool(v)
    return lim


def required_distance(speed, accel, decel, margin_s=1.0, hold_s=0.0):
    """Travel a run to `speed` needs: accelerate, `hold_s` + `margin_s` at
    speed, decelerate."""
    return (speed * speed / (2.0 * accel) + speed * speed / (2.0 * decel)
            + speed * (margin_s + hold_s))


class Plan:
    """A validated request."""

    def __init__(self, speed, accel, decel, max_distance_m, hold_s, need_m):
        self.speed = speed
        self.accel = accel
        self.decel = decel
        self.max_distance_m = max_distance_m
        self.hold_s = hold_s
        self.need_m = need_m

    def as_dict(self):
        return {'target_mps': self.speed, 'accel_mps2': self.accel,
                'decel_mps2': self.decel, 'max_distance_m': self.max_distance_m,
                'hold_s': self.hold_s, 'need_m': round(self.need_m, 3)}


def make_plan(req, lim):
    """Request dict -> Plan. Raises ValueError with the reason."""
    if not lim['enabled']:
        raise ValueError("speed_test.enabled is false in robot.yaml")
    try:
        speed = float(req['speed'])
    except Exception:
        raise ValueError("a speed test needs 'speed' [m/s]")
    if not math.isfinite(speed) or speed <= 0:
        raise ValueError(f"speed {speed} — forward only, must be > 0")
    if speed < lim['min_speed_mps'] or speed > lim['max_speed_mps'] + 1e-9:
        raise ValueError(f"speed {speed:.2f} m/s is outside "
                         f"{lim['min_speed_mps']:.2f} .. {lim['max_speed_mps']:.2f} "
                         "(robot.yaml speed_test)")
    accel = float(req.get('accel') or lim['default_accel_mps2'])
    decel = float(req.get('decel') or accel)
    for name, a in (('accel', accel), ('decel', decel)):
        if not (lim['min_accel_mps2'] - 1e-9 <= a <= lim['max_accel_mps2'] + 1e-9):
            raise ValueError(f"{name} {a:.2f} m/s^2 is outside "
                             f"{lim['min_accel_mps2']:.2f} .. {lim['max_accel_mps2']:.2f}")
    hold_s = float(req.get('hold_s') or 0.0)
    if hold_s < 0 or hold_s > lim['hold_s_max']:
        raise ValueError(f"hold_s {hold_s:.1f} is outside 0 .. {lim['hold_s_max']:.1f}")
    if req.get('max_distance_m') in (None, ''):
        raise ValueError("a speed test needs 'max_distance_m' — the travel "
                         "the free floor ahead allows")
    max_d = float(req['max_distance_m'])
    if max_d <= 0 or max_d > lim['max_distance_m'] + 1e-9:
        raise ValueError(f"max_distance_m {max_d:.2f} is outside 0 .. "
                         f"{lim['max_distance_m']:.2f}")
    need = required_distance(speed, accel, decel, lim['margin_s'], hold_s)
    if need > max_d:
        raise ValueError(f"{speed:.2f} m/s at {accel:.2f} / {decel:.2f} m/s^2 needs "
                         f"about {need:.2f} m, the budget is {max_d:.2f} m")
    return Plan(speed, accel, decel, max_d, hold_s, need)


def _write_csv(path, rows):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    tmp = path + '.tmp'
    with open(tmp, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(CSV_COLS)
        w.writerows(rows)
    os.replace(tmp, path)


def run(ctrl, plan, lim, log_dir=None):
    """Execute one run on `ctrl` (a MobileController). Returns
    (ok, message, detail). ok is True only when the measured speed reached
    the target and the run ended by itself."""
    what = f"speed test {plan.speed:.2f} m/s"
    detail = dict(plan.as_dict())
    detail.update({'reached': False, 'end_reason': 'refused', 'aborted': False})

    why = ctrl._manual_begin(what)
    if why:
        return False, why, detail
    if getattr(ctrl, 'odom_msg_stamp', None) is None:
        return False, f"{what} refused — no /odom message stamp yet", detail
    if ctrl.odom_v is not None and abs(ctrl.odom_v) > lim['start_still_mps']:
        return False, f"{what} refused — the base is moving ({ctrl.odom_v:+.3f} m/s)", detail

    hz = float(lim['rate_hz'])
    dt = 1.0 / hz
    rate = rospy.Rate(hz)
    x0, y0, th0 = float(ctrl.odom_x), float(ctrl.odom_y), float(ctrl.current_theta)
    c0, s0 = math.cos(th0), math.sin(th0)
    target = plan.speed
    v_ceiling = target * (1.0 + lim['cmd_margin'])
    time_limit = v_ceiling / plan.accel + lim['hold_max_s'] + plan.hold_s + 3.0
    yaw_ref_max = math.radians(lim['yaw_ref_max_deg'])

    samples = collections.deque()           # (odom stamp, along-track m)
    rows = []
    t_begin = rospy.Time.now().to_sec()
    phase = 'accel'
    end_reason = None
    reached = False
    aborted = False
    hard = False
    v_cmd = 0.0
    decel_rate = plan.decel
    confirm = 0
    last_stamp = None
    t_ceiling = None
    t_reached = None
    t_settle = None
    t_still = None
    s_at_decel = None
    v_cmd_at_decel = None
    stall_ref_s = 0.0
    stall_since = t_begin
    peak = {'v': 0.0, 'twist': 0.0, 'cmd': 0.0, 'lat': 0.0, 'yaw': 0.0, 't': None}
    s = e = yaw_err = 0.0
    v_meas = 0.0
    w_i = 0.0                                # integral part of the yaw loop

    def start_decel(reason, rate_mps2):
        nonlocal phase, end_reason, decel_rate, s_at_decel, v_cmd_at_decel
        if end_reason is None:
            end_reason = reason
        if phase in ('accel', 'hold'):
            phase = 'decel'
            decel_rate = rate_mps2
            s_at_decel = s
            v_cmd_at_decel = v_cmd

    rospy.loginfo(f"[SpeedTest] {what}: accel {plan.accel:.2f}, decel {plan.decel:.2f} m/s^2, "
                  f"budget {plan.max_distance_m:.2f} m (needs ~{plan.need_m:.2f} m)")

    while True:
        now = rospy.Time.now().to_sec()
        t = now - t_begin
        odom_age = now - ctrl.odom_stamp.to_sec()

        # ---- measurement ---------------------------------------------------
        dx, dy = float(ctrl.odom_x) - x0, float(ctrl.odom_y) - y0
        s = dx * c0 + dy * s0
        e = -dx * s0 + dy * c0                       # + = left of the start line
        yaw_err = _wrap(float(ctrl.current_theta) - th0)
        stamp = float(ctrl.odom_msg_stamp)
        fresh = stamp != last_stamp
        if fresh:
            last_stamp = stamp
            samples.append((stamp, s))
            while len(samples) > 2 and stamp - samples[1][0] >= lim['speed_window_s']:
                samples.popleft()
        if len(samples) >= 2 and samples[-1][0] - samples[0][0] >= 0.5 * lim['speed_window_s']:
            v_meas = (samples[-1][1] - samples[0][1]) / (samples[-1][0] - samples[0][0])
        else:
            v_meas = 0.0
        v_twist = float(ctrl.odom_v) if ctrl.odom_v is not None else float('nan')
        if v_meas > peak['v']:
            peak['v'], peak['t'] = v_meas, t
        if not math.isnan(v_twist):
            peak['twist'] = max(peak['twist'], v_twist)
        peak['lat'] = max(peak['lat'], abs(e))
        peak['yaw'] = max(peak['yaw'], abs(yaw_err))

        # ---- hard aborts ---------------------------------------------------
        if not hard:
            reason = None
            if rospy.is_shutdown():
                reason = 'shutdown'
            elif ctrl.stop_requested:
                reason = 'stop_requested'
            elif odom_age > lim['odom_stale_s']:
                reason = 'odom_stale'
            elif phase in ('accel', 'hold') and v_cmd >= lim['stall_min_cmd_mps']:
                if abs(s - stall_ref_s) > lim['stall_eps_m']:
                    stall_ref_s, stall_since = s, now
                elif now - stall_since > lim['stall_grace_s']:
                    reason = 'stall'
            else:
                stall_ref_s, stall_since = s, now
            if reason:
                rospy.logerr(f"[SpeedTest] {what} ABORTED — {reason} at {s:.2f} m, "
                             f"{v_meas:.2f} m/s")
                if phase in ('accel', 'hold'):
                    s_at_decel, v_cmd_at_decel = s, v_cmd
                hard = aborted = True
                end_reason = reason
                v_cmd = 0.0
                ctrl.stop()
                phase = 'settle'
                t_settle = now
                if reason == 'shutdown':
                    break

        # ---- soft aborts ---------------------------------------------------
        if not hard and not aborted and phase in ('accel', 'hold', 'decel'):
            soft = None
            if abs(math.degrees(yaw_err)) > lim['yaw_abort_deg']:
                soft = 'yaw'
            elif abs(e) > lim['lateral_abort_m']:
                soft = 'lateral'
            elif v_meas > lim['overspeed_factor'] * target:
                soft = 'overspeed'
            if soft:
                rospy.logerr(f"[SpeedTest] {what} ABORTED — {soft}: yaw "
                             f"{math.degrees(yaw_err):+.1f} deg, lateral {e * 1000:+.0f} mm, "
                             f"{v_meas:.2f} m/s")
                aborted = True
                end_reason = soft
                if phase == 'decel':
                    # already slowing down (e.g. after the target): brake harder
                    decel_rate = max(lim['abort_decel_mps2'], decel_rate)
                else:
                    start_decel(soft, max(lim['abort_decel_mps2'], plan.decel))

        # ---- phases --------------------------------------------------------
        if phase == 'accel':
            if fresh:
                confirm = confirm + 1 if v_meas >= target else 0
            brake = v_cmd * lim['latency_s'] + v_cmd * v_cmd / (2.0 * plan.decel)
            if confirm >= lim['confirm_samples']:
                reached = True
                t_reached = now
                end_reason = 'reached'
                rospy.loginfo(f"[SpeedTest] target reached: {v_meas:.3f} m/s at "
                              f"{s:.2f} m, {t:.1f} s (command {v_cmd:.3f})")
                if plan.hold_s > 0:
                    phase = 'hold'
                else:
                    start_decel('reached', plan.decel)
            elif s + brake >= plan.max_distance_m:
                rospy.logwarn(f"[SpeedTest] distance budget: {s:.2f} m + {brake:.2f} m "
                              f"to stop — decelerating at {v_meas:.2f} m/s")
                start_decel('distance_limit', plan.decel)
            elif t > time_limit:
                start_decel('time_limit', plan.decel)
            else:
                if v_cmd >= v_ceiling - 1e-9:
                    if t_ceiling is None:
                        t_ceiling = now
                    elif now - t_ceiling > lim['hold_max_s']:
                        rospy.logwarn(f"[SpeedTest] command at its ceiling {v_ceiling:.2f} m/s "
                                      f"for {lim['hold_max_s']:.1f} s, measured only "
                                      f"{v_meas:.2f} m/s")
                        start_decel('not_reached', plan.decel)
                if phase == 'accel':
                    v_cmd = min(v_cmd + plan.accel * dt, v_ceiling)
        elif phase == 'hold':
            brake = v_cmd * lim['latency_s'] + v_cmd * v_cmd / (2.0 * plan.decel)
            if now - t_reached >= plan.hold_s or s + brake >= plan.max_distance_m:
                start_decel('reached', plan.decel)
        if phase == 'decel':
            v_cmd = max(0.0, v_cmd - decel_rate * dt)
            if v_cmd <= 0.0:
                phase = 'settle'
                t_settle = now
        elif phase == 'settle':
            v_cmd = 0.0
            if abs(v_meas) < lim['settle_speed_mps'] and odom_age <= lim['odom_stale_s']:
                if t_still is None:
                    t_still = now
                elif now - t_still >= lim['settle_s']:
                    break
            else:
                t_still = None
            if now - t_settle > lim['settle_timeout_s']:
                rospy.logwarn("[SpeedTest] the base did not come to rest within "
                              f"{lim['settle_timeout_s']:.0f} s of the zero command")
                break

        # ---- steering + command -------------------------------------------
        w = 0.0
        if phase in ('accel', 'hold', 'decel') and v_cmd >= lim['steer_min_cmd_mps']:
            yaw_ref = max(-yaw_ref_max, min(yaw_ref_max, -lim['k_lat'] * e))
            err = yaw_ref - yaw_err
            w_i = max(-lim['yaw_i_max_radps'],
                      min(lim['yaw_i_max_radps'], w_i + lim['k_yaw_i'] * err * dt))
            w = lim['k_yaw'] * err + w_i
            w = max(-lim['max_angular_radps'], min(lim['max_angular_radps'], w))
        peak['cmd'] = max(peak['cmd'], v_cmd)
        if not ctrl.stop_requested:
            ctrl.current_linear_vel = v_cmd
            ctrl.current_angular_vel = w
            ctrl._publish_vel(v_cmd, w)
        rows.append([round(t, 4), phase, round(v_cmd, 4), round(w, 4), round(v_meas, 4),
                     ('' if math.isnan(v_twist) else round(v_twist, 4)), round(s, 4),
                     round(e, 4), round(math.degrees(yaw_err), 3), round(odom_age, 3)])
        rate.sleep()

    ctrl.stop()
    duration = rospy.Time.now().to_sec() - t_begin
    stop_dist = None if s_at_decel is None else s - s_at_decel
    stop_pred = None
    if v_cmd_at_decel is not None and not hard:
        stop_pred = (v_cmd_at_decel * lim['latency_s']
                     + v_cmd_at_decel ** 2 / (2.0 * decel_rate))
    detail.update({
        'reached': bool(reached), 'end_reason': end_reason or 'unknown',
        'aborted': bool(aborted), 'hard_stop': bool(hard),
        'v_peak_mps': round(peak['v'], 4), 'v_peak_twist_mps': round(peak['twist'], 4),
        'v_cmd_peak_mps': round(peak['cmd'], 4),
        't_peak_s': None if peak['t'] is None else round(peak['t'], 2),
        'distance_m': round(s, 3), 'lateral_end_m': round(e, 4),
        'lateral_max_m': round(peak['lat'], 4),
        'yaw_end_deg': round(math.degrees(yaw_err), 2),
        'yaw_max_deg': round(math.degrees(peak['yaw']), 2),
        'stop_distance_m': None if stop_dist is None else round(stop_dist, 3),
        'stop_distance_predicted_m': None if stop_pred is None else round(stop_pred, 3),
        'duration_s': round(duration, 2), 'log': None,
    })
    if log_dir:
        name = time.strftime('%Y%m%d_%H%M%S') + f'_v{plan.speed:.2f}.csv'
        path = os.path.join(log_dir, name)
        try:
            _write_csv(path, rows)
            detail['log'] = path
        except Exception as ex:
            rospy.logwarn(f"[SpeedTest] could not write {path}: {ex}")

    ok = bool(reached and not aborted and end_reason == 'reached')
    if ok:
        msg = (f"{what}: reached — measured peak {peak['v']:.3f} m/s, travelled "
               f"{s:.2f} m, lateral max {peak['lat'] * 1000:.0f} mm")
        rospy.loginfo(f"[SpeedTest] {msg}")
    else:
        msg = (f"{what}: {'ABORTED' if aborted else 'NOT reached'} ({detail['end_reason']}) "
               f"— measured peak {peak['v']:.3f} m/s, travelled {s:.2f} m")
        rospy.logwarn(f"[SpeedTest] {msg}")
    return ok, msg, detail

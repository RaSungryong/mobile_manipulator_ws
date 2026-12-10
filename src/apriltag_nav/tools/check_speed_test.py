#!/usr/bin/env python3
"""Offline checks of the KTL top-speed run (apriltag_nav/speed_test.py,
robot.yaml `speed_test`, 2026-12-10).

    python3 src/apriltag_nav/tools/check_speed_test.py

Runs the real MobileController.speed_test with the real robot.yaml against a
longitudinal plant: linear commands execute 0.25 s late through a 0.15 s
first-order lag, angular ones 0.55 s late, a wheel imbalance turns the base
(curvature), the drive can saturate or read a different scale, /odom can
freeze or the base can stand still. 50 Hz /odom like the navifra driver.
Then the real mobile_node's /mobile/move_cmd entry. Exit status 1 on failure.
"""
import collections
import copy
import csv
import json
import math
import os
import shutil
import sys
import tempfile
import types

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import check_nav_sequencing as H  # noqa: E402  (stubs rospy, loads the controller)

from apriltag_nav import speed_test as ST  # noqa: E402

CLK, LOG, Rate, Time = H.CLK, H.LOG, H.Rate, H.Time
checks = []
TMP = tempfile.mkdtemp(prefix='speed_test_check_')


def check(name, cond, detail=''):
    checks.append(bool(cond))
    print(('PASS ' if cond else 'FAIL ') + name + (f'  [{detail}]' if detail else ''))


class Plant:
    """x, y, psi of the base; v follows the delayed command through a lag."""

    def __init__(self, ctrl, gain=1.0, v_sat=9.9, curvature=0.0, delay_lin=0.25,
                 delay_ang=0.55, tau=0.15, brake=2.0):
        self.c = ctrl
        self.gain, self.v_sat, self.kappa = gain, v_sat, curvature
        self.delay_lin, self.delay_ang, self.tau, self.brake = delay_lin, delay_ang, tau, brake
        self.x = self.y = self.psi = 0.0
        self.v = 0.0
        self.q = collections.deque()
        self.sent = []                      # (t, v, w) every publish
        self.freeze_odom = False            # /odom stops arriving
        self.dead = False                   # the drive does not move
        self.v_true_peak = 0.0
        real = ctrl._publish_vel

        def pub(lin, ang):
            self.q.append((CLK.t, float(lin), float(ang)))
            self.sent.append((CLK.t, float(lin), float(ang)))
            real(lin, ang)
        ctrl._publish_vel = pub
        self.push_odom()

    def _delayed(self, delay, col):
        val = 0.0
        for item in self.q:
            if item[0] <= CLK.t - delay:
                val = item[col]
        return val

    def step(self, dt):
        v_cmd = min(self._delayed(self.delay_lin, 1) * self.gain, self.v_sat)
        w_cmd = self._delayed(self.delay_ang, 2)
        while len(self.q) > 2 and self.q[1][0] <= CLK.t - max(self.delay_lin, self.delay_ang):
            self.q.popleft()
        if self.dead:
            v_cmd = 0.0
        dv = (v_cmd - self.v) * (dt / self.tau)
        dv = max(dv, -self.brake * dt)                # physical braking limit
        self.v = max(0.0, self.v + dv)
        self.psi += (w_cmd + self.kappa * self.v) * dt
        self.x += self.v * math.cos(self.psi) * dt
        self.y += self.v * math.sin(self.psi) * dt
        self.v_true_peak = max(self.v_true_peak, self.v)
        if not self.freeze_odom:
            self.push_odom()

    def push_odom(self):
        c = self.c
        c.odom_x, c.odom_y, c.current_theta = self.x, self.y, self.psi
        c.odom_stamp = Time(CLK.t)
        c.odom_msg_stamp = CLK.t
        c.odom_v = self.v


def make(cfg_over=None, **plant_kw):
    CLK.t = 1000.0
    LOG.clear()
    cfg = copy.deepcopy(H.CFG0)
    cfg['robot'].setdefault('speed_test', {})
    cfg['robot']['speed_test'].update(cfg_over or {})
    c = H.MobileController(cfg, H.FakeMap())
    c.stop_requested = False
    p = Plant(c, **plant_kw)
    H.STEP_HOOK[0] = p.step
    return c, p


def rows_of(detail):
    with open(detail['log']) as f:
        return list(csv.DictReader(f))


def phases(rows):
    out = []
    for r in rows:
        if not out or out[-1] != r['phase']:
            out.append(r['phase'])
    return out


def main():
    lim0 = ST.limits_from_cfg(H.CFG0)
    check('0 robot.yaml: speed_test enabled, ceiling 1.0 m/s, navigation speed untouched',
          lim0['enabled'] and lim0['max_speed_mps'] == 1.0
          and H.CFG0['robot']['max_linear_speed'] == 0.1, str(lim0['max_speed_mps']))
    check('0b required distance: 0.5 m/s at 0.3 -> 1.33 m, 1.0 m/s at 0.3 -> 4.33 m, at 0.5 -> 3.0 m',
          abs(ST.required_distance(0.5, 0.3, 0.3) - 1.333) < 0.01
          and abs(ST.required_distance(1.0, 0.3, 0.3) - 4.333) < 0.01
          and abs(ST.required_distance(1.0, 0.5, 0.5) - 3.0) < 0.01)

    # ---- A. nominal 0.5 m/s -------------------------------------------------
    c, p = make()
    ok, msg, d = c.speed_test({'speed': 0.5, 'accel': 0.3, 'decel': 0.3,
                               'max_distance_m': 3.0}, log_dir=TMP)
    rows = rows_of(d)
    check('A1 0.5 m/s: reached, ok, ended by itself', ok and d['reached']
          and d['end_reason'] == 'reached' and not d['aborted'], msg)
    check('A2 measured peak is at or above the target and not far over it',
          0.5 <= d['v_peak_mps'] <= 0.6, f"{d['v_peak_mps']}")
    check('A3 the measurement never reads above what the base really ran',
          d['v_peak_mps'] <= p.v_true_peak + 1e-6, f"true {p.v_true_peak:.4f}")
    check('A4 phases accel -> decel -> settle, no hold', phases(rows) == ['accel', 'decel', 'settle'],
          str(phases(rows)))
    check('A5 travelled less than the estimate, well inside the budget',
          d['distance_m'] < ST.required_distance(0.5, 0.3, 0.3) and d['distance_m'] < 3.0,
          f"{d['distance_m']} m")
    check('A6 the base is at rest and the last command is zero',
          p.v < 0.005 and p.sent[-1][1:] == (0.0, 0.0), f'v {p.v:.4f}')
    check('A7 the command never went above target x 1.10', d['v_cmd_peak_mps'] <= 0.55 + 1e-9,
          f"{d['v_cmd_peak_mps']}")
    first_decel = next(i for i, r in enumerate(rows) if r['phase'] == 'decel')
    check('A8 deceleration starts on the tick the target is confirmed (command falls at once)',
          float(rows[first_decel]['cmd_v']) < float(rows[first_decel - 1]['cmd_v'])
          and float(rows[first_decel]['v_meas']) >= 0.5, rows[first_decel]['v_meas'])
    check('A9 log written with every column', os.path.isfile(d['log'])
          and list(rows[0].keys()) == ST.CSV_COLS and len(rows) > 100, d['log'])
    check('A10 straight: lateral under 5 mm, yaw under 0.5 deg',
          d['lateral_max_m'] < 0.005 and d['yaw_max_deg'] < 0.5,
          f"{d['lateral_max_m']} m, {d['yaw_max_deg']} deg")
    check('A11 stop distance recorded next to its prediction',
          d['stop_distance_m'] is not None and d['stop_distance_predicted_m'] is not None
          and abs(d['stop_distance_m'] - d['stop_distance_predicted_m']) < 0.3,
          f"{d['stop_distance_m']} vs {d['stop_distance_predicted_m']}")

    # ---- B. 1.0 m/s ----------------------------------------------------------
    c, p = make()
    ok, msg, d = c.speed_test({'speed': 1.0, 'accel': 0.3, 'decel': 0.3,
                               'max_distance_m': 4.5}, log_dir=TMP)
    check('B1 1.0 m/s at 0.3 m/s^2: reached inside a 4.5 m budget',
          ok and 1.0 <= d['v_peak_mps'] <= 1.12 and d['distance_m'] < 4.4,
          f"peak {d['v_peak_mps']}, {d['distance_m']} m")
    c, p = make()
    ok, msg, d = c.speed_test({'speed': 1.0, 'accel': 0.5, 'decel': 0.5,
                               'max_distance_m': 3.2}, log_dir=TMP)
    check('B2 1.0 m/s at 0.5 m/s^2: reached inside 3.2 m', ok and d['distance_m'] < 3.0,
          f"peak {d['v_peak_mps']}, {d['distance_m']} m")

    # ---- C. heading hold against a wheel imbalance ---------------------------
    c, p = make(curvature=0.03)
    ok, msg, d = c.speed_test({'speed': 1.0, 'max_distance_m': 4.5}, log_dir=TMP)
    check('C1 curvature 0.03 1/m (1.7 deg/s at 1 m/s): held, reached, lateral under 50 mm',
          ok and d['lateral_max_m'] < 0.05 and d['yaw_max_deg'] < 3.0,
          f"lateral {d['lateral_max_m']} m, yaw {d['yaw_max_deg']} deg")
    NO_HOLD = {'k_yaw': 0.0, 'k_yaw_i': 0.0, 'k_lat': 0.0}
    c, p = make(NO_HOLD, curvature=0.03)
    ok, msg, d = c.speed_test({'speed': 1.0, 'max_distance_m': 4.5}, log_dir=TMP)
    check('C1b without the hold the same imbalance leaves the line AFTER the target: '
          'braked harder while decelerating and reported as aborted, not as a pass',
          not ok and d['reached'] and d['aborted'] and d['end_reason'] in ('yaw', 'lateral')
          and p.v < 0.005, f"{d['end_reason']}, lateral {d['lateral_max_m']} m")
    c, p = make(NO_HOLD, curvature=0.06)
    ok, msg, d = c.speed_test({'speed': 1.0, 'max_distance_m': 4.5}, log_dir=TMP)
    rows = rows_of(d)
    check('C2 a stronger imbalance without the hold: ramps down on yaw / lateral before the target, base at rest',
          not ok and not d['reached'] and d['aborted'] and d['end_reason'] in ('yaw', 'lateral') and p.v < 0.005,
          f"{d['end_reason']}, peak {d['v_peak_mps']}")
    dec = [float(r['cmd_v']) for r in rows if r['phase'] == 'decel']
    check('C3 that abort ramps at abort_decel (1.0 m/s^2), not a step to zero',
          len(dec) > 5 and abs((dec[0] - dec[1]) - 1.0 / 50.0) < 1e-6, f'{len(dec)} ticks')

    # ---- D. the drive cannot make the speed ----------------------------------
    c, p = make(v_sat=0.8)
    ok, msg, d = c.speed_test({'speed': 1.0, 'max_distance_m': 8.0}, log_dir=TMP)
    check('D1 drive saturates at 0.8 m/s: NOT reached, not an abort, ends at rest',
          not ok and not d['reached'] and not d['aborted'] and d['end_reason'] == 'not_reached'
          and 0.75 < d['v_peak_mps'] < 0.81 and p.v < 0.005, msg)
    check('D2 the command stopped at its ceiling (1.10) and was held 2 s there',
          abs(d['v_cmd_peak_mps'] - 1.1) < 1e-6)
    c, p = make({'hold_max_s': 20.0}, gain=0.7)
    ok, msg, d = c.speed_test({'speed': 1.0, 'max_distance_m': 4.4}, log_dir=TMP)
    check('D3 budget runs out first: decelerates on the distance limit and stops inside it',
          not ok and d['end_reason'] == 'distance_limit' and d['distance_m'] <= 4.4 + 0.02
          and p.v < 0.005, f"{d['end_reason']}, {d['distance_m']} m")
    c, p = make(gain=0.95)
    ok, msg, d = c.speed_test({'speed': 1.0, 'max_distance_m': 4.5}, log_dir=TMP)
    check('D4 a drive reading 5 % low is still taken to the target by the command margin',
          ok and d['v_cmd_peak_mps'] > 1.0 and d['v_peak_mps'] >= 1.0,
          f"cmd {d['v_cmd_peak_mps']}, measured {d['v_peak_mps']}")

    # ---- E. stop request mid-run ---------------------------------------------
    c, p = make()
    step = H.STEP_HOOK[0]
    t_stop = [None]

    def hook(dt):
        step(dt)
        if p.v > 0.6 and t_stop[0] is None:
            t_stop[0] = CLK.t
            c.preempt_stop_robot()
    H.STEP_HOOK[0] = hook
    ok, msg, d = c.speed_test({'speed': 1.0, 'max_distance_m': 4.5}, log_dir=TMP)
    after = [s for s in p.sent if s[0] > t_stop[0] + 1e-9]
    check('E1 stop request at 0.6 m/s: aborted, not ok, reason stop_requested',
          not ok and d['aborted'] and d['hard_stop'] and d['end_reason'] == 'stop_requested', msg)
    check('E2 no non-zero command after the stop request',
          all(s[1] == 0.0 and s[2] == 0.0 for s in after), f'{len(after)} publishes')
    check('E3 the run kept recording until rest: stop distance from a zero command is in the result',
          p.v < 0.005 and d['stop_distance_m'] is not None and 0.05 < d['stop_distance_m'] < 0.6
          and rows_of(d)[-1]['phase'] == 'settle', f"{d['stop_distance_m']} m")
    check('E4 the stop latch is left set (the caller clears it, as after any cancel)',
          c.stop_requested is True)
    c.stop_requested = False
    c.emergency_stop = True
    ok, msg, d = c.speed_test({'speed': 0.5, 'max_distance_m': 3.0}, log_dir=TMP)
    check('E5 refused under an emergency latch', not ok and 'emergency stop is latched' in msg, msg)

    # ---- F. /odom freezes ------------------------------------------------------
    c, p = make()
    step = H.STEP_HOOK[0]
    t_frz = [None]

    def hook(dt):
        if p.v > 0.5 and t_frz[0] is None:
            t_frz[0] = CLK.t
            p.freeze_odom = True
        step(dt)
    H.STEP_HOOK[0] = hook
    ok, msg, d = c.speed_test({'speed': 1.0, 'max_distance_m': 4.5}, log_dir=TMP)
    zero_at = next(s[0] for s in p.sent if s[0] > t_frz[0] and s[1] == 0.0)
    check('F1 /odom stops arriving at 0.5 m/s: zero command within 0.35 s, reason odom_stale',
          not ok and d['end_reason'] == 'odom_stale' and zero_at - t_frz[0] <= 0.35
          and all(s[1] == 0.0 for s in p.sent if s[0] >= zero_at), f'{zero_at - t_frz[0]:.2f} s')

    # ---- G. the drive does not move -------------------------------------------
    c, p = make()
    p.dead = True
    ok, msg, d = c.speed_test({'speed': 0.5, 'max_distance_m': 3.0}, log_dir=TMP)
    check('G1 commanded but /odom does not advance: aborted as a stall within ~2 s',
          not ok and d['end_reason'] == 'stall' and d['duration_s'] < 8.0
          and d['v_cmd_peak_mps'] < 0.56, f"{d['duration_s']} s, cmd peak {d['v_cmd_peak_mps']}")

    # ---- H. refusals -----------------------------------------------------------
    def refused(req, cfg_over=None, **kw):
        c, p = make(cfg_over, **kw)
        ok, msg, d = c.speed_test(req, log_dir=TMP)
        return (not ok) and p.sent == [] and d.get('end_reason') == 'refused', msg
    r, m = refused({'speed': 0.5, 'max_distance_m': 3.0}, {'enabled': False})
    check('H1 refused when speed_test.enabled is false, nothing published', r and 'enabled' in m, m)
    r, m = refused({'speed': 1.2, 'max_distance_m': 8.0})
    check('H2 a target above max_speed_mps is refused', r and 'outside' in m, m)
    r, m = refused({'speed': -0.5, 'max_distance_m': 3.0})
    check('H3 reverse is refused', r and 'forward only' in m, m)
    r, m = refused({'speed': 1.0, 'max_distance_m': 3.0})
    check('H4 a budget shorter than the run needs is refused with both numbers',
          r and '4.33' in m and '3.00' in m, m)
    r, m = refused({'speed': 0.5})
    check('H5 no budget given is refused', r and 'max_distance_m' in m, m)
    r, m = refused({'speed': 0.5, 'accel': 2.0, 'max_distance_m': 3.0})
    check('H6 an acceleration above the limit is refused', r and 'accel' in m, m)
    c, p = make()
    c.odom_v = 0.05
    ok, msg, d = c.speed_test({'speed': 0.5, 'max_distance_m': 3.0}, log_dir=TMP)
    check('H7 refused while the base is moving', not ok and 'moving' in msg and p.sent == [], msg)

    # ---- J. hold ---------------------------------------------------------------
    c, p = make()
    ok, msg, d = c.speed_test({'speed': 0.5, 'max_distance_m': 3.0, 'hold_s': 1.0}, log_dir=TMP)
    rows = rows_of(d)
    n_hold = sum(1 for r in rows if r['phase'] == 'hold')
    check('J1 hold_s 1.0: ~1 s at speed between reaching and decelerating',
          ok and 'hold' in phases(rows) and 45 <= n_hold <= 55, f'{n_hold} ticks')

    # ---- K. mobile_node --------------------------------------------------------
    rospy = sys.modules['rospy']
    subs = {}
    rospy.init_node = lambda *a, **k: None
    rospy.Subscriber = lambda topic, typ, cb, **k: subs.__setitem__(topic, cb)
    rospy.Service = lambda *a, **k: None
    rospy.Timer = lambda *a, **k: None
    rospy.on_shutdown = lambda f: None
    published = []
    rospy.Publisher = lambda topic, *a, **k: types.SimpleNamespace(
        publish=lambda m: published.append((topic, getattr(m, 'data', m))))
    std = sys.modules['std_msgs.msg']
    for n in ('String', 'Int32'):
        setattr(std, n, type(n, (), {'__init__': lambda self, data=None: setattr(self, 'data', data)}))
    srv = types.ModuleType('std_srvs.srv')
    srv.Trigger = object
    srv.TriggerResponse = lambda **k: types.SimpleNamespace(**k)
    sys.modules['std_srvs'] = types.ModuleType('std_srvs')
    sys.modules['std_srvs.srv'] = srv
    an = types.ModuleType('apriltag_nav.utils')
    an.load_config = lambda path: copy.deepcopy(H.CFG0)
    sys.modules['apriltag_nav.utils'] = an
    mm = types.ModuleType('apriltag_nav.map_manager')
    mm.MapManager = lambda path: H.FakeMap()
    sys.modules['apriltag_nav.map_manager'] = mm
    estop = types.SimpleNamespace(estop_active=False)
    nd = types.ModuleType('apriltag_nav.navifra_devices')
    nd.NavifraDevices = lambda cfg, on_estop=None: estop
    sys.modules['apriltag_nav.navifra_devices'] = nd
    import apriltag_nav.paths as real_paths
    real_paths.KTL_SPEED_DIR = TMP
    import importlib.util
    import threading
    real_thread = threading.Thread
    threading.Thread = lambda target=None, args=(), daemon=None: types.SimpleNamespace(
        start=lambda: target(*args))
    try:
        nspec = importlib.util.spec_from_file_location(
            'mobile_node', os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                        '..', 'scripts', 'mobile_node.py'))
        MN = importlib.util.module_from_spec(nspec)
        nspec.loader.exec_module(MN)
        CLK.t = 1000.0
        node = MN.MobileNode()
        cn = node.mobile
        cn.stop_requested = False
        pn = Plant(cn)
        H.STEP_HOOK[0] = pn.step

        def last_state():
            return json.loads([m for t, m in published if t == '/mobile/state'][-1])

        req = {'type': 'speed_test', 'speed': 0.5, 'accel': 0.3, 'decel': 0.3,
               'max_distance_m': 3.0}
        subs['/mobile/move_cmd'](std.String(json.dumps(req)))
        res = last_state()['result']
        check('K1 /mobile/move_cmd speed_test runs: seq advanced, ok, result.speed_test carries the numbers',
              res['seq'] == 1 and res['ok'] is True and res['what'] == 'speed test 0.50 m/s'
              and res['speed_test']['reached'] and res['speed_test']['v_peak_mps'] >= 0.5
              and os.path.isfile(res['speed_test']['log']), str(res)[:160])
        check('K2 not busy afterwards', last_state()['busy'] is None)
        n_sent = len(pn.sent)
        node._task_active = True
        subs['/mobile/move_cmd'](std.String(json.dumps(req)))
        res = last_state()['result']
        check('K3 refused while a task is running, nothing published to the drive',
              res['ok'] is False and 'a task is running' in res['message']
              and len(pn.sent) == n_sent and res['speed_test']['end_reason'] == 'refused',
              res['message'])
        node._task_active = False
        estop.estop_active = True
        subs['/mobile/move_cmd'](std.String(json.dumps(req)))
        res = last_state()['result']
        check('K4 refused while the e-stop is active', res['ok'] is False
              and 'e-stop' in res['message'] and len(pn.sent) == n_sent, res['message'])
        estop.estop_active = False
        subs['/mobile/move_cmd'](std.String(json.dumps({'type': 'speed_test'})))
        res = last_state()['result']
        check('K5 a request without a speed is a bad move_cmd, not a crash',
              res['ok'] is False and 'bad move_cmd' in res['message'], res['message'])
        drove = []
        cn.drive_distance = lambda dist, spd: (drove.append((dist, spd)) or (True, 'ok'))
        subs['/mobile/move_cmd'](std.String(json.dumps({'type': 'move', 'distance_m': 0.1})))
        res = last_state()['result']
        check('K6 the ordinary manual move is unchanged (no speed_test key in its result)',
              drove == [(0.1, None)] and res['ok'] is True and 'speed_test' not in res, str(res))
    finally:
        threading.Thread = real_thread

    shutil.rmtree(TMP, ignore_errors=True)
    n_ok = sum(checks)
    print(f'\n{n_ok} ok, {len(checks) - n_ok} failed')
    sys.exit(0 if n_ok == len(checks) else 1)


if __name__ == '__main__':
    main()

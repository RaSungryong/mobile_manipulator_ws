#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Plate manual calibration ON THE ROBOT (2026-12-10): the hardware side of
apriltag_nav.plate_calib, over robot_ui's bridge.

    BridgeRig          procedure.Rig over /arm/move_cart, /arm/state,
                       /arm/standoff_state (= every /keyence/value reading as
                       arm_node interprets it) and /front_cam/tag_detections
    run_calibration    per chosen tag: GOTO, measure (procedure.run_tag),
                       arm back home; one record pair per tag (D-30 .. D-32)
    run_groove_probe   the groove waveform experiment on one tag (V-05)

Plugins: plugins/plate_calib_run.py, plugins/plate_calib_groove_probe.py.
Design record: docs/discussions/plate_manual_calibration/ (HANDOVER.md first).

Rules this module holds (each one came from a finding in CLAUDE.md):

  * Targets are sent in the CONTROLLER's frame, `physical=False` (FK with the
    nominal joint zeros).  The RESULT is solved from the recorded joints with
    the arm model of sensor.SensorModel.from_config() - since 2026-12-15 the
    URDF + the September joint zero offsets (user decision, O-22) - so
    nothing in the solve assumes that the commanded tool-down orientation is
    truly vertical: tip and beam come from the model at the joints that were
    read.  What predicts a tip height DURING a run stays in the command frame
    (procedure.TagRun.cmd_model).  The chain (to_arm) only gets the tip near
    a point; its ~10 mm of xy error is inside the plan's 35 mm margins.
  * Every move is an ABSOLUTE target (no "readback + delta": that accumulates
    the MoveL end offset, Work Log 2026-09-29).
  * A reading is the median of sensor values that ARRIVED after the arm came
    to rest, and the joints are read before and after those values and must
    agree - a value from a moving arm or a stale cache never enters a record.
    No arm state / no sensor value in time ABORTS the tag (it is never
    reported as "far", which the first descent would answer by going down).
  * The flange keeps the body-clearance rule (tip_check.check_bounds: below
    the arm-base plane only at >= 0.65 m of reach) on every straight segment,
    not just at its ends; a segment that would cut inside goes up to a safe
    height above the base plane, across, and down.
  * From the home pose (folded since 2026-12-10) the arm first goes to the
    READY joints (the pre-12-10 home: tool straight down over the plate
    side), then joint-interpolated to above the first point - the move the
    tip tour made 66 times - and straight down.  Back the same way.
  * An operator stop (STOP ALL, a cancelled move, e-stop) ends the run and
    moves nothing afterwards.
"""
import collections
import math
import os
import threading
import time

import numpy as np
import yaml

from apriltag_nav import paths, tf_chain
from apriltag_nav.arm_transform import transform_world_to_arm
from apriltag_nav.plate_calib import geometry as geo
from apriltag_nav.plate_calib import plan as pl
from apriltag_nav.plate_calib import probe as pb
from apriltag_nav.plate_calib import procedure as pr
from apriltag_nav.plate_calib import sensor as sn
from apriltag_nav.plate_calib import store as st
from robot_ui import tip_check as tc

READY_JOINTS_DEG = (-90.0, -90.0, 90.0, -90.0, -90.0, 0.0)   # tool straight down, flange (-159, 700, 774) mm
SAFE_FLANGE_Z_MM = 50.0            # transfers run with the flange this far ABOVE the arm-base plane
TOOL_RPY_DEG = (-180.0, 0.0, 0.0)  # what the tip tour commanded; R = diag(1, -1, -1)
R_TOOL_DOWN = np.diag([1.0, -1.0, -1.0])
POSE_TOL_DEG = 3.0                 # "at the home / ready joints", "tool is straight down"
LIFT_TOL_MM = 1.0                  # D-14: the calibration is taken at lift 0


class RigOptions(object):
    settle_s = 0.25            # after a move returns, before anything is read
    n_samples = 7              # sensor values per reading (median)
    min_samples = 3
    sample_timeout_s = 2.0     # no sensor value for this long = abort
    state_warn_s = 3.0         # no valid /arm/state for this long: say so and keep waiting
    state_timeout_s = 30.0     # ... for this long = abort.  The arm's Ethernet link drops for ~12 s several
                               # times an hour; a 3 s limit failed a tag on it (tag 104, 2026-12-11 12:01)
    joint_tol_deg = 0.005      # joints before / after the samples must agree within this
    rest_tries = 4
    alive_age_s = 1.0          # sensor_alive(): a value newer than this
    vel_travel = 30.0          # percent, arm_node's vel (on top of the controller's global speed)
    vel_fine = 10.0
    fine_max_mm = 12.0         # moves up to this long use vel_fine (descent steps, crossing steps)
    move_timeout_s = 60.0
    transfer_timeout_s = 90.0
    line_check_mm = 20.0       # body-clearance check spacing along a straight move
    front_cam_frames = 30          # ~1 s at rest: two 15-frame medians differed 0.013 deg in the angle (live, 2026-12-10)
    front_cam_timeout_s = 5.0
    physical = False           # see the module docstring; do not turn on without re-reading it

    def __init__(self, **kw):
        for k, v in kw.items():
            if not hasattr(RigOptions, k):
                raise TypeError('unknown RigOptions key %r' % k)
            setattr(self, k, v)


def edge_angle_deg(corners):
    """mobile_controller.tag_edge_angle_deg on the message's flat corner list
    (corner0 -> corner1 edge, -90 for front_cam's mounting, wrapped to +-90)."""
    dx, dy = corners[2] - corners[0], corners[3] - corners[1]
    a = math.degrees(math.atan2(dy, dx)) - 90.0
    return (a + 90.0) % 180.0 - 90.0


class FrontCamView(object):
    """At-rest view of one drive tag: medians over fresh frames of
    /front_cam/tag_detections (D-27).  Read-only subscription."""

    def __init__(self, topic='/front_cam/tag_detections'):
        import rospy
        from robot_msgs.msg import AprilTagDetectionArray
        self._frames = collections.deque(maxlen=200)
        self._sub = rospy.Subscriber(topic, AprilTagDetectionArray, self._cb, queue_size=5)

    def _cb(self, msg):
        self._frames.append((time.time(), msg))

    def view(self, tag, n=15, timeout=4.0, cancelled=lambda: False):
        t0 = time.time()
        while time.time() - t0 < timeout and not cancelled():
            got = [d for t, m in list(self._frames) if t >= t0 for d in m.detections if int(d.id) == int(tag)]
            if len(got) >= n:
                return dict(fore_mm=round(float(np.median([d.pose_x for d in got])) * 1000.0, 3),
                            lateral_mm=round(float(np.median([d.pose_y for d in got])) * 1000.0, 3),
                            angle_deg=round(float(np.median([edge_angle_deg(d.corners) for d in got])), 4),
                            n_frames=len(got))
            time.sleep(0.05)
        return None

    def close(self):
        try:
            self._sub.unregister()
        except Exception:
            pass


class BridgeRig(object):
    """procedure.Rig for one tag at one arrival."""

    def __init__(self, ctx, plan, pose, lift_m, tool_is_flange, tip_off_mm, opts=None, view_fn=None):
        self.ctx, self.bridge, self.plan = ctx, ctx.bridge, plan
        self.o = opts or RigOptions()
        self.tool_is_flange = bool(tool_is_flange)
        self.tip_off = np.asarray(tip_off_mm, dtype=float)
        self.lift_m = float(lift_m)
        # plate (mm) -> arm (mm): the scan's own world -> arm transform at THIS arrival's /robot_pose.
        # World z is the floor datum, the plate top is 80 mm above it; plate 2 is world x + 3900.
        x0 = geo.PLATE_X0_MM[plan.stop.plate] / 1000.0

        def w2a(x, y, z):
            p, _ = transform_world_to_arm(dict(x=x0 + x, y=y, z=z + tc.PLATE_TOP_ABOVE_FLOOR_M,
                                               rx=0.0, ry=0.0, rz=0.0), pose, self.lift_m)
            return np.asarray(p, dtype=float)
        self._b = w2a(0.0, 0.0, 0.0)
        self._A = np.column_stack([w2a(1.0, 0.0, 0.0) - self._b, w2a(0.0, 1.0, 0.0) - self._b,
                                   w2a(0.0, 0.0, 1.0) - self._b]) / 1000.0      # arm mm per plate mm
        self._lock = threading.Lock()
        self._arm = None                                   # (t, joints, valid, busy, tcp)
        self._samples = collections.deque(maxlen=600)      # (t, raw, valid, side)
        self._flange_cmd = None                            # last commanded flange position (arm mm)
        self._t_move_end = time.time()
        self._stopped = False
        self._view_fn = view_fn
        self._front = None
        self.last_read_note = ''
        self.n_moves = 0
        self.n_reads = 0
        self.n_reroutes = 0
        self.bridge.arm_state.connect(self._on_arm)
        self.bridge.standoff_state.connect(self._on_sensor)

    # ---------------------------------------------------------------- feeds
    def _on_arm(self, s):
        try:
            v = (time.time(), np.asarray(s['joints'][:6], dtype=float), bool(s.get('pose_valid')),
                 bool(s.get('busy')), np.asarray(s['tcp_pose'][:6], dtype=float))
        except Exception:
            return
        with self._lock:
            self._arm = v

    def _on_sensor(self, s):
        try:
            raw = float(s['raw_mm'])
            valid = bool(s.get('valid'))
            side = sn.SIDE_OK if valid else (sn.SIDE_FAR if s.get('side') == 'far' else sn.SIDE_NEAR)
        except Exception:
            return
        with self._lock:
            self._samples.append((time.time(), raw, valid, side))

    def close(self):
        self.bridge.arm_state.disconnect(self._on_arm)
        self.bridge.standoff_state.disconnect(self._on_sensor)
        if self._front is not None:
            self._front.close()
            self._front = None

    # ------------------------------------------------------------- contract
    def to_arm(self, plate_xyz):
        return self._b + self._A @ np.asarray(plate_xyz, dtype=float)

    def log(self, text):
        self.ctx.log(text)

    def cancelled(self):
        if self._stopped or self.ctx.cancelled():
            return True
        if (self.bridge.cached_states() or {}).get('estop_state'):
            self._stopped = True
            self.ctx.log('[plate_calib] e-stop is active: stopping')
            return True
        return False

    def wait(self, seconds):
        """A pause the operator's stop cuts short (the start gate's settle time)."""
        t_end = time.time() + float(seconds)
        while time.time() < t_end and not self.cancelled():
            time.sleep(min(0.1, max(0.0, t_end - time.time())))

    def sensor_alive(self):
        with self._lock:
            last = self._samples[-1][0] if self._samples else None
        return last is not None and time.time() - last <= self.o.alive_age_s

    def front_cam_view(self):
        if self._view_fn is not None:
            return self._view_fn(self.plan.stop.tag)
        if self._front is None:
            self._front = FrontCamView()
            time.sleep(0.3)
        v = self._front.view(self.plan.stop.tag, self.o.front_cam_frames, self.o.front_cam_timeout_s, self.cancelled)
        if v is None:
            self.ctx.log('[plate_calib] front_cam does not see tag %d at rest (no view recorded)' % self.plan.stop.tag)
        return v

    # ----------------------------------------------------------------- read
    def _wait_arm(self, after, what):
        """Joints of the first valid, idle /arm/state received after `after`."""
        t0 = time.time()
        deadline = t0 + self.o.state_timeout_s
        warn_at = t0 + min(self.o.state_warn_s, self.o.state_timeout_s)
        warned = False
        while True:
            with self._lock:
                a = self._arm
            if a is not None and a[0] > after and a[2] and not a[3]:
                if warned:
                    self.ctx.log('[plate_calib] /arm/state is back after %.1f s: going on' % (time.time() - t0))
                return a
            if self.cancelled():
                raise pr.Cancelled()
            now = time.time()
            if now > deadline:
                raise pr.Abort('no valid /arm/state within %.0f s (%s)' % (self.o.state_timeout_s, what))
            if not warned and now > warn_at:
                warned = True
                self.ctx.log('[plate_calib] no valid /arm/state for %.0f s (%s) - arm link drop? nothing is moving; '
                             'waiting up to %.0f s' % (now - t0, what, self.o.state_timeout_s))
            time.sleep(0.01)

    def _wait_samples(self, after):
        deadline = time.time() + self.o.sample_timeout_s
        while True:
            with self._lock:
                got = [s for s in self._samples if s[0] > after]
            if len(got) >= self.o.n_samples:
                return got[:self.o.n_samples]
            if self.cancelled():
                raise pr.Cancelled()
            if time.time() > deadline:
                if len(got) >= self.o.min_samples:
                    return got
                raise pr.Abort('the sensor sent %d value(s) in %.1f s - no reading taken'
                               % (len(got), self.o.sample_timeout_s))
            time.sleep(0.005)

    def read(self):
        o = self.o
        dj = None
        for _ in range(o.rest_tries):
            t_ready = max(self._t_move_end + o.settle_s, time.time())
            a0 = self._wait_arm(t_ready, 'before the reading')
            got = self._wait_samples(max(t_ready, a0[0]))
            a1 = self._wait_arm(got[-1][0], 'after the reading')
            dj = float(np.max(np.abs(a1[1] - a0[1])))
            if dj <= o.joint_tol_deg:
                break
            self._t_move_end = time.time()                 # still moving: settle again
        else:
            raise pr.Abort('the arm did not come to rest (joints changed %.4f deg during a reading)' % dj)
        self.n_reads += 1
        vals = np.array([s[1] for s in got if s[2]])
        n_far = sum(1 for s in got if s[3] == sn.SIDE_FAR)
        n_near = sum(1 for s in got if s[3] == sn.SIDE_NEAR)
        note = 'n%d ok%d far%d near%d' % (len(got), len(vals), n_far, n_near)
        if len(vals):
            note += ' min%.3f max%.3f' % (vals.min(), vals.max())
        sent = sorted(set(round(s[1]) for s in got if not s[2]))
        if sent:
            note += ' sentinel ' + '/'.join('%d' % v for v in sent)
        self.last_read_note = note
        joints = [float(v) for v in a1[1]]
        if 2 * len(vals) > len(got):
            return joints, float(np.median(vals)), sn.SIDE_OK
        return joints, None, (sn.SIDE_FAR if n_far >= n_near else sn.SIDE_NEAR)

    # ---------------------------------------------------------------- moves
    def _flange_of(self, tip):
        return np.asarray(tip, dtype=float) - R_TOOL_DOWN @ self.tip_off

    def _fail(self, what, msg):
        self.ctx.log('[plate_calib] %s FAILED: %s' % (what, msg))
        if 'cancel' in str(msg).lower():
            self._stopped = True
        return False

    def _move_flange(self, flange, vel=None, linear=True, timeout=None, what='move'):
        if self.cancelled():
            return False
        flange = np.asarray(flange, dtype=float)
        cmd = flange if self.tool_is_flange else flange + R_TOOL_DOWN @ self.tip_off
        ok, msg = self.bridge.arm_move_cart(list(cmd) + list(TOOL_RPY_DEG), vel=vel or self.o.vel_travel,
                                            linear=linear, timeout=timeout or self.o.move_timeout_s,
                                            physical=self.o.physical)
        self._t_move_end = time.time()
        if not ok:
            return self._fail('%s to flange %s' % (what, np.round(flange, 1).tolist()), msg)
        self._flange_cmd = flange
        self.n_moves += 1
        return True

    def _line_ok(self, a, b):
        n = int(np.linalg.norm(b - a) / self.o.line_check_mm) + 1
        for f in np.linspace(0.0, 1.0, n + 1):
            ok, why = tc.check_bounds(a + (b - a) * f)
            if not ok:
                return False, why
        return True, ''

    def where(self):
        """('home' | 'ready' | 'down' | None, flange position or None) from a fresh /arm/state."""
        try:
            # never a state from before the last move ended: a short move right after a long one (the start
            # gate's swing after the trip out from home) was located at the pose the arm had LEFT, and the
            # transfer then chose the home -> ready joint move from a low pose (caught offline, 2026-12-15)
            a = self._wait_arm(max(self._t_move_end, time.time() - 1.0), 'locating the arm')
        except pr.Abort:
            return None, None
        joints, tcp = a[1], a[4]
        if np.max(np.abs(joints - tc.home_joints_deg())) <= POSE_TOL_DEG:
            return 'home', None
        R = tc._rot(tcp[3:6])
        flange = tcp[:3] if self.tool_is_flange else tcp[:3] - R @ self.tip_off
        if np.max(np.abs(joints - np.asarray(READY_JOINTS_DEG))) <= POSE_TOL_DEG:
            return 'ready', flange
        cosang = max(-1.0, min(1.0, (np.trace(R_TOOL_DOWN.T @ R) - 1.0) / 2.0))
        if math.degrees(math.acos(cosang)) <= POSE_TOL_DEG:
            return 'down', flange
        return None, flange

    def _transfer(self, flange, why):
        """Bring the flange to `flange` over the safe height (flange above the arm-base plane)."""
        kind, cur = self.where()
        hi = max(SAFE_FLANGE_Z_MM, float(flange[2]))
        above = np.array([flange[0], flange[1], hi])
        self.ctx.log('[plate_calib] transfer (%s) from %s to flange %s over z %+.0f mm'
                     % (why, kind or 'an unknown pose', np.round(flange, 1).tolist(), hi))
        if kind == 'home':
            if self.cancelled():
                return False
            ok, msg = self.bridge.arm_move_joint(list(READY_JOINTS_DEG), vel=self.o.vel_travel,
                                                 timeout=self.o.transfer_timeout_s)
            self._t_move_end = time.time()
            if not ok:
                return self._fail('home -> ready joints', msg)
            kind = 'ready'
        if kind == 'ready':
            if not self._move_flange(above, linear=False, timeout=self.o.transfer_timeout_s, what='ready -> above'):
                return False
        elif kind == 'down':
            if cur[2] < hi - 1.0:
                if not self._move_flange([cur[0], cur[1], hi], timeout=self.o.transfer_timeout_s, what='straight up'):
                    return False
            if not self._move_flange(above, timeout=self.o.transfer_timeout_s, what='across at the safe height'):
                return False
        else:
            self.ctx.log('[plate_calib] REFUSED: the arm is neither at the home / ready joints nor tool-down '
                         '(send "Arm home pose" first)')
            return False
        if flange[2] < hi - 1e-6:
            return self._move_flange(flange, timeout=self.o.transfer_timeout_s, what='straight down')
        return True

    def move_tip(self, arm_xyz):
        flange = self._flange_of(arm_xyz)
        ok, why = tc.check_bounds(flange)
        if not ok:
            self.ctx.log('[plate_calib] move refused: %s' % why)
            return False
        if self._flange_cmd is None:
            return self._transfer(flange, 'first move')
        ok, why = self._line_ok(self._flange_cmd, flange)
        if not ok:
            self.n_reroutes += 1
            return self._transfer(flange, 'the straight line breaks a bound: ' + why)
        dist = float(np.linalg.norm(flange - self._flange_cmd))
        return self._move_flange(flange, vel=self.o.vel_fine if dist <= self.o.fine_max_mm else self.o.vel_travel)

    def stow(self):
        """Tool-down -> safe height -> ready joints -> arm home.  Not after an operator stop."""
        if self.cancelled():
            self.ctx.log('[plate_calib] stopped: the arm is LEFT WHERE IT IS. Raise it (jog z+) before "Arm home pose".')
            return False
        kind, cur = self.where()
        if kind == 'home':
            return True
        if kind == 'down' and cur[2] < SAFE_FLANGE_Z_MM - 1.0:
            if not self._move_flange([cur[0], cur[1], SAFE_FLANGE_Z_MM], timeout=self.o.transfer_timeout_s,
                                     what='straight up'):
                return False
        elif kind is None:
            self.ctx.log('[plate_calib] the arm is in an unexpected pose - not stowed; check it and send "Arm home pose"')
            return False
        ok, msg = self.bridge.arm_move_joint(list(READY_JOINTS_DEG), vel=self.o.vel_travel,
                                             timeout=self.o.transfer_timeout_s)
        self._t_move_end = time.time()
        if not ok:
            return self._fail('-> ready joints', msg)
        ok, msg = self.bridge.arm_home()
        self._flange_cmd = None
        if not ok:
            return self._fail('arm home', msg)
        return True


# =====================================================================
# the sequences
# =====================================================================
class Options(object):
    """What a plugin fills in."""
    tags = ()                  # drive tags, in the order they are driven to
    session = None             # folder name under log/apriltag_nav/plate_calib; None = today's date (YYYYMMDD)
    resume = True              # continue an unfinished tag when front_cam still sees it where it was (D-32)
    stop_after = None          # a step id ('s00', 's15', 'x_ns_lo' ...): stop there, arm home; run again to continue
    plate_is_clear = False     # the operator's statement: mould off, the 6 cross tags off (D-11, D-25)
    dry_run = False
    undock_if_charging = True
    config = None              # dict of procedure.Config overrides
    rig = None                 # dict of RigOptions overrides
    # groove probe only
    probe_crossings = None
    probe_step_mm = 0.5
    probe_half_mm = 30.0
    probe_surface_points = None
    probe_backward = True      # False: forward passes only
    probe_extra = None         # [(name, 'ns' | 'ew', groove position, crossed at)]: ARM MODEL CHECK instead of the
                               # waveform passes - the calibration procedure over the tag's plan + these crossings

    def __init__(self, **kw):
        for k, v in kw.items():
            if not hasattr(Options, k):
                raise TypeError('unknown Options key %r' % k)
            setattr(self, k, v)


def _map_tags():
    with open(paths.MAP_PATH) as f:
        return yaml.safe_load(f)['tags']


def session_dir(name):
    return os.path.join(paths.PLATE_CALIB_DIR, name)


def dry_run(ctx, o, tags_map, plans=None):
    """Nothing moves: the plan of every tag through the chain at its DESIGN stop pose.
    plans: {tag: TagPlan} to use instead of the tag's own plan (the probe's extra crossings)."""
    tip_off = tf_chain.tip_offset_mm()
    ctx.log('DRY RUN - design stop poses from map.yaml, nothing moves; tip offset %s mm' % np.round(tip_off, 1).tolist())
    for tag in o.tags:
        try:
            plan = (plans or {}).get(tag) or pl.plan_for_tag(tag, tags_map)
        except (KeyError, ValueError) as e:
            ctx.log('  tag %s: %s' % (tag, e))
            continue
        rig = _GeometryOnly(plan, tc.design_stop_pose(tag), tip_off)
        pts = [(plan.surface_step(i), (x, y)) for i, (x, y) in enumerate(plan.surface)]
        for c in plan.crossings:
            pts += [(c.step + ' start', c.a), (c.step + ' end', c.b)]
        bad, reach, dev, prev, cuts = [], [], [], None, 0
        for name, (x, y) in pts:
            tip = rig.to_arm([x, y, 0.0])
            fl = tip - R_TOOL_DOWN @ tip_off
            ok, why = tc.check_bounds(fl)
            reach.append(math.hypot(fl[0], fl[1]))
            dev.append(float(np.linalg.norm(tip - plan.stop.to_arm([x, y, 0.0]))))
            if not ok:
                bad.append('%s: %s' % (name, why))
            if prev is not None and not BridgeRig._line_ok(rig, prev, fl)[0]:
                cuts += 1
            prev = fl
        s = plan.stop
        ctx.log('  tag %d (zone %s, plate %d, stop y %+.0f): %d surface points, crossings %s; flange reach %.0f .. %.0f mm; '
                'chain vs nominal plan up to %.0f mm; %d move(s) would go over the safe height; %s'
                % (tag, s.zone, s.plate, s.stop_y, len(plan.surface), [c.step for c in plan.crossings],
                   min(reach), max(reach), max(dev), cuts, 'all within bounds' if not bad else 'OUT OF BOUNDS: ' + '; '.join(bad)))


class _GeometryOnly(object):
    """BridgeRig's plate -> arm transform and line check without a bridge (dry run)."""
    o = RigOptions()

    def __init__(self, plan, pose, tip_off):
        self.plan, self.lift_m = plan, 0.0
        x0 = geo.PLATE_X0_MM[plan.stop.plate] / 1000.0

        def w2a(x, y, z):
            p, _ = transform_world_to_arm(dict(x=x0 + x, y=y, z=z + tc.PLATE_TOP_ABOVE_FLOOR_M,
                                               rx=0.0, ry=0.0, rz=0.0), pose, 0.0)
            return np.asarray(p, dtype=float)
        self._b = w2a(0.0, 0.0, 0.0)
        self._A = np.column_stack([w2a(1.0, 0.0, 0.0) - self._b, w2a(0.0, 1.0, 0.0) - self._b,
                                   w2a(0.0, 0.0, 1.0) - self._b]) / 1000.0

    to_arm = BridgeRig.to_arm


def _preflight(ctx, o):
    """Checks before anything moves.  Returns lift_mm, or None after logging why not."""
    bridge = ctx.bridge
    if not o.plate_is_clear:
        ctx.log('REFUSED: PLATE_IS_CLEAR is False. The arm travels 100 mm above the plate top and descends onto it: '
                'take the mould and all six cross tags off the plate (D-11, D-25), then set PLATE_IS_CLEAR = True '
                'in the plugin file.')
        return None
    lift_m, msg = tc._lift_m(bridge)
    if lift_m is None:
        ctx.log('REFUSED: %s' % msg)
        return None
    if abs(lift_m) * 1000.0 > LIFT_TOL_MM:
        ctx.log('REFUSED: the lift is at %.1f mm; the calibration is taken at lift 0 (D-14). Home the lift first.'
                % (lift_m * 1000.0))
        return None
    if (bridge.cached_states() or {}).get('estop_state'):
        ctx.log('REFUSED: e-stop is active')
        return None
    ts = tc._task_state(bridge)
    if ts is None:
        ctx.log('REFUSED: no /task_state - is task_executor running?')
        return None
    if ts.get('state') != 'IDLE' or ts.get('task'):
        ctx.log('REFUSED: task_executor is busy (%s %s)' % (ts.get('state'), ts.get('task')))
        return None
    if not (bridge.cached_states() or {}).get('standoff_state'):
        ctx.log('REFUSED: no /arm/standoff_state - is the Keyence node (and arm_node) running?')
        return None
    if ts.get('charging') or ts.get('charge_phase') == 'charging':
        if not o.undock_if_charging:
            ctx.log('REFUSED: the robot is charging - send UNDOCK first')
            return None
        ctx.log('robot is charging: sending UNDOCK first (relay off, the base stays)')
        bridge.send_task_command('UNDOCK')
        ok, msg = tc._wait_task(ctx, 'battery_undock', 120.0)
        if not ok:
            ctx.log('UNDOCK failed: %s - stopping' % msg)
            return None
    return lift_m * 1000.0


def _arrive(ctx, o, tag, plan, lift_mm, tip_off, view_fn=None):
    """GOTO the tag and build its rig.  Returns (rig, None) or (None, reason)."""
    bridge = ctx.bridge
    ctx.log('--- tag %d: GOTO %d' % (tag, tag))
    ok, msg, t_cmd = tc._goto(ctx, tag)
    if not ok:
        return None, 'GOTO failed - %s' % msg
    frame, why = tc._tool_frame_at_home(bridge, tip_off)
    if frame is None:
        return None, why
    pose, why = tc._robot_pose(bridge, tag, t_cmd)
    if pose is None:
        return None, why
    rig = BridgeRig(ctx, plan, pose, lift_mm / 1000.0, frame == 'flange', tip_off,
                    RigOptions(**(o.rig or {})), view_fn)
    ctx.log('tag %d: arrived (%s); robot_pose (%.3f, %.3f, %.2f deg); controller tool frame = %s'
            % (tag, msg, pose.x, pose.y, pose.theta, frame))
    time.sleep(0.5)                                    # let the two feeds deliver their first messages
    if not rig.sensor_alive():
        rig.close()
        return None, 'the sensor is not sending values (/arm/standoff_state is silent)'
    return rig, None


def _result_lines(out):
    r = out.get('result') or {}
    if not r:
        return []
    p, q = r['pose'], r['quality']
    lines = ['pose (arm base in the plate frame): x %+.2f  y %+.2f  z %.2f mm   yaw %+.3f  roll %+.3f  pitch %+.3f deg'
             % (p['x_mm'], p['y_mm'], p['z_mm'], p['yaw_deg'], p['roll_deg'], p['pitch_deg']),
             'vs the nominal plan: %s' % r.get('vs_nominal'),
             'plane rms %.3f mm (%d points); groove widths %s (should read %s); recheck %s mm'
             % (q['plane_rms_mm'], r['plane']['n_points'], q['groove_widths_mm'],
                q.get('groove_widths_expected_mm', 'CAD 30.0'), q['recheck_dz_mm']),
             'x from %s; y from %s' % (r.get('x_source', 'the groove centre'), r['y_source'])]
    am = r.get('arm_model')
    if am:
        lines.append('arm model: %s, joint zero offsets %s deg' % (am.get('name'), [round(float(v), 3) for v in am.get('joint_offsets_deg') or []]))
    b = r.get('beam_check') or {}
    if 'from_height_steps_deg' in b or 'from_wall_ramp_deg' in b:
        lines.append('beam angle: model %.1f deg; this tag reads %s (height steps) / %s (wall ramp) deg'
                     % (b['model_deg'], b.get('from_height_steps_deg', '-'), b.get('from_wall_ramp_deg', '-')))
    if out.get('front_cam_moved'):
        lines.append('front_cam, after - before: %s' % out['front_cam_moved'])
    if pr.gate_line(out):
        lines.append(pr.gate_line(out))
    if pr.drift_line(out):
        lines.append(pr.drift_line(out))
    lines += ['! ' + x for x in q.get('problems') or []]
    return lines


def run_calibration(ctx, o, view_fn=None):
    # STOP_AFTER typed as the text 'None' (or left blank) means "the whole tag", like None
    if isinstance(o.stop_after, str) and o.stop_after.strip().lower() in ('', 'none', 'null', 'no', 'false'):
        o.stop_after = None
    tags_map = _map_tags()
    if o.dry_run:
        return dry_run(ctx, o, tags_map)
    lift_mm = _preflight(ctx, o)
    if lift_mm is None:
        return
    tip_off = tf_chain.tip_offset_mm()
    model = sn.SensorModel.from_config()
    cfg = pr.Config(**(o.config or {}))
    name = o.session or time.strftime('%Y%m%d')
    sdir = session_dir(name)
    ctx.log('plate calibration: tags %s, session %s (%s), resume %s%s' % (
        list(o.tags), name, sdir, o.resume, '' if not o.stop_after else ', stop after %s' % o.stop_after))
    ctx.log('arm model of the result: %s' % model.label())
    summary = []
    for tag in o.tags:
        if ctx.cancelled():
            ctx.log('cancelled')
            break
        try:
            plan = pl.plan_for_tag(tag, tags_map)
        except (KeyError, ValueError) as e:
            ctx.log('tag %s: skipped - %s' % (tag, e))
            summary.append((tag, 'skipped'))
            continue
        if o.stop_after and o.stop_after not in plan.steps():
            # an unknown step would never match and the tag would run to its end
            ctx.log('tag %d: REFUSED - it has no step %r (its steps: %s)' % (tag, o.stop_after, ' '.join(plan.steps())))
            summary.append((tag, 'refused'))
            continue
        rig, why = _arrive(ctx, o, tag, plan, lift_mm, tip_off, view_fn)
        if rig is None:
            ctx.log('tag %d: NOT measured - %s. Stopping the sequence (nothing was recorded for this tag).' % (tag, why))
            summary.append((tag, 'not started'))
            break
        try:
            e2g, src = pr.neighbour_edge_distance(sdir, plan, tags_map)
            if pl.end_stop_neighbour(plan.stop) is not None:
                ctx.log('tag %d is a lane-end stop: edge-to-groove distance %s' % (
                    tag, '%.2f mm measured at tag %d' % (e2g, src) if src else
                    'from the CAD (its neighbour is not in this session yet; run "plate_calib_tool.py solve" after it is)'))
            t0 = time.time()
            out = pr.run_tag(rig, sdir, plan, model, cfg, resume=o.resume, edge_to_groove_mm=e2g,
                             lift_mm=lift_mm, stop_after=o.stop_after)
            ctx.log('tag %d: %s%s  (%d readings, %d moves, %d over the safe height, %.0f s)' % (
                tag, out['status'].upper(), ' - ' + out['reason'] if out.get('reason') else '',
                rig.n_reads, rig.n_moves, rig.n_reroutes, time.time() - t0))
            for line in _result_lines(out):
                ctx.log('   ' + line)
            summary.append((tag, out['status']))
            stowed = rig.stow()
        finally:
            rig.close()
        if not stowed:
            ctx.log('the arm was not brought home: stopping the sequence')
            break
    ctx.log('plate calibration: %s' % ', '.join('%s %s' % s for s in summary))
    ctx.log('records: %s   next: python3 src/apriltag_nav/tools/plate_calib_tool.py show %s' % (sdir, name))


def run_groove_probe(ctx, o, view_fn=None):
    tags_map = _map_tags()
    if len(o.tags) != 1:
        ctx.log('REFUSED: the groove probe takes exactly one tag')
        return
    tag = int(o.tags[0])
    plan = pl.plan_for_tag(tag, tags_map)
    for spec in (o.probe_extra or ()):
        try:
            plan.crossings.append(pl.extra_crossing(plan.stop, *spec))
        except (ValueError, TypeError) as e:
            ctx.log('REFUSED: extra crossing %r - %s' % (spec, e))
            return
    check_mode = bool(pb.extras_of(plan))
    crossings = list(o.probe_crossings or pb.default_crossings(plan))
    ways = (0, 1) if o.probe_backward else (0,)
    if check_mode:
        ctx.log('ARM MODEL CHECK (O-22): the calibration procedure over tag %d plus %s' % (tag, ', '.join(
            '%s = %s groove %+.0f from %s to %s' % (c.step, c.kind, c.feature, c.a, c.b)
            for c in plan.crossings if c.step in pb.extras_of(plan))))
    if o.dry_run:
        dry_run(ctx, o, tags_map, {tag: plan})
        if check_mode:
            ctx.log('  model check steps: %s; about %d readings, %.0f min' % (
                ' '.join(plan.steps()), 210 + 105 * len(plan.crossings), (210 + 105 * len(plan.crossings)) * 1.15 / 60.0))
        else:
            ctx.log('  probe passes: %s, %.2f mm steps, groove centre +- %.0f mm' % (
                [pb.pass_names(c)[w] for c in crossings for w in ways], o.probe_step_mm, o.probe_half_mm))
        return
    lift_mm = _preflight(ctx, o)
    if lift_mm is None:
        return
    tip_off = tf_chain.tip_offset_mm()
    model = sn.SensorModel.from_config()
    name = o.session or (('check_' if check_mode else 'probe_') + time.strftime('%Y%m%d_%H%M%S'))
    sdir = session_dir(name)
    if check_mode:
        ctx.log('arm model check: tag %d, steps %s, session %s' % (tag, ' '.join(plan.steps()), sdir))
    else:
        ctx.log('groove waveform probe (V-05): tag %d, crossings %s, step %.2f mm, session %s'
                % (tag, crossings, o.probe_step_mm, sdir))
    rig, why = _arrive(ctx, o, tag, plan, lift_mm, tip_off, view_fn)
    if rig is None:
        ctx.log('NOT started - %s' % why)
        return
    try:
        t0 = time.time()
        if check_mode:
            out = pb.run_model_check(rig, sdir, plan, model, pr.Config(**(o.config or {})), lift_mm)
            ctx.log('model check: %s%s  (%d readings, %d moves, %.0f s)' % (
                out['status'].upper(), ' - ' + out['reason'] if out.get('reason') else '',
                rig.n_reads, rig.n_moves, time.time() - t0))
            for line in _result_lines(out) + pb.model_check_lines(out.get('model_check'), ' [%s]' % model.label()):
                ctx.log('   ' + line)
            ctx.log('records: %s   other arm models on the same record: python3 src/apriltag_nav/tools/plate_calib_tool.py '
                    'modelcheck %s' % (sdir, name))
            rig.stow()
            return
        out = pb.run_probe(rig, sdir, plan, model, pr.Config(**(o.config or {})), crossings, o.probe_step_mm,
                           o.probe_half_mm, o.probe_surface_points, lift_mm, o.probe_backward)
        ctx.log('probe: %s%s  (%d readings, %d moves, %.0f s)' % (
            out['status'].upper(), ' - ' + out['reason'] if out.get('reason') else '',
            rig.n_reads, rig.n_moves, time.time() - t0))
        if out.get('probe'):
            for line in pb.summary_lines(out['probe']):
                ctx.log('   ' + line)
        for line in (pr.gate_line(out), pr.drift_line(out)):
            if line:
                ctx.log('   ' + line)
        rows = st.TagStore(sdir, tag).load_rows()
        png = pb.plot_probe(rows, plan, crossings, os.path.join(sdir, 'tag%d_probe.png' % tag), out.get('probe'))
        if png:
            ctx.log('waveform plot: %s' % png)
        rig.stow()
    finally:
        rig.close()
    ctx.log('records: %s (tag%d_raw.csv has every reading; note = the individual sensor values behind it)' % (sdir, tag))

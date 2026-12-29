#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Offline check of robot_ui.plate_calib_rig (no ROS master, no robot).

A fake bridge stands where RosBridge does: it answers /arm/move_cart,
/arm/move_joint and "arm home" with the plate_calib simulator's arm (URDF FK
+ numeric IK), feeds /arm/state and /arm/standoff_state from a thread like
the real topics, and plays task_executor for GOTO.  The plate really sits
where the chain says, plus a planted error - so this runs the adapter, the
procedure, the solver and the records end to end.

What the fake also watches, on EVERY commanded move: the body-clearance rule
along the whole path (straight line for MoveL, joint-linear for MoveJ /
MoveCart), and the case's distance to the real plate.

    python3 src/robot_ui/tools/check_plate_calib_rig.py [-v] [--quick]
"""
import math
import os
import shutil
import sys
import tempfile
import threading
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'src'))
sys.path.insert(0, os.path.join(HERE, '..', '..', 'apriltag_nav', 'src'))

from apriltag_nav import paths, tf_chain                                   # noqa: E402
from apriltag_nav.plate_calib import geometry as geo                       # noqa: E402
from apriltag_nav.plate_calib import plan as pl                            # noqa: E402
from apriltag_nav.plate_calib import probe as pb                           # noqa: E402
from apriltag_nav.plate_calib import sensor as sn                          # noqa: E402
from apriltag_nav.plate_calib import sim                                   # noqa: E402
from apriltag_nav.plate_calib import store as st                           # noqa: E402
from robot_ui import plate_calib_rig as rg                                 # noqa: E402
from robot_ui import tip_check as tc                                       # noqa: E402
from robot_ui.plugin_runner import PluginContext                           # noqa: E402
from robot_ui.signals import Signal                                        # noqa: E402

VERBOSE = '-v' in sys.argv
QUICK = '--quick' in sys.argv
N_OK, N_FAIL = 0, 0


def check(cond, what, detail=''):
    global N_OK, N_FAIL
    if cond:
        N_OK += 1
        if VERBOSE:
            print('  ok   %s %s' % (what, detail))
    else:
        N_FAIL += 1
        print('  FAIL %s %s' % (what, detail))


def rpy_of(R):
    return [math.degrees(math.atan2(R[2, 1], R[2, 2])), math.degrees(math.asin(max(-1.0, min(1.0, -R[2, 0])))),
            math.degrees(math.atan2(R[1, 0], R[0, 0]))]


class FakeBridge(object):
    """RosBridge's surface as plate_calib_rig and tip_check use it."""

    def __init__(self, model, tags_map, planted=None, noise_mm=0.01):
        self.model, self.tags_map = model, tags_map
        self.planted = planted if planted is not None else sim.pose_T(11.0, -8.0, -14.0, 0.5, 0.3, -0.35)
        self.noise = noise_mm
        self.arm_state, self.standoff_state = Signal('arm_state'), Signal('standoff_state')
        self.tip_off = tf_chain.tip_offset_mm()
        self.home = np.asarray(tc.home_joints_deg(), dtype=float)
        self.sim = None                       # the physics of the tag the base stands at
        self.q = self.home.copy()
        self.seq = 0
        self.lift_mm = 0.0
        self.estop = False
        self.task = dict(state='IDLE', task=None, stamp=time.time(), charging=False)
        self.pose, self.mobile = None, {}
        self.view = dict(fore_mm=1.2, lateral_mm=-0.8, angle_deg=0.05)
        self.sensor_silent = False
        self.silent_after_reads = None
        self.cancel_move_after = None         # the n-th move_cart from now answers "cancelled"
        self.moves = []                       # (kind, n path samples)
        self.violations = []
        self.min_clearance = float('inf')
        self.min_flange_z_joint_path = float('inf')
        self.n_cart = 0
        self.gotos = []
        self._dirty, self._sense = True, (None, sn.SIDE_FAR)
        self._lock = threading.Lock()
        self._run = True
        self._thread = threading.Thread(target=self._pump, daemon=True)
        self._thread.start()

    # ---- physics
    def _fk(self, q):
        T = self.model.chain.fk_flange(q)
        return T[:3, :3], T[:3, 3] * 1000.0

    def _phys(self, q):
        """Where the flange PHYSICALLY is at controller joints q: the arm has the
        joint zeros the result's model says (commands and bounds stay in the
        controller's frame, FK(q))."""
        dq = self.model.dq_deg
        return self._fk(q) if dq is None else self._fk(np.asarray(q, dtype=float) + dq)

    def _watch(self, R, p, R_phys=None, p_phys=None):
        ok, why = tc.check_bounds(p)                           # the bounds are a rule on the commanded pose
        if not ok:
            self.violations.append(why)
        if self.sim is not None:                               # the clearance is where the case really is
            Rp, pp = (R, p) if R_phys is None else (R_phys, p_phys)
            tip = pp + Rp @ self.tip_off
            tp = self.sim.T_true[:3, :3] @ tip + self.sim.T_true[:3, 3]
            h = float(geo.height(tp[0], tp[1]))
            if np.isfinite(h):
                self.min_clearance = min(self.min_clearance, tp[2] + 16.5 - h)

    def _joint_path(self, q0, q1, kind):
        n = 40
        for f in np.linspace(0.0, 1.0, n + 1):
            q = q0 + (q1 - q0) * f
            R, p = self._fk(q)
            self._watch(R, p, *self._phys(q))
            self.min_flange_z_joint_path = min(self.min_flange_z_joint_path, p[2])
        self.moves.append((kind, n))

    def _set_q(self, q):
        with self._lock:
            self.q = np.asarray(q, dtype=float)
            if self.sim is not None:
                self.sim.q = self.q.copy()
            self._dirty = True
            self.seq += 1

    def _pump(self):
        k = 0
        while self._run:
            with self._lock:
                s, dirty = self.sim, self._dirty
                self._dirty = False
            if s is not None and dirty:
                self._sense = s._sense()
            if s is not None and not self.sensor_silent:
                raw, side = self._sense
                if side == sn.SIDE_OK:
                    v = raw + (np.random.randn() * self.noise if self.noise else 0.0)
                    self.standoff_state.emit(dict(raw_mm=v, valid=True, side=None))
                else:
                    self.standoff_state.emit(dict(raw_mm=-100000.0 if side == sn.SIDE_FAR else 100000.0,
                                                  valid=False, side='far' if side == sn.SIDE_FAR else 'close'))
            if k % 4 == 0:
                self.arm_state.emit(self.arm_snapshot())
            k += 1
            time.sleep(0.001)

    def stop(self):
        self._run = False
        self._thread.join(1.0)

    # ---- RosBridge surface
    def cached_states(self):
        return dict(lift_state=dict(height_mm=self.lift_mm), task_state=dict(self.task), estop_state=self.estop,
                    standoff_state=dict(raw_mm=0.0, valid=True))

    def arm_snapshot(self):
        R, p = self._fk(self.q)
        return dict(state='idle', busy=False, tcp_pose=list(p) + rpy_of(R),
                    pose_valid=time.time() >= getattr(self, 'link_down_until', 0.0),
                    joints=[float(v) for v in self.q], motion_seq=self.seq, result_message='', result_success=True)

    def arm_move_cart(self, pose, vel=30.0, acc=50.0, timeout=60.0, linear=True, physical=False):
        self.n_cart += 1
        if physical:
            self.violations.append('a plate_calib move was sent with physical=True')
        if self.cancel_move_after is not None:
            self.cancel_move_after -= 1
            if self.cancel_move_after < 0:
                return False, 'cancelled'
        T = np.eye(4)
        T[:3, :3] = tc._rot(pose[3:6])
        T[:3, 3] = np.asarray(pose[:3], dtype=float) / 1000.0
        helper = self.sim if self.sim is not None else sim.SimRig(np.eye(4), self.model)
        q1, ok = helper._ik(T, self.q)
        if not ok:
            return False, 'move_cart failed: no IK solution'
        q0 = self.q.copy()
        if linear:
            R0, p0 = self._fk(q0)
            p1 = np.asarray(pose[:3], dtype=float)
            n = int(np.linalg.norm(p1 - p0) / 5.0) + 1
            # physical minus commanded flange position, taken at both ends and carried along the line
            (Ra, pa), (Rb, pb) = self._phys(q0), self._phys(q1)
            d0, d1 = pa - p0, pb - p1
            for f in np.linspace(0.0, 1.0, n + 1):
                pc = p0 + (p1 - p0) * f
                self._watch(T[:3, :3], pc, Rb if f > 0.5 else Ra, pc + d0 + (d1 - d0) * f)
            self.moves.append(('MoveL', n))
        else:
            self._joint_path(q0, q1, 'MoveCart')
        self._set_q(q1)
        if self.sim is not None and self.silent_after_reads is not None:
            self.silent_after_reads -= 1
            if self.silent_after_reads < 0:
                self.sensor_silent = True
        return True, 'move_cart ok'

    def arm_move_joint(self, joints, vel=30.0, acc=50.0, timeout=60.0):
        self._joint_path(self.q.copy(), np.asarray(joints, dtype=float), 'MoveJ')
        self._set_q(joints)
        return True, 'move_joint ok'

    def arm_home(self, timeout=60.0):
        self._joint_path(self.q.copy(), self.home, 'home')
        self._set_q(self.home)
        return True, 'home ok'

    def send_task_command(self, cmd):
        word, _, arg = cmd.partition(' ')
        if word != 'GOTO':
            return
        tag = int(arg)
        self.gotos.append(tag)

        def go():
            self.task = dict(state='RUNNING', task='goto_%d' % tag, stamp=time.time(), charging=False)
            self._joint_path(self.q.copy(), self.home, 'home')          # task_executor homes the arm first
            self._set_q(self.home)
            time.sleep(0.3)
            self._stand_at(tag)
            self.task = dict(state='IDLE', task=None, stamp=time.time(), charging=False, note='')
        threading.Thread(target=go, daemon=True).start()

    def _stand_at(self, tag):
        plan = pl.plan_for_tag(tag, self.tags_map)
        pose = tc.design_stop_pose(tag)
        geom = rg._GeometryOnly(plan, pose, self.tip_off)
        T_chain = np.eye(4)                                    # plate <- arm, as the chain believes
        T_chain[:3, :3] = np.linalg.inv(geom._A)
        T_chain[:3, 3] = -T_chain[:3, :3] @ geom._b
        # the arm PHYSICALLY has the joint zeros the result's model says (commands stay in the controller frame)
        s = sim.SimRig(T_chain @ self.planted, self.model, noise_mm=0.0, dq_deg=self.model.dq_deg)
        s.q = self.q.copy()
        with self._lock:
            self.sim, self._dirty = s, True
        self.pose = dict(x=pose.x, y=pose.y, theta=pose.theta, id=tag, flag=True, stamp=time.time())
        self.mobile = dict(result=dict(ok=True, tag=tag, message='arrived'), last_known_tag=tag)

    def robot_pose_snapshot(self):
        return dict(self.pose) if self.pose else None

    def mobile_snapshot(self):
        return dict(self.mobile)


def make(tags_map, model, **kw):
    bridge = FakeBridge(model, tags_map, **kw)
    logs = []
    cancel = threading.Event()
    ctx = PluginContext(bridge, logs.append, cancel)
    return bridge, ctx, logs, cancel


FAST = dict(settle_s=0.0, sample_timeout_s=0.4, state_timeout_s=1.0, front_cam_timeout_s=0.5)


def options(root, **kw):
    base = dict(plate_is_clear=True, rig=dict(FAST), config=dict(gate_wait_s=0.0))
    base.update(kw)
    return rg.Options(**base)


def pose_error(result, T_true):
    T = np.array(result['T_plate_arm'])
    dp = float(np.linalg.norm(T[:3, 3] - T_true[:3, 3]))
    c = max(-1.0, min(1.0, (np.trace(T[:3, :3].T @ T_true[:3, :3]) - 1.0) / 2.0))
    return dp, math.degrees(math.acos(c))


def main():
    import yaml
    # Written for, and run on, the OLD tag layout (stops 100 / 106 / 119 / 132 /
    # 145, the plan table accepted for it): its map is kept as
    # map_layout_before_20261229.yaml and its robot.yaml had no per-tag stop
    # columns. The layout in use since 2026-12-29 has its plans checked in
    # check_plate_calib.py section 16.
    with open(paths.CONFIG_PATH) as f:
        old_robot = yaml.safe_load(f)
    old_robot['robot']['stop_offset_by_tag'] = {}
    old_cfg = os.path.join(tempfile.mkdtemp(prefix='plate_calib_rig_cfg_'), 'robot_old_layout.yaml')
    with open(old_cfg, 'w') as f:
        yaml.safe_dump(old_robot, f)
    paths.MAP_PATH = os.path.join(os.path.dirname(paths.MAP_PATH), 'map_layout_before_20261229.yaml')
    paths.CONFIG_PATH = old_cfg
    with open(paths.MAP_PATH) as f:
        tags_map = yaml.safe_load(f)['tags']
    model = sn.SensorModel.from_config()
    root = tempfile.mkdtemp(prefix='plate_calib_rig_')
    paths.PLATE_CALIB_DIR = root                     # records of this check go to a scratch folder
    view = [None]

    def view_fn(tag):
        return dict(view[0]) if view[0] else None
    try:
        # ------------------------------------------------ 1. dry run, every work tag of both plates
        print('1. dry run: the plan through the chain at the design stop poses')
        bridge, ctx, logs, cancel = make(tags_map, model)
        work = sorted(int(t) for t, v in tags_map.items() if str(v.get('zone')) in pl.ZONES and 100 <= int(t) <= 150)
        rg.run_calibration(ctx, options(root, tags=work, dry_run=True))
        lines = [l for l in logs if l.strip().startswith('tag ')]
        check(len(lines) == len(work), 'one line per work tag', '(%d of %d)' % (len(lines), len(work)))
        check(all('all within bounds' in l for l in lines), 'every planned point is inside the flange bounds',
              str([l.split(':')[0].strip() for l in lines if 'all within bounds' not in l]))
        dev = [float(l.split('chain vs nominal plan up to ')[1].split(' mm')[0]) for l in lines]
        check(max(dev) < 60.0, 'the chain puts the plan where the nominal plan does', '(worst %.0f mm)' % max(dev))
        check(bridge.n_cart == 0 and not bridge.gotos, 'the dry run commands nothing')
        bridge.stop()

        # ------------------------------------------------ 2. refusals before anything moves
        print('2. refusals')
        bridge, ctx, logs, cancel = make(tags_map, model)
        rg.run_calibration(ctx, options(root, tags=[106], plate_is_clear=False), view_fn)
        check(any('PLATE_IS_CLEAR' in l for l in logs) and not bridge.gotos, 'plate not declared clear: refused, no GOTO')
        bridge.lift_mm = 5.0
        rg.run_calibration(ctx, options(root, tags=[106]), view_fn)
        check(any('lift is at 5.0' in l for l in logs) and not bridge.gotos, 'lift raised: refused')
        bridge.lift_mm, bridge.estop = 0.0, True
        rg.run_calibration(ctx, options(root, tags=[106]), view_fn)
        check(any('e-stop' in l for l in logs) and not bridge.gotos, 'e-stop active: refused')
        bridge.estop = False
        rg.run_calibration(ctx, options(root, tags=[100], stop_after='s15'), view_fn)      # tag 100 has 10 surface points
        check(any('has no step' in l for l in logs) and not bridge.gotos, 'stop_after naming a step the tag lacks: refused')
        bridge.task = dict(state='RUNNING', task='scan_x', stamp=time.time())
        rg.run_calibration(ctx, options(root, tags=[106]), view_fn)
        check(any('busy' in l for l in logs) and not bridge.gotos, 'task running: refused')
        bridge.stop()

        # ------------------------------------------------ 3. a whole tag, per zone
        tags = [106] if QUICK else [106, 119, 100, 132, 145]
        for tag in tags:
            print('3. tag %d end to end' % tag)
            bridge, ctx, logs, cancel = make(tags_map, model)
            view[0] = dict(fore_mm=1.2, lateral_mm=-0.8, angle_deg=0.05)
            t0 = time.time()
            rg.run_calibration(ctx, options(root, tags=[tag], session='s3'), view_fn)
            data = st.TagStore(os.path.join(root, 's3'), tag).read() or {}
            check(data.get('status') == 'done', 'tag %d done' % tag, '(%s %s, %.0f s)' % (
                data.get('status'), data.get('reason', ''), time.time() - t0))
            if data.get('status') == 'done':
                dp, da = pose_error(data['result'], bridge.sim.T_true)
                check(dp < 0.5 and da < 0.03, 'the planted pose comes back', '(%.3f mm, %.4f deg)' % (dp, da))
                w = data['result']['quality']['groove_widths_mm']
                we = data['result']['quality']['groove_widths_expected_mm']    # N-S reads wider: the near edge is seen before its wall
                check(all(abs(w[k] - we[k]) < 0.3 for k in w), 'groove widths read what they should', '%s (expected %s)' % (w, we))
                check(data.get('front_cam_before') == view[0] and data.get('front_cam_moved') is not None,
                      'front_cam view recorded before and after')
            check(not bridge.violations, 'no commanded path breaks a flange bound', str(bridge.violations[:3]))
            check(bridge.min_clearance > 10.0, 'the case stays clear of the plate', '(min %.1f mm)' % bridge.min_clearance)
            check(bridge.min_flange_z_joint_path > 0.0, 'joint-interpolated moves stay above the arm-base plane',
                  '(lowest flange z %.0f mm)' % bridge.min_flange_z_joint_path)
            check(np.max(np.abs(bridge.q - bridge.home)) < 1e-6, 'the arm is back at the home joints')
            kinds = [k for k, _ in bridge.moves]
            i = kinds.index('MoveCart')
            check(kinds[i - 1] == 'MoveJ' and kinds.count('MoveCart') >= 1, 'home -> ready joints -> above the first point')
            check(kinds[-2:] == ['MoveJ', 'home'], 'back: ready joints, then arm home')
            if VERBOSE:
                print('\n'.join('      ' + l for l in logs if 'tag %d' % tag in l or l.startswith('   '))[-1500:])
            bridge.stop()

        # ------------------------------------------------ 4. staged first run: stop after s00, then continue
        print('4. stop_after, then resume')
        bridge, ctx, logs, cancel = make(tags_map, model)
        view[0] = dict(fore_mm=1.2, lateral_mm=-0.8, angle_deg=0.05)
        rg.run_calibration(ctx, options(root, tags=[106], session='s4', stop_after='s00'), view_fn)
        store = st.TagStore(os.path.join(root, 's4'), 106)
        d = store.read()
        check(d['status'] == 'cancelled' and 'paused after step s00' in d.get('reason', ''), 'stopped after s00')
        check(store.done_steps() == ['s00'], 'only s00 is marked done', str(store.done_steps()))
        check(np.max(np.abs(bridge.q - bridge.home)) < 1e-6, 'arm home after the pause')
        rg.run_calibration(ctx, options(root, tags=[106], session='s4'), view_fn)
        d = store.read()
        check(d['status'] == 'done' and 'resumed: 1 step' in d.get('note', ''), 'second run resumes and finishes',
              '(%s; %s)' % (d['status'], d.get('note')))
        check(d['attempt'] == 1 and not [f for f in os.listdir(os.path.join(root, 's4')) if 'attempt' in f],
              'same attempt, nothing archived')
        dp, da = pose_error(d['result'], bridge.sim.T_true)
        check(dp < 0.5 and da < 0.03, 'resumed result is right', '(%.3f mm, %.4f deg)' % (dp, da))
        # the base moved between two runs: start over, earlier raw kept
        view[0] = dict(fore_mm=3.4, lateral_mm=-0.8, angle_deg=0.05)
        rg.run_calibration(ctx, options(root, tags=[106], session='s4', stop_after='s01'), view_fn)
        view[0] = dict(fore_mm=1.0, lateral_mm=-0.8, angle_deg=0.05)
        rg.run_calibration(ctx, options(root, tags=[106], session='s4', stop_after='s01'), view_fn)
        d = store.read()
        check('started over' in d.get('note', '') and d['attempt'] >= 3, 'front_cam view changed 2.4 mm: started over',
              '(attempt %s; %s)' % (d['attempt'], d.get('note')))
        check(len([f for f in os.listdir(os.path.join(root, 's4')) if 'raw_attempt' in f]) >= 2, 'earlier raw files kept')
        bridge.stop()

        # ------------------------------------------------ 5. operator stop: nothing moves afterwards
        print('5. operator stops')
        bridge, ctx, logs, cancel = make(tags_map, model)
        view[0] = dict(fore_mm=1.2, lateral_mm=-0.8, angle_deg=0.05)
        bridge.cancel_move_after = 60                       # STOP ALL: arm_node answers the move with "cancelled"
        rg.run_calibration(ctx, options(root, tags=[106, 107], session='s5'), view_fn)
        d = st.TagStore(os.path.join(root, 's5'), 106).read()
        check(d['status'] == 'cancelled', 'a cancelled move ends the tag as cancelled', '(%s)' % d['status'])
        check(bridge.n_cart == 61 and bridge.moves[-1][0] == 'MoveL', 'no move, no stow after the stop',
              '(%d move_cart calls, last %s)' % (bridge.n_cart, bridge.moves[-1][0]))
        check(bridge.gotos == [106], 'the next tag is not driven to')
        check(any('LEFT WHERE IT IS' in l for l in logs), 'the operator is told the arm was left in place')
        # continue from where the arm stands (tool down, low): up, across, down - and finish
        bridge.cancel_move_after = None
        rg.run_calibration(ctx, options(root, tags=[106], session='s5'), view_fn)
        d = st.TagStore(os.path.join(root, 's5'), 106).read()
        check(d['status'] == 'done' and 'resumed' in d.get('note', ''), 'the next run resumes that tag',
              '(%s; %s)' % (d['status'], d.get('note')))
        check(not bridge.violations and bridge.min_clearance > 10.0, 'still inside the bounds, clear of the plate',
              '%s min %.1f' % (bridge.violations[:2], bridge.min_clearance))
        # the Stop button of the Scripts tab
        bridge2, ctx2, logs2, cancel2 = make(tags_map, model)

        def press_stop():                                   # once the measurement is well under way
            while bridge2.n_cart < 25:
                time.sleep(0.005)
            cancel2.set()
        threading.Thread(target=press_stop, daemon=True).start()
        rg.run_calibration(ctx2, options(root, tags=[106], session='s5b'), view_fn)
        n_stop = bridge2.n_cart
        time.sleep(0.3)
        d = st.TagStore(os.path.join(root, 's5b'), 106).read() or {}
        check(d.get('status') == 'cancelled' and bridge2.n_cart == n_stop and bridge2.moves[-1][0] != 'home',
              'plugin cancel: tag cancelled, arm not moved again', '(%s)' % d.get('status'))
        bridge.stop()
        bridge2.stop()

        # ------------------------------------------------ 6. the sensor goes silent mid-run
        print('6. sensor silent')
        bridge, ctx, logs, cancel = make(tags_map, model)
        bridge.silent_after_reads = 30
        rg.run_calibration(ctx, options(root, tags=[106], session='s6'), view_fn)
        d = st.TagStore(os.path.join(root, 's6'), 106).read()
        check(d['status'] == 'failed' and 'sensor' in d.get('reason', ''), 'tag failed, with the reason',
              '(%s: %s)' % (d['status'], d.get('reason')))
        rows = st.TagStore(os.path.join(root, 's6'), 106)._all_rows()
        check(not any(r['side'] == sn.SIDE_FAR and r['seq'] > 40 for r in rows), 'silence is never recorded as "far"')
        check(np.max(np.abs(bridge.q - bridge.home)) < 1e-6 and not bridge.violations, 'arm brought home after the failure')
        bridge.stop()
        bridge, ctx, logs, cancel = make(tags_map, model)
        bridge.sensor_silent = True
        rg.run_calibration(ctx, options(root, tags=[106], session='s6b'), view_fn)
        check(any('not sending values' in l for l in logs) and bridge.n_cart == 0, 'silent at arrival: the arm never leaves home')
        bridge.stop()

        # ------------------------------------------------ 7. the groove probe
        print('7. groove waveform probe')
        bridge, ctx, logs, cancel = make(tags_map, model)
        rg.run_groove_probe(ctx, options(root, tags=[106], session='p7', probe_surface_points=8), view_fn)
        d = st.TagStore(os.path.join(root, 'p7'), 106).read() or {}
        check(d.get('status') == 'done', 'probe done', '(%s %s)' % (d.get('status'), d.get('reason', '')))
        if d.get('status') == 'done':
            rep = d['probe']['crossings']
            check(sorted(rep) == ['x_ew', 'x_ns_lo'], 'N-S and E-W crossings probed', str(sorted(rep)))
            ws = [rep[c][n]['width_mm'] - rep[c][n]['width_expected_mm'] for c in rep for n in pb.pass_names(c)]
            check(all(abs(w) < 0.6 for w in ws), 'widths read what they should in both directions',
                  str([round(w, 3) for w in ws]))
            check(all(abs(rep[c]['bwd_minus_fwd']['centre_along_pass_mm']) < 0.3 for c in rep),
                  'forward and backward centres agree')
            rows = st.TagStore(os.path.join(root, 'p7'), 106).load_rows()
            notes = [r['note'] for r in rows if r['phase'] == 'probe']
            check(all(n.startswith('n') for n in notes) and any('sentinel -100000' in n for n in notes),
                  'every probe row carries the individual sensor values; the out-of-range value is recorded')
            check(os.path.isfile(os.path.join(root, 'p7', 'tag106_probe.png')), 'waveform plot written')
        check(not bridge.violations and bridge.min_clearance > 10.0 and np.max(np.abs(bridge.q - bridge.home)) < 1e-6,
              'bounds, clearance, arm home')
        bridge.stop()

        # ------------------------------------------------ 7b. the probe's extra crossings (model check, O-22)
        print('7b. arm model check: the calibration procedure with extra crossings')
        EX = [('x_ew2', 'ew', 0, -860), ('x_ns_mid', 'ns', -600, -800), ('x_ns300', 'ns', -300, -600),
              ('x_ew_near', 'ew', -1200, -750)]
        bridge, ctx, logs, cancel = make(tags_map, model)
        rg.run_groove_probe(ctx, options(root, tags=[104], session='p7dry', dry_run=True, probe_extra=EX), view_fn)
        check(bridge.n_cart == 0 and any('model check steps' in l and 'x_ew2' in l and 'x_ns_hi' in l for l in logs)
              and any('all within bounds' in l for l in logs), 'dry run: lists the steps, all within bounds, nothing moves',
              str([l for l in logs if 'bounds' in l or 'steps' in l]))
        bridge.stop()
        bridge, ctx, logs, cancel = make(tags_map, model)
        rg.run_groove_probe(ctx, options(root, tags=[104], session='p7bad', probe_extra=[('x_far', 'ns', 0, -800)]), view_fn)
        check(bridge.n_cart == 0 and any('REFUSED: extra crossing' in l for l in logs) and not os.path.isdir(os.path.join(root, 'p7bad')),
              'an extra crossing out of reach is refused before the GOTO')
        bridge.stop()
        bridge, ctx, logs, cancel = make(tags_map, model)
        rg.run_groove_probe(ctx, options(root, tags=[104], session='p7x', probe_extra=EX), view_fn)
        d = st.TagStore(os.path.join(root, 'p7x'), 104).read() or {}
        check(d.get('status') == 'done', 'model check with four extras done', '(%s %s)' % (d.get('status'), d.get('reason', '')))
        if d.get('status') == 'done':
            feats = (d.get('model_check') or {}).get('features') or {}
            check(sorted(feats) == sorted(e[0] for e in EX) and all(abs(f['diff_mm']) < 0.6 for f in feats.values()),
                  'every extra groove reads where the plate has it', str({k: f.get('diff_mm') for k, f in feats.items()}))
            check(any('model check [%s]' % model.label() in l for l in logs) and any('modelcheck p7x' in l for l in logs),
                  'the model check and the follow-up command are in the operator log')
        check(not bridge.violations and bridge.min_clearance > 10.0 and np.max(np.abs(bridge.q - bridge.home)) < 1e-6,
              'bounds, clearance, arm home', 'violations %s, clearance %.1f' % (bridge.violations[:2], bridge.min_clearance))
        bridge.stop()

        # ------------------------------------------------ 8. the adapter's reading rules
        print('8. reading rules')
        bridge, ctx, logs, cancel = make(tags_map, model, noise_mm=0.0)
        bridge._stand_at(106)
        plan = pl.plan_for_tag(106, tags_map)
        rig = rg.BridgeRig(ctx, plan, tc.design_stop_pose(106), 0.0, True, bridge.tip_off, rg.RigOptions(**FAST), view_fn)
        time.sleep(0.2)
        x, y = plan.surface[0]
        tip = rig.to_arm([x, y, 0.0])
        nominal = plan.stop.to_arm([x, y, 0.0])
        check(np.linalg.norm(tip - nominal) < 60.0, 'to_arm agrees with the nominal plan', '(%.1f mm)' % np.linalg.norm(tip - nominal))
        check(abs(rig.to_arm([x, y, 10.0])[2] - tip[2] - 10.0) < 0.2, 'plate z is arm z')
        ok = rig.move_tip(tip + np.array([0.0, 0.0, 100.0]))
        j, raw, side = rig.read()
        check(ok and side == sn.SIDE_FAR and raw is None, '100 mm up: out of range on the far side', rig.last_read_note)
        true_top = bridge.sim.T_inv[:3, :3] @ np.array([x, y, 0.0]) + bridge.sim.T_inv[:3, 3]
        # commanded z that puts the PHYSICAL tip where asked (the arm's zeros are the model's, not nominal)
        rig.move_tip([tip[0], tip[1], true_top[2] + 3.0])
        Rc, pc = bridge._fk(bridge.q)
        Rp, pp = bridge._phys(bridge.q)
        dz = float((pp + Rp @ bridge.tip_off)[2] - (pc + Rc @ bridge.tip_off)[2])     # physical - commanded tip z
        true_top = true_top - np.array([0.0, 0.0, dz])
        rig.move_tip([tip[0], tip[1], true_top[2] + 3.0])
        j, raw, side = rig.read()
        check(side == sn.SIDE_OK and abs(raw + 3.0 / model.cos_beam) < 0.5, '3 mm above the surface reads about -3.8',
              '(%s, %s)' % (raw, rig.last_read_note))
        check(np.max(np.abs(np.asarray(j) - bridge.q)) < 1e-9, 'the joints returned are the arm\'s')
        # the arm's Ethernet link drops (no valid pose for a while): the reading waits, says so, and goes on
        rig.o.state_warn_s, rig.o.state_timeout_s = 0.3, 3.0
        bridge.link_down_until = time.time() + 1.2
        t0 = time.time()
        j2, raw2, side2 = rig.read()
        check(side2 == sn.SIDE_OK and abs(raw2 - raw) < 0.05 and 1.0 < time.time() - t0 < 2.5
              and any('arm link drop?' in l for l in logs) and any('is back after' in l for l in logs),
              'a 1.2 s arm-state outage is waited out, logged, and the reading is the same',
              '(%.2f s, raw %s)' % (time.time() - t0, raw2))
        bridge.link_down_until = time.time() + 60.0
        try:
            rig._t_move_end = time.time()
            rig.read()
            check(False, 'an outage longer than the limit still aborts')
        except Exception as e:
            check(type(e).__name__ == 'Abort' and 'no valid /arm/state' in str(e), 'an outage longer than the limit still aborts', '(%s)' % e)
        bridge.link_down_until = 0.0
        rig.o.state_warn_s, rig.o.state_timeout_s = 1.0, 1.0
        time.sleep(0.2)
        rig.move_tip([tip[0], tip[1], true_top[2] - 14.0 * model.cos_beam])
        j, raw, side = rig.read()
        check(side == sn.SIDE_NEAR, 'too close is reported as near', '(%s %s)' % (side, rig.last_read_note))
        rig.move_tip([tip[0], tip[1], true_top[2] + 60.0])
        far_flange = rig._flange_of([tip[0] + 2000.0, tip[1], tip[2]])
        n0 = bridge.n_cart
        check(rig.move_tip([tip[0] + 2000.0, tip[1], tip[2]]) is False and bridge.n_cart == n0,
              'a target beyond the reach bound is refused without a command', str(tc.check_bounds(far_flange)[1]))
        a = np.array([-520.0, 500.0, -300.0])
        b = np.array([520.0, 500.0, -300.0])
        check(tc.check_bounds(a)[0] and tc.check_bounds(b)[0] and not rig._line_ok(a, b)[0],
              'a chord that cuts inside 0.65 m below the base plane is caught')
        rig._flange_cmd = None
        bridge._set_q(np.array([-60.0, -100.0, 100.0, -120.0, -60.0, 20.0]))
        time.sleep(0.1)
        check(rig.move_tip(tip + np.array([0.0, 0.0, 100.0])) is False and any('neither at the home' in l for l in logs),
              'an arm in an arbitrary pose is not moved')
        bridge.sensor_silent = True
        time.sleep(0.3)
        time.sleep(1.0)
        check(not rig.sensor_alive(), 'sensor_alive() goes false within about a second')
        try:
            rig._t_move_end = time.time()
            rig.read()
            check(False, 'a silent sensor aborts the reading')
        except Exception as e:
            check(type(e).__name__ == 'Abort', 'a silent sensor aborts the reading', '(%s)' % e)
        rig.close()
        check(rg.edge_angle_deg([0, 0, 0, 10, 0, 0, 0, 0]) == 0.0 and abs(rg.edge_angle_deg([0, 0, 1, 10, 0, 0, 0, 0]) + 5.71) < 0.01,
              'edge angle as mobile_controller.tag_edge_angle_deg')
        bridge.stop()
    finally:
        shutil.rmtree(root, ignore_errors=True)
    print('\n%d ok, %d failed' % (N_OK, N_FAIL))
    return 1 if N_FAIL else 0


if __name__ == '__main__':
    sys.exit(main())

#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Offline checks of KTL item 1 in its 2026-12-14 form (robot_ui.ktl_test.
run_tcp_repeatability, teach_point, the plugin ktl_repeatability): a fake
base that stops with an error on each tag and reports its pose, a fake arm
that goes where it is sent, and a hand_cam model that images a tag FIXED in
the world from the arm's true pose. Nothing touches ROS; records go to a
temp dir.

    source devel/setup.bash && python3 src/robot_ui/tools/check_ktl_tcp_repeat.py
"""
import math
import os
import shutil
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', 'plugins'))

import check_ktl_test as B                                  # noqa: E402  (fake bridge, temp KTL dir)
from apriltag_nav import joint_offset_cmd as JC             # noqa: E402
from robot_ui import ktl_test as K                          # noqa: E402
from robot_ui import tip_check as TC                        # noqa: E402

# The world -> arm transform re-reads robot.yaml / the tf yaml on every call
# (0.3 s each); the files do not change during this check.
import functools                                            # noqa: E402
from apriltag_nav import paths as _paths                    # noqa: E402
from apriltag_nav import arm_transform as _AT               # noqa: E402
_paths.load_yaml_block = functools.lru_cache(maxsize=None)(_paths.load_yaml_block)
_AT.load_yaml_block = _paths.load_yaml_block
_AT.tf_chain.load_transform = functools.lru_cache(maxsize=None)(_AT.tf_chain.load_transform)

TMP = B.TMP
PTS = os.path.join(TMP, 'points.yaml')
IMG = os.path.join(TMP, 'img')
N_OK = N_FAIL = 0
HOME = TC.home_joints_deg().tolist()
WORK = [-60.0, -70.0, 100.0, -120.0, -90.0, 10.0]
DET_SCALE = 0.09 / 0.06            # the detector assumes 90 mm, the tags are 60 mm
T_FLANGE_CAM = JC.pose_to_T([30.0, -330.0, 150.0, 0.0, 0.0, 0.0])


def check(cond, what, detail=''):
    global N_OK, N_FAIL
    if cond:
        N_OK += 1
        print(f'  ok   {what}')
    else:
        N_FAIL += 1
        print(f'  FAIL {what}' + (f'  [{detail}]' if detail else ''))


def pose_plus(p, dx_mm=0.0, dy_mm=0.0, dth=0.0):
    return TC._Pose(p.x + dx_mm / 1000.0, p.y + dy_mm / 1000.0, p.theta + dth)


class World(B.FakeBridge):
    """Base + arm + hand_cam. `sd_stop` mm / `sd_stop_deg`: how far each
    arrival is from the design stop (the TRUE pose). `sd_meas` mm /
    `sd_meas_deg`: error of the reported /robot_pose against the true one.
    `arm_bias`: {stop tag: (dx, dy) mm} added to where the arm really lands."""

    def __init__(self, sd_stop=3.0, sd_stop_deg=0.15, sd_meas=0.0, sd_meas_deg=0.0,
                 arm_bias=None, seed=3):
        super().__init__({}, 0.0, seed)
        self.sd = (sd_stop, sd_stop_deg, sd_meas, sd_meas_deg)
        self.arm_bias = arm_bias or {}
        self.true_pose = None
        self.meas_pose = None
        self.pose_stamp = 0.0
        self.flange = None              # true flange pose in the arm frame (4x4), None = home
        self.tcp = [0.0] * 6
        self.arm_calls = []
        self.fail_arm_move = None       # 1-based number of the arm move that fails
        self.hide_marker_visits = {}    # GOTO number -> marker id not seen
        self.tags_world = {}
        self.offsets_cmd = False
        self.cancel_at_arm_move = None
        self.order = []                 # 'home<n>' / 'goto<n>' in the order they happened

    def arm_offsets_cmd_enabled(self):
        return self.offsets_cmd

    def send_task_command(self, cmd):
        super().send_task_command(cmd)
        if cmd.startswith('GOTO'):
            self.order.append('goto%d' % self.n_goto)
        if cmd.startswith('GOTO') and self.goto_ok:
            r = self.rng
            d = TC.design_stop_pose(self.tag)
            self.true_pose = pose_plus(d, r.gauss(0, self.sd[0]), r.gauss(0, self.sd[0]),
                                       r.gauss(0, self.sd[1]))
            self.meas_pose = pose_plus(self.true_pose, r.gauss(0, self.sd[2]),
                                       r.gauss(0, self.sd[2]), r.gauss(0, self.sd[3]))
            self.pose_stamp = time.time() + 0.01

    def place(self, tag, exact=True):
        """Put the base on `tag` without a GOTO (teaching)."""
        self.tag = tag
        self.true_pose = self.meas_pose = TC.design_stop_pose(tag)
        self.pose_stamp = time.time()

    def robot_pose_snapshot(self):
        p = self.meas_pose
        return None if p is None else {'x': p.x, 'y': p.y, 'theta': p.theta, 'id': self.tag,
                                       'flag': True, 'stamp': self.pose_stamp}

    def arm_snapshot(self):
        return {'pose_valid': True, 'tcp_pose': list(self.tcp), 'joints': list(self.joints)}

    def arm_move_cart(self, pose, vel=30.0, acc=50.0, timeout=60.0, linear=True, physical=False):
        self.arm_calls.append(('cart', [round(float(v), 3) for v in pose], bool(linear), bool(physical)))
        n = sum(1 for c in self.arm_calls if c[0] == 'cart')
        if self.cancel_at_arm_move == n:
            self.stop_now = True
        if self.fail_arm_move == n:
            return False, 'move_cart failed: MoveL error 14'
        T = JC.pose_to_T(pose)
        bx, by = self.arm_bias.get(self.tag, (0.0, 0.0))
        T[0, 3] += bx / 1000.0
        T[1, 3] += by / 1000.0
        self.flange = T
        self.tcp = [float(v) for v in pose]
        self.joints = list(WORK)
        return True, 'move_cart ok'

    def arm_home(self, timeout=60.0):
        self.arm_calls.append(('home',))
        if getattr(self, 'fail_home', False):
            return False, 'home via pose not reached'
        self.order.append('home%d' % self.n_goto)
        self.flange = None
        self.joints = list(HOME)
        return True, 'home'

    def cam_world(self):
        # cached per (base pose, lift): transform_world_to_arm re-reads the tf
        # yaml on every call, and this runs once per detection frame
        key = (id(self.true_pose), self.lift_mm)
        if getattr(self, '_aw_key', None) != key:
            self._aw_key = key
            self._wa = K._inv4(K.arm_T_world(self.true_pose, self.lift_mm / 1000.0))
        return self._wa @ self.flange @ T_FLANGE_CAM

    def latest_detections(self, cam='front_cam', max_age_s=1.0):
        if cam != 'hand_cam':
            return super().latest_detections(cam, max_age_s)
        if self.flange is None:
            return []
        Tc = K._inv4(self.cam_world())
        out = []
        for mid, pw in self.tags_world.items():
            if self.hide_marker_visits.get(self.n_goto) == mid:
                continue
            p = Tc @ np.append(pw, 1.0)
            if abs(p[0]) > 0.25 * p[2] or abs(p[1]) > 0.2 * p[2] or p[2] <= 0:
                continue                        # outside the field of view
            out.append({'id': mid, 'pose_x': DET_SCALE * (p[0] + self.rng.gauss(0, 2e-5)),
                        'pose_y': DET_SCALE * (p[1] + self.rng.gauss(0, 2e-5)),
                        'pose_z': DET_SCALE * p[2], 'yaw': 1.5})
        return out

    def grab_image(self, cam, timeout):
        return np.zeros((4, 4, 3), np.uint8)


class Ctx(B.Ctx):
    def cancelled(self):
        return bool(getattr(self.bridge, 'stop_now', False))


TEACH = {'P1': [-200.0, 800.0, 250.0, 180.0, 0.0, 20.0],
         'P2': [-120.0, 950.0, 250.0, 180.0, 0.0, 35.0]}
MARK = {'P1': 25, 'P2': 26}


def teach(world, at_tag=106, path=PTS):
    """Teach P1 / P2 at `at_tag` and fix a tag under each camera view."""
    world.place(at_tag)
    for name, tcp in TEACH.items():
        world.flange = JC.pose_to_T(tcp)
        world.tcp, world.joints = list(tcp), list(WORK)
        cam = world.cam_world()
        world.tags_world[MARK[name]] = (cam @ np.array([0.012, -0.020, 0.300, 1.0]))[:3]
        mp = world.meas_pose
        K.teach_point(name, tcp, WORK, {'x': mp.x, 'y': mp.y, 'theta': mp.theta, 'id': at_tag},
                      world.lift_mm / 1000.0, {'id': MARK[name]}, path=path)
    world.arm_home()
    world.arm_calls = []


def settings(**kw):
    d = dict(settle_s=0.0, dry_run=False, points_path=PTS, root=TMP, image_root=IMG)
    d.update(kw)
    return K.TcpRepeatSettings(**d)


def main():
    print('geometry')
    p106 = TC.design_stop_pose(106)
    T = K.arm_T_world(p106, 0.0)
    check(np.allclose(T[:3, :3].T @ T[:3, :3], np.eye(3), atol=1e-9), 'world -> arm is a rigid transform')
    T2 = K.arm_T_world(p106, 0.05)
    check(abs((T2[2, 3] - T[2, 3]) + 0.05) < 1e-9 and np.allclose(T2[:2, 3], T[:2, 3]),
          'a raised lift lowers the world in the arm frame by exactly the lift')
    w = World()
    teach(w)
    e = K.load_tcp_points(PTS)
    check(set(e) == {'P1', 'P2'} and e['P1']['stop_tag'] == 106 and e['P1']['joint_offsets_applied'],
          'teach_point stores both points with the stop, lift, joints and both world poses')
    back = K.tcp_target(e['P1'], p106, 0.0, physical=False)
    check(np.allclose(back, TEACH['P1'], atol=1e-6),
          'replayed at the taught stop with the taught base pose, the target IS the taught reading')
    p105 = TC.design_stop_pose(105)
    other = K.tcp_target(e['P1'], p105, 0.0, physical=False)
    d = math.hypot(other[0] - back[0], other[1] - back[1])
    check(abs(d - 1000.0 * math.hypot(p105.x - p106.x, p105.y - p106.y)) < 0.05
          and abs(other[2] - back[2]) < 1e-6,
          f'from the other stop the same world point is the stop spacing away in the arm frame ({d:.1f} mm)')
    corr = JC.load_default(skip_z=True)
    if corr.enabled:
        q = [-75.0, -80.0, 95.0, -105.0, -90.0, 15.0]
        C = JC.T_to_pose(corr.fk(np.asarray(q)))
        P, applied = K.physical_flange_T(C, q, corr)
        cmd, info = corr.pose_for_physical(JC.T_to_pose(P), lambda _p: q)
        check(applied and np.allclose(JC.pose_to_T(cmd), JC.pose_to_T(C), atol=1e-7)
              and info['corr_deg'] > 0.3,
              f"physical pose: arm_node's own correction of it gives back the taught reading "
              f"(offsets {info['corr_mm']:.1f} mm / {info['corr_deg']:.2f} deg)")
    else:
        check(True, 'joint offsets not loaded here — physical form not exercised')
    sc, cfg = K.hand_cam_scale(0.060)
    check(cfg and abs(sc - 0.060 / cfg) < 1e-12, f'hand_cam scale for a 60 mm tag: x{sc:.4f} (detector {cfg} m)')

    print('statistics')
    S = [('P1', 106, 0, 0), ('P1', 106, 2, 0), ('P1', 105, 6, 0), ('P1', 105, 8, 0),
         ('P2', 106, 0, 0), ('P2', 106, 0, 0), ('P2', 105, 0, 0), ('P2', 105, 0, 0)]
    st = K.tcp_repeat_stats(S, ['P1', 'P2'], (106, 105), 2)
    r1 = st['points'][0]
    check(abs(r1['l_bar_mm'] - 3.0) < 1e-9 and abs(r1['l_bar_a_mm'] - 1.0) < 1e-9
          and abs(r1['between_stops_mm'] - 6.0) < 1e-9 and r1['n'] == 4,
          'pooled deviation 3.0, each stop alone 1.0, 6.0 between the two stops')
    check(abs(st['value_mm'] - 1.5) < 1e-9 and st['complete'] and st['pass'],
          'value = mean of the two points (3.0 and 0.0 -> 1.5); complete; pass')
    check(not K.tcp_repeat_stats(S[:-1], ['P1', 'P2'], (106, 105), 2)['complete'],
          'one value short at one stop: not complete, so not a pass')

    print('a full run: perfect pose report, perfect arm')
    w = World(sd_stop=3.0, sd_stop_deg=0.15)
    teach(w)
    c = Ctx(w)
    r = K.run_tcp_repeatability(c, settings())
    g = B.gotos(w)
    check(r and r['complete'] and g == [105] + [106, 105] * 5, f'1 positioning drive + 10 measured visits {g}')
    check(r['pass'] and r['value_mm'] < 0.2,
          f"stops scatter 3 mm / 0.15 deg, the tool lands on the same spot: {r['value_mm']} mm")
    rows = B.read_csv(os.path.join(sorted(d for d in (os.path.join(TMP, x) for x in os.listdir(TMP))
                                           if d.endswith('_tcp_repeatability'))[-1], 'runs.csv'))
    check(len(rows) == 20 and all(x['used'] == '1' for x in rows)
          and sum(1 for x in rows if x['point'] == 'P1' and x['stop_tag'] == '105') == 5,
          '20 rows: 5 per stop per point, all used')
    m0 = [x for x in rows if x['point'] == 'P1'][0]
    check(abs(float(m0['x_mm']) - 12.0) < 0.3 and abs(float(m0['y_mm']) + 20.0) < 0.3
          and abs(float(m0['range_mm']) - 300.0) < 1.0,
          f"readings are true mm although the detector assumes 90 mm ({m0['x_mm']}, {m0['y_mm']}, {m0['range_mm']})")
    check(all(x['image'] for x in rows) and len(os.listdir(os.path.join(IMG, os.listdir(IMG)[0]))) == 20,
          'one hand_cam frame saved per measurement')
    v1 = w.arm_calls[:8]
    kinds = [(a[0], a[2]) if a[0] == 'cart' else (a[0],) for a in v1]
    check(kinds == [('cart', False), ('cart', True), ('cart', True), ('cart', False), ('cart', True),
                    ('cart', True), ('home',)] + kinds[7:],
          f'per stop: above P1 (joint) / down / up / above P2 (joint) / down / up / home {kinds[:7]}')
    check(abs(v1[0][1][2] - v1[1][1][2] - 50.0) < 1e-6 and v1[0][1][:2] == v1[1][1][:2],
          'every point is entered straight down from 50 mm above')
    check(sum(1 for a in w.arm_calls if a[0] == 'home') == 10 and not any(a[3] for a in w.arm_calls if a[0] == 'cart'),
          'the arm is home before every drive; readings are sent as readings when the offsets are off')

    print('pose report noise, and a stop-dependent arm bias')
    w = World(sd_stop=3.0, sd_stop_deg=0.15, sd_meas=1.0, sd_meas_deg=0.05, seed=5)
    teach(w)
    r = K.run_tcp_repeatability(Ctx(w), settings())
    check(r['pass'] and 0.3 < r['value_mm'] < 4.0,
          f"1 mm / 0.05 deg of pose error per arrival shows as {r['value_mm']} mm")
    w = World(sd_stop=3.0, sd_stop_deg=0.15, arm_bias={105: (6.0, 0.0)}, seed=6)
    teach(w)
    r = K.run_tcp_repeatability(Ctx(w), settings())
    p1 = r['points'][0]
    check(abs(p1['between_stops_mm'] - 6.0) < 0.3 and abs(p1['l_bar_mm'] - 3.0) < 0.3
          and p1['l_bar_a_mm'] < 0.3 and p1['l_bar_b_mm'] < 0.3,
          f"arm 6 mm off at one stop: pooled {p1['l_bar_mm']}, each stop {p1['l_bar_a_mm']} / "
          f"{p1['l_bar_b_mm']}, between {p1['between_stops_mm']}")
    w = World(arm_bias={105: (30.0, 0.0)}, seed=7)
    teach(w)
    r = K.run_tcp_repeatability(Ctx(w), settings())
    check(r['complete'] and not r['pass'] and r['value_mm'] > 10.0, f"30 mm at one stop: FAIL ({r['value_mm']} mm)")

    print('physical targets when arm_node applies the joint offsets')
    w = World(seed=8)
    teach(w)
    w.offsets_cmd = True
    r = K.run_tcp_repeatability(Ctx(w), settings(count=1))
    check(r and all(a[3] for a in w.arm_calls if a[0] == 'cart'), 'every arm target is sent physical=True')
    e2 = K.load_tcp_points(PTS)
    tgt = K.tcp_target(e2['P1'], TC.design_stop_pose(106), 0.0, True)
    rd = JC.pose_to_T(TEACH['P1'])
    dT = JC.pose_to_T(tgt)
    ang = math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(rd[:3, :3].T @ dT[:3, :3]) - 1) / 2))))
    check(0.2 < ang < 3.0 and abs(tgt[2] - TEACH['P1'][2]) < 1e-6
          and math.hypot(tgt[0] - TEACH['P1'][0], tgt[1] - TEACH['P1'][1]) < 30.0,
          f'the physical form differs from the reading by the offsets ({ang:.2f} deg), z kept')

    print('invalid visits, failures, refusals')
    w = World(seed=9)
    teach(w)
    w.hide_marker_visits = {2: 25}                  # first measured visit: P1's tag not seen
    c = Ctx(w)
    r = K.run_tcp_repeatability(c, settings(count=2, frames=5))
    check(r['complete'] and r['pass'] and 'INVALID' in c.text() and len(B.gotos(w)) >= 6,
          f'a tag not seen: that value is invalid, the visits go on until every count is full ({len(B.gotos(w))} drives)')
    w = World(seed=10)
    teach(w)
    w.fail_arm_move = 2
    c = Ctx(w)
    r = K.run_tcp_repeatability(c, settings(count=2))
    n_g = len(B.gotos(w))
    check((not r['complete']) and 'arm move' in (r['stopped'] or '') and n_g == 2
          and not any(a[0] == 'home' for a in w.arm_calls),
          f"an arm move fails: the test stops, no home move, no further drive ({r['stopped']})")
    w = World(seed=11)
    teach(w)
    w.cancel_at_arm_move = 3
    r = K.run_tcp_repeatability(Ctx(w), settings(count=2))
    check(r['stopped'] == 'cancelled' and len([a for a in w.arm_calls if a[0] == 'cart']) == 3
          and not any(a[0] == 'home' for a in w.arm_calls), 'Stop during the arm moves: nothing is sent afterwards')
    w = World(seed=12)
    teach(w)
    c = Ctx(w)
    r = K.run_tcp_repeatability(c, settings(dry_run=True))
    check(r is None and B.gotos(w) == [] and w.arm_calls == [] and 'DRY RUN' in c.text()
          and 'stop 105 P2' in c.text(), 'dry run: targets at both stops listed, nothing moves')
    w = World(seed=13)
    c = Ctx(w)
    r = K.run_tcp_repeatability(c, settings(points_path=os.path.join(TMP, 'none.yaml')))
    check(r is None and 'not taught yet' in c.text() and B.gotos(w) == [], 'untaught points: refused')
    w = World(seed=14)
    teach(w)
    w.lift_mm = 20.0
    c = Ctx(w)
    r = K.run_tcp_repeatability(c, settings())
    check(r is None and 'lift' in c.text() and B.gotos(w) == [], 'lift not where the points were taught: refused')
    w = World(seed=15)
    teach(w)
    # the arm still stands where a point was taught: the run raises it to the
    # travel height, homes it, and only then drives
    low = list(TEACH['P1'])
    w.flange, w.tcp, w.joints = JC.pose_to_T(low), list(low), list(WORK)
    c = Ctx(w)
    r = K.run_tcp_repeatability(c, settings(count=1))
    travel_z = max(t[2] for t in TEACH.values()) + 50.0
    first = w.arm_calls[:2]
    check(r is not None and len(first) == 2 and first[0][0] == 'cart' and first[0][2] is True
          and first[0][3] is False and abs(first[0][1][2] - travel_z) < 1e-6
          and first[0][1][:2] == [round(v, 3) for v in low[:2]] and first[1] == ('home',),
          'arm not at home: straight up to the travel height, then home, then the run')
    check(w.order.index('home0') < w.order.index('goto1'), 'the arm is home before the first GOTO')
    w = World(seed=15)
    teach(w)
    high = list(TEACH['P1'])
    high[2] = 600.0
    w.flange, w.tcp, w.joints = JC.pose_to_T(high), list(high), list(WORK)
    w.fail_home = True
    c = Ctx(w)
    r = K.run_tcp_repeatability(c, settings(count=1))
    check(r is None and 'Arm home pose failed' in c.text() and B.gotos(w) == []
          and w.arm_calls == [('home',)],
          'already above the travel height: no lift; a refused home move stops before any drive')
    w = World(seed=15)
    teach(w)
    w.flange, w.tcp, w.joints = JC.pose_to_T(low), list(low), list(WORK)
    w.fail_arm_move = 1
    c = Ctx(w)
    r = K.run_tcp_repeatability(c, settings(count=1))
    check(r is None and 'lift before homing failed' in c.text() and B.gotos(w) == []
          and ('home',) not in w.arm_calls, 'a failed lift: no home move, no drive')
    w = World(seed=16)
    w.place(106)
    far = os.path.join(TMP, 'far.yaml')
    mp = w.meas_pose
    for name in ('P1', 'P2'):
        K.teach_point(name, [-200.0, 1500.0, 250.0, 180.0, 0.0, 0.0], WORK,
                      {'x': mp.x, 'y': mp.y, 'theta': mp.theta, 'id': 106}, 0.0, None, path=far)
    c = Ctx(w)
    r = K.run_tcp_repeatability(c, settings(points_path=far))
    check(r is None and 'out of bounds' in c.text() and B.gotos(w) == [], 'a point out of reach: refused before any drive')

    print('the plugin file')
    import ktl_repeatability as P
    check(P.DRY_RUN is True and P.COUNT == 5 and (P.TAG_FIRST, P.TAG_SECOND) == (106, 105)
          and P.MARKERS == {'P1': 25, 'P2': 26} and abs(P.TAG_SIZE_M - 0.06) < 1e-9,
          'as shipped: dry run, 5 visits per stop, stops 106 / 105, tags 25 / 26 of 60 mm')
    w = World(seed=17)
    c = Ctx(w)
    P.run(c)
    check(B.gotos(w) == [] and w.arm_calls == [], 'the plugin as shipped moves nothing')
    check(K.TCP_IMAGE_ROOT.startswith(TMP) and K.KTL_DIR.startswith(TMP),
          'records and frames of this check go to the temp dir')

    shutil.rmtree(TMP, ignore_errors=True)
    print(f'\n{N_OK} ok, {N_FAIL} failed')
    sys.exit(0 if N_FAIL == 0 else 1)


if __name__ == '__main__':
    main()

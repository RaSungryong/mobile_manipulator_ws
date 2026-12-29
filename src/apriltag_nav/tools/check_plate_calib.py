#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Offline check of the plate manual calibration (apriltag_nav.plate_calib).

No ROS, no robot: the procedure runs against plate_calib.sim.SimRig (the
plate's CAD shape, the planner URDF's kinematics, an oblique displacement
sensor) and the solved arm base pose is compared with the pose the simulator
was given.  What this does NOT show: how the real sensor behaves at a groove
wall (V-05), reach limits and body clearance of the real arm (V-04), and
anything about the ROS adapter, which does not exist yet.

    python3 tools/check_plate_calib.py [-v]
"""
import csv
import os
import shutil
import sys
import tempfile

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'src'))

from apriltag_nav.plate_calib import geometry as g              # noqa: E402
from apriltag_nav.plate_calib import plan as pl                 # noqa: E402
from apriltag_nav.plate_calib import procedure as pr            # noqa: E402
from apriltag_nav.plate_calib import sensor, sim                # noqa: E402
from apriltag_nav.plate_calib import solve as sv                # noqa: E402
from apriltag_nav.plate_calib import store as st                # noqa: E402

VERBOSE = '-v' in sys.argv
OK, FAILED = [0], [0]


def check(cond, text):
    if cond:
        OK[0] += 1
        if VERBOSE:
            print('  ok    ' + text)
    else:
        FAILED[0] += 1
        print('  FAIL  ' + text)


def section(title):
    print(title)


# Sections 1-15 are written for the OLD tag layout (the accepted plan table
# of 06_measurement_plan_kr.md, the 2026-12-11 records of tags 103-106): its
# map is kept as map_layout_before_20261229.yaml, and its robot.yaml had no
# per-tag stop columns. Section 16 checks the layout in use (map.yaml since
# 2026-12-29) with the shipped table.
import copy as _copy
with open(os.path.join(HERE, '..', 'config', 'map_layout_before_20261229.yaml')) as f:
    MAP_TAGS = yaml.safe_load(f)['tags']
with open(os.path.join(HERE, '..', 'config', 'robot.yaml')) as f:
    OLD_ROBOT = _copy.deepcopy(yaml.safe_load(f))
OLD_ROBOT['robot']['stop_offset_by_tag'] = {}
_stop_for_tag = pl.stop_for_tag


def _stop_for_tag_old_default(tag, map_tags=None, robot_yaml=None):
    if robot_yaml is None and map_tags is MAP_TAGS:
        robot_yaml = OLD_ROBOT
    return _stop_for_tag(tag, map_tags, robot_yaml)


pl.stop_for_tag = _stop_for_tag_old_default
MODEL = sensor.SensorModel()
TMP = tempfile.mkdtemp(prefix='plate_calib_check_')


def true_pose(stop, dx=7.0, dy=-12.0, dz=-15.0, dyaw=0.6, roll=0.3, pitch=-0.4):
    nom = stop.T_plate_arm()
    yaw = np.degrees(np.arctan2(nom[1, 0], nom[0, 0])) + dyaw
    return sim.pose_T(nom[0, 3] + dx, nom[1, 3] + dy, nom[2, 3] + dz, yaw, roll, pitch)


def pose_error(result, T):
    """(position error mm, yaw error deg, tilt error deg) of a result against the true 4x4."""
    Tr = np.array(result['T_plate_arm'])
    dp = float(np.linalg.norm(Tr[:3, 3] - T[:3, 3]))
    dR = Tr[:3, :3] @ T[:3, :3].T
    yaw = abs(np.degrees(np.arctan2(dR[1, 0], dR[0, 0])))
    tilt = np.degrees(np.arccos(max(-1.0, min(1.0, dR[2, 2]))))
    return dp, yaw, float(tilt)


def run(tag, session, T=None, e2g=None, resume=True, **rig_kw):
    plan = pl.plan_for_tag(tag, MAP_TAGS)
    T = true_pose(plan.stop) if T is None else T
    kw = dict(chain_err=sim.pose_T(12.0, -9.0, 6.0, 0.4), noise_mm=0.01)
    kw.update(rig_kw)
    hooks = {k: kw.pop(k) for k in ('sensor_dead', 'blind', 'cancel_after_reads', 'fail_move_after') if k in kw}
    rig = sim.SimRig(T, MODEL, **kw)
    for k, v in hooks.items():
        setattr(rig, k, v)
    out = pr.run_tag(rig, os.path.join(TMP, session), plan, MODEL, resume=resume, edge_to_groove_mm=e2g)
    return out, rig, plan, T


# =====================================================================
section('1. plate geometry')
check(float(g.height(-800.0, 300.0)) == 0.0, 'a land reads 0')
check(float(g.height(-600.0, 300.0)) == -20.0 and float(g.height(-400.0, 1200.0)) == -20.0, 'grooves are 20 deep')
WALL = -600.0 + g.GROOVE_HALF_W                      # the wall of the x = -600 groove on the plate-centre side
check(float(g.height(WALL - 0.1, 300.0)) == -20.0 and float(g.height(WALL + g.EDGE_CHAMFER + 0.01, 300.0)) == 0.0,
      'groove wall at %.2f mm from its centre (user-measured width ~%.1f, CAD 30.0)' % (g.GROOVE_HALF_W, 2 * g.GROOVE_HALF_W))
check(abs(float(g.height(WALL + 0.01, 300.0)) + g.EDGE_CHAMFER) < 0.02 and abs(float(g.height(WALL + 0.7, 300.0)) + 0.7) < 1e-6,
      'its top edge is a 45 deg chamfer, %.1f mm legs (user-measured: the face is ~2 mm)' % g.EDGE_CHAMFER)
check(not np.isfinite(g.height(420.0, 820.0)), 'a round recess returns nothing')
check(abs(float(g.height(0.0 + 100.0, 2495.0)) + 5.0) < 1e-9, 'chamfer: 5 mm down at 5 mm past its start')
check(not np.isfinite(g.height(100.0, 2501.0)) and not np.isfinite(g.height(1200.0, 2400.0)), 'nothing beyond the plate / in a corner notch')
check(g.on_land(-757.0, -601.0, 100.0) and not g.on_land(-508.0, 40.0, 100.0), 'on_land margin')

# =====================================================================
section('2. measurement plan = the accepted table (06_measurement_plan_kr.md)')
TABLE = {  # stop y: (yaw crossing ys, lane features, surface points)
    -2400: ((-2400, -1650), ['edge'], 10), -2000: ((-2400, -1300), ['ew', 'edge'], 13),
    -1600: ((-2350, -850), ['ew'], 16), -1200: ((-1950, -450), ['ew'], 16), -800: ((-1550, -100), ['ew'], 16),
    -400: ((-1100, 350), ['ew'], 16), 0: ((-750, 750), ['ew'], 16), 400: ((-350, 1100), ['ew'], 16),
    800: ((100, 1550), ['ew'], 16), 1200: ((450, 1950), ['ew'], 16), 1600: ((850, 2350), ['ew'], 16),
    2000: ((1300, 2400), ['ew', 'edge'], 13), 2400: ((1650, 2400), ['edge'], 10)}
all_ok, seen = True, set()
for tag in list(range(100, 126)):
    p = pl.plan_for_tag(tag, MAP_TAGS)
    ys, feats, n = TABLE[int(p.stop.stop_y)]
    seen.add((p.stop.zone, int(p.stop.stop_y)))
    got = (tuple(int(c.a[1]) for c in p.crossings[:2]), [c.kind for c in p.crossings[2:]], len(p.surface))
    if got != (ys, feats, n):
        all_ok = False
        print('     tag %d: %r, table %r' % (tag, got, (ys, feats, n)))
check(all_ok, 'tags 100-125: crossings, lane features and point counts match the table')
check(len(seen) == 26, 'the 26 plate-1 tags map onto 13 stops per side')
p106, p119 = pl.plan_for_tag(106, MAP_TAGS), pl.plan_for_tag(119, MAP_TAGS)
check(p106.stop.side == -1 and p119.stop.side == +1 and p106.stop.stop_y == 0 and p119.stop.stop_y == 0,
      'tag 106 (zone B) and 119 (zone C) are the y = 0 stops on opposite sides')
check(all(x < 0 for x, _ in p106.surface) and all(x > 0 for x, _ in p119.surface), 'each side measures its own half')
check(g.on_land(p106.surface[0][0], p106.surface[0][1], pl.FIRST_POINT_MARGIN), 'the first point is 100 mm clear of every feature')
a = p106.stop.to_arm([-600.0, 300.0, 0.0])
check(abs(a[0] + 300.0) < 1e-9 and abs(a[1] - 1010.0) < 1e-9 and abs(a[2] + 572.0) < 1e-9,
      'zone B: plate +y is arm -x, the plate is at arm +y')
a = p119.stop.to_arm([600.0, 300.0, 0.0])
check(abs(a[0] - 300.0) < 1e-9 and abs(a[1] - 1010.0) < 1e-9, 'zone C: mirrored')
p132, p144 = pl.plan_for_tag(132, MAP_TAGS), pl.plan_for_tag(144, MAP_TAGS)
check(p132.stop.plate == 2 and p132.stop.zone == 'D' and p144.stop.zone == 'E' and p132.stop.stop_y == p144.stop.stop_y == 0,
      'plate 2: tags 132 (D) and 144 (E) are its y = 0 stops')
try:
    pl.plan_for_tag(500, MAP_TAGS)
    check(False, 'a tag that is not beside a plate is refused')
except ValueError:
    check(True, 'a tag that is not beside a plate is refused')

# =====================================================================
section('3. edge finder on synthetic passes')
t = np.arange(0.0, 100.0, 0.2)
tilt = 0.0175 * t                                   # 1 deg of leftover tilt: 1.75 mm over the pass
raw = tilt.copy()
ok = np.ones(len(t), bool)
ok[(t > 35.05) & (t < 65.05)] = False               # abrupt on both sides
edges, info = sv.find_edges(t, raw, ok, 2)
check(abs(edges[0].t - 35.05) < 0.11 and abs(edges[1].t - 65.05) < 0.11 and edges[0].method == 'step',
      'abrupt groove under a 1 deg tilt: both edges within 0.1 mm (an absolute +-0.5 mm level would fail here)')
raw2, ok2 = tilt.copy(), np.ones(len(t), bool)
ok2[(t > 35.05) & (t < 57.5)] = False               # near edge abrupt, then a ramp up the far wall
ramp = (t >= 57.5) & (t < 65.05)
raw2[ramp] = tilt[ramp] - 1.32 * (65.05 - t[ramp]) / 0.7976
edges, info = sv.find_edges(t, raw2, ok2, 2)
check(edges[1].method == 'ramp_fit' and abs(edges[1].t - 65.05) < 0.02, 'far wall ramp: line fit puts the edge within 0.02 mm')
check(abs((edges[1].t - edges[0].t) - 30.0) < 0.12, 'groove width 30.0 from the two edges')
thr = t[(t > 50) & ok2 & (np.abs(raw2 - tilt) <= 0.5)].min()
check(65.05 - thr > 0.2, 'a threshold alone would have put that edge %.2f mm inside the groove' % (65.05 - thr))
raw3, ok3 = tilt.copy(), np.ones(len(t), bool)
ch = t >= 50.0
raw3[ch] = tilt[ch] - 1.25 * (t[ch] - 50.0)
ok3[t > 58.0] = False
edges, info = sv.find_edges(t, raw3, ok3, 1)
check(len(edges) == 1 and edges[0].method == 'ramp_fit' and abs(edges[0].t - 50.0) < 0.02, 'chamfered edge: the knee by line fit')
try:
    sv.find_edges(t, tilt, np.ones(len(t), bool), 2)
    check(False, 'a pass with no groove is an error')
except sv.SolveError:
    check(True, 'a pass with no groove is an error')

# =====================================================================
section('4. a full tag: the pose the simulator was given comes back')
out, rig, plan, T = run(106, 'ideal')
check(out['status'] == 'done', 'tag 106 (zone B) completes: %s' % out.get('reason', ''))
r = out['result']
dp, dyaw, dtilt = pose_error(r, T)
check(dp < 0.15 and dyaw < 0.01 and dtilt < 0.005, 'pose error %.3f mm, yaw %.4f deg, tilt %.4f deg (chain 15 mm / 0.4 deg off)' % (dp, dyaw, dtilt))
check(abs(r['pose']['yaw_deg'] - (-89.4)) < 0.01 and abs(r['pose']['roll_deg'] - 0.3) < 0.005 and abs(r['pose']['pitch_deg'] + 0.4) < 0.005,
      'yaw / roll / pitch read back as given')
check(r['quality']['groove_width_err_mm'] < 0.15, 'groove widths within 0.15 mm of 30.0: %s' % r['quality']['groove_widths_mm'])
check(r['crossings']['x_ns_lo']['edges'][1]['method'] == 'ramp_fit' and r['crossings']['x_ns_lo']['edges'][0]['method'] == 'step',
      'N-S groove: near edge abrupt, far edge by the ramp fit')
check(r['crossings']['x_ew']['edges'][0]['method'] == 'step' and r['crossings']['x_ew']['edges'][1]['method'] == 'step',
      'E-W groove: both edges abrupt')
check(r['plane']['n_points'] == 16 and r['plane']['rms_mm'] < 0.05, 'plane through 16 points, rms %.3f mm' % r['plane']['rms_mm'])
check(abs(r['quality']['recheck_dz_mm']) < 0.05, 'first point re-read at the end: %.3f mm' % r['quality']['recheck_dz_mm'])
check(rig.min_case_clearance > 8.0, 'the case never came closer than %.1f mm to the real surface' % rig.min_case_clearance)
check(out['front_cam_before'] is not None and out['front_cam_moved'] == dict(fore_mm=0.0, lateral_mm=0.0, angle_deg=0.0),
      'front_cam view stored before and after (D-27)')
rows = st.TagStore(os.path.join(TMP, 'ideal'), 106).load_rows()
check(len(rows) == out['n_readings'] and all(x['joints'] is not None for x in rows), 'every reading is in the raw file with its joint angles')
print('     readings %d, moves %d' % (rig.n_reads, rig.n_moves))

out, rig, plan, T = run(119, 'ideal')
dp, dyaw, dtilt = pose_error(out['result'], T) if out['status'] == 'done' else (9, 9, 9)
check(out['status'] == 'done' and dp < 0.15 and dyaw < 0.01, 'tag 119 (zone C): %.3f mm, %.4f deg' % (dp, dyaw))
for tag in (132, 144):
    out, rig, plan, T = run(tag, 'ideal')
    dp, dyaw, dtilt = pose_error(out['result'], T) if out['status'] == 'done' else (9, 9, 9)
    check(out['status'] == 'done' and dp < 0.15 and dyaw < 0.01, 'tag %d (plate 2, zone %s): %.3f mm, %.4f deg' % (tag, plan.stop.zone, dp, dyaw))

# =====================================================================
section('5. lane ends: the short edge, and the neighbour\'s edge-to-groove distance (D-20)')
out101, rig, plan101, T = run(101, 'ends')
check(out101['status'] == 'done', 'tag 101 (second from the end) completes: %s' % out101.get('reason', ''))
r = out101['result']
check(r['y_source'] == 'groove' and abs(r['edge_to_groove_measured_mm'] - 1290.0) < 0.25,
      'it measures the groove AND the edge: edge-to-groove %.2f mm (CAD 1290)' % r['edge_to_groove_measured_mm'])
out100, rig, plan100, T100 = run(100, 'ends')
dp, dyaw, _ = pose_error(out100['result'], T100) if out100['status'] == 'done' else (9, 9, 9)
check(out100['status'] == 'done' and dp < 0.25 and dyaw < 0.02, 'tag 100 (lane end) from the short edge: %.3f mm, %.4f deg' % (dp, dyaw))
check(out100['result']['y_source'].startswith('edge (CAD') and len(out100['result']['plane']['normal']) == 3
      and out100['result']['plane']['n_points'] == 10, 'end stop: 10 points, y from the edge with the CAD distance (flagged)')
# a plate whose real edge is 0.8 mm further out than the CAD says
y_edge = g.Y_EDGE
g.Y_EDGE = y_edge + 0.8
try:
    o101, _, _, _ = run(101, 'ends_long')
    e2g = o101['result']['edge_to_groove_measured_mm']
    check(abs(e2g - 1290.8) < 0.25, 'longer plate: tag 101 measures edge-to-groove %.2f mm' % e2g)
    o100, _, _, T100 = run(100, 'ends_long')
    err_cad = abs(np.array(o100['result']['T_plate_arm'])[1, 3] - T100[1, 3])
    d, src = pr.neighbour_edge_distance(os.path.join(TMP, 'ends_long'), plan100, MAP_TAGS)
    o100b = pr.resolve_tag(os.path.join(TMP, 'ends_long'), plan100, MODEL, edge_to_groove_mm=d)
    err_meas = abs(np.array(o100b['result']['T_plate_arm'])[1, 3] - T100[1, 3])
    check(src == 101 and err_cad > 0.6 and err_meas < 0.3,
          'tag 100: y error %.2f mm with the CAD distance, %.2f mm with tag 101\'s measured one' % (err_cad, err_meas))
    check(o100b['result']['y_source'].startswith('edge (measured'), 're-solved from the raw file, source recorded')
finally:
    g.Y_EDGE = y_edge

# =====================================================================
section('6. an arm that is not its model: joint zero errors and sag')
kw = dict(dq_deg=[0.0, -0.3, -0.5, 0.1, -0.1, -0.4], sag_mm_per_m2=3.0)
o1, rig1, plan, T = run(119, 'arm_a', seed=1, **kw)
o2, rig2, _, _ = run(119, 'arm_b', seed=2, **kw)
check(o1['status'] == 'done' and o2['status'] == 'done', 'completes with joint errors up to 0.5 deg and 3 mm/m^2 of sag')
if o1['status'] == 'done' and o2['status'] == 'done':
    a, b = o1['result'], o2['result']
    d = max(abs(a['pose'][k] - b['pose'][k]) for k in ('x_mm', 'y_mm', 'z_mm'))
    da = max(abs(a['pose'][k] - b['pose'][k]) for k in ('yaw_deg', 'roll_deg', 'pitch_deg'))
    check(d < 0.25 and da < 0.02, 'two runs at the same stop agree: %.3f mm, %.4f deg (repeatability)' % (d, da))
    dp, dyaw, dtilt = pose_error(a, T)
    print('     vs the true pose: %.2f mm, yaw %.3f deg, tilt %.3f deg  (the model error; not expected to vanish)' % (dp, dyaw, dtilt))
    check(a['quality']['groove_width_err_mm'] < 0.6, 'groove widths within 0.6 mm: %s' % a['quality']['groove_widths_mm'])
    print('     (the E-W width reads short because this arm is ~1 % longer than its model: a measured width is a local scale check)')
    hm = a['height_map']
    check('quadric' in hm and hm['quadric']['rms_after_mm'] < a['plane']['rms_mm'],
          'height map: plane rms %.3f mm, %.3f mm after the quadric' % (a['plane']['rms_mm'], hm['quadric']['rms_after_mm']))
    check(rig1.min_case_clearance > 6.0, 'case clearance stayed above %.1f mm' % rig1.min_case_clearance)

# =====================================================================
section('7. the first point (D-34)')
plan = pl.plan_for_tag(106, MAP_TAGS)
out, rig, _, _ = run(106, 'first_low', chain_err=sim.pose_T(5.0, 5.0, 25.0))
check(out['status'] == 'done', 'plate 25 mm LOWER than the chain says: found by the stepped descent')
check(rig.min_case_clearance > 8.0, '  and the case stayed %.1f mm clear' % rig.min_case_clearance)
out, rig, _, _ = run(106, 'first_high', chain_err=sim.pose_T(5.0, 5.0, -10.0))
check(out['status'] == 'done' and rig.min_case_clearance > 8.0,
      'plate 10 mm HIGHER than the chain says: found, case %.1f mm clear' % rig.min_case_clearance)
out, rig, _, _ = run(106, 'first_lost', chain_err=sim.pose_T(0.0, 0.0, 45.0))
zc = rig.to_arm([plan.surface[0][0], plan.surface[0][1], 0.0])[2]
lowest = min(p[2] for p in rig.lowest_commanded)
check(out['status'] == 'failed' and 'no surface found' in out['reason'], 'plate 45 mm lower: gives up (%s)' % out.get('reason'))
check(lowest >= zc - 30.0 - 1e-6 and abs(rig.lowest_commanded[-1][2] - (zc + 100.0)) < 1e-6,
      '  never below the estimate - 30 mm, and back up to + 100 mm afterwards')
check(st.TagStore(os.path.join(TMP, 'first_lost'), 106).load_rows(only_done=False) != [], '  the descent readings are kept')
out, rig, _, _ = run(106, 'first_dead', sensor_dead=True)
check(out['status'] == 'failed' and rig.n_moves == 0, 'sensor not sending: refused before any move')
out, rig, _, _ = run(106, 'first_blind', chain_err=sim.pose_T(0.0, 0.0, 0.0), blind=True)
lowest = min(p[2] for p in rig.lowest_commanded)
zc = rig.to_arm([plan.surface[0][0], plan.surface[0][1], 0.0])[2]
check(out['status'] == 'failed' and abs(lowest - (zc - 30.0)) < 1e-6, 'a sensor that never reads: stops at the limit and fails')
print('     (in that case the case bottom ended %.1f mm from the surface: the residual risk the user accepted)' % rig.min_case_clearance)

# =====================================================================
section('8. interruption and resume (D-30, D-32)')
ref, _, _, T = run(107, 'resume_ref')
part, rig_a, _, _ = run(107, 'resume', cancel_after_reads=300)
check(part['status'] == 'cancelled' and 0 < len(st.TagStore(os.path.join(TMP, 'resume'), 107).done_steps()) < len(pl.plan_for_tag(107, MAP_TAGS).steps()),
      'cancelled mid-tag: status cancelled, some steps done')
n_kept = len(st.TagStore(os.path.join(TMP, 'resume'), 107).load_rows())    # readings of the steps the first pass finished
other, _, _, _ = run(108, 'resume')                                  # another tag in the same session
before = open(os.path.join(TMP, 'resume', 'tag108.yaml')).read()
cont, rig_b, _, _ = run(107, 'resume')
check(cont['status'] == 'done' and cont['attempt'] == 1 and 'resumed' in cont['note'], 'same base position: continues (%s)' % cont.get('note'))
# the step that was under way when the run was cut is repeated in full; the finished steps are not
check(n_kept > 100 and abs(rig_b.n_reads - (ref['n_readings'] - n_kept)) <= 15,
      'the second pass re-read only what was left (%d readings; %d of %d were kept from the first pass)'
      % (rig_b.n_reads, n_kept, ref['n_readings']))
d = max(abs(cont['result']['pose'][k] - ref['result']['pose'][k]) for k in ('x_mm', 'y_mm', 'z_mm'))
check(d < 0.25, 'resumed result equals an uninterrupted run within %.3f mm' % d)
steps = [x['step'] for x in st.TagStore(os.path.join(TMP, 'resume'), 107).load_rows()]
check(len(steps) == cont['n_readings'] and len(set(steps)) == len(pl.plan_for_tag(107, MAP_TAGS).steps()),
      'the half-done step of the first pass is not mixed into the result')
check(open(os.path.join(TMP, 'resume', 'tag108.yaml')).read() == before and other['status'] == 'done',
      'the other tag of the session is untouched')
part, _, _, _ = run(109, 'resume', cancel_after_reads=150)
moved, rig_c, _, _ = run(109, 'resume', view=dict(fore_mm=3.4, lateral_mm=-0.8, angle_deg=0.05))
check(moved['status'] == 'done' and moved['attempt'] == 2 and 'started over' in moved['note'],
      'base moved 2.2 mm (front_cam): that tag starts over (%s)' % moved.get('note'))
check(os.path.isfile(os.path.join(TMP, 'resume', 'tag109_raw_attempt1.csv')), '  and the earlier readings are kept, not deleted')
again, _, _, _ = run(107, 'resume')
check(again['status'] == 'done' and again['attempt'] == 2 and 'measured again' in again['note'],
      'a finished tag run again in the same session is a new attempt, old raw file kept')
old = st._read_yaml(os.path.join(TMP, 'resume', 'tag107_attempt1.yaml'))
check(old is not None and old['status'] == 'done' and old['result']['pose'] == cont['result']['pose'],
      '  and the earlier RESULT is kept too (tag107_attempt1.yaml)')
check(st.list_session_tags(os.path.join(TMP, 'resume')) == [107, 108, 109], 'archived files are not listed as tags')


class DeafSpotRig(sim.SimRig):
    """Returns nothing while the tip is over one spot (the chain put a point on a groove or a recess)."""
    spot = None

    def _sense(self):
        tip, _ = self._physical()
        if self.spot is not None and np.hypot(tip[0] - self.spot[0], tip[1] - self.spot[1]) < 5.0:
            return None, sensor.SIDE_FAR
        return sim.SimRig._sense(self)


plan = pl.plan_for_tag(106, MAP_TAGS)
T = true_pose(plan.stop)
rig = DeafSpotRig(T, MODEL, chain_err=sim.pose_T(12.0, -9.0, 6.0, 0.4), noise_mm=0.01)
rig.spot = rig.to_arm([plan.surface[9][0], plan.surface[9][1], 0.0])[:2]
out = pr.run_tag(rig, os.path.join(TMP, 'skip'), plan, MODEL)
rows = st.TagStore(os.path.join(TMP, 'skip'), 106).load_rows()
sk = [x for x in rows if x['phase'] == 'skipped']
dp, dyaw, _ = pose_error(out['result'], T) if out['status'] == 'done' else (9, 9, 9)
check(out['status'] == 'done' and len(sk) == 1 and sk[0]['step'] == 's09' and out['result']['plane']['n_points'] == 15,
      'a surface point that will not read is skipped and recorded; the tag still completes with 15 points')
check(dp < 0.15 and dyaw < 0.01, '  pose still %.3f mm, %.4f deg' % (dp, dyaw))
zs = [x['target'][2] for x in rows if x['step'] == 's09' and x['target']]
check(max(zs) - min(zs) <= pr.Config.seek_max_plane + pr.Config.hop + 1e-6 and rig.min_case_clearance > 8.0,
      '  the search there went down %.0f mm at most; case %.1f mm clear' % (pr.Config.seek_max_plane, rig.min_case_clearance))
rig = DeafSpotRig(T, MODEL, chain_err=sim.pose_T(12.0, -9.0, 6.0, 0.4), noise_mm=0.01)
rig.spot = rig.to_arm([plan.surface[0][0], plan.surface[0][1], 0.0])[:2]
out = pr.run_tag(rig, os.path.join(TMP, 'skip0'), plan, MODEL)
check(out['status'] == 'failed', 'the FIRST point cannot be skipped: the tag fails (%s)' % out.get('reason'))
bad, rig_d, _, _ = run(110, 'resume', fail_move_after=40)
check(bad['status'] == 'failed' and 'move' in bad['reason'], 'a refused arm move fails the tag with the reason')
check(pr.same_view(None, dict(fore_mm=0, lateral_mm=0, angle_deg=0), pr.Config()) is False, 'no front_cam view = cannot resume')

# =====================================================================
section('9. applied file and the planner table (D-29, D-31, D-33)')
applied = os.path.join(TMP, 'plate_calib_plate1.yaml')
res106 = st.TagStore(os.path.join(TMP, 'ideal'), 106).read()['result']
res119 = st.TagStore(os.path.join(TMP, 'ideal'), 119).read()['result']
check(st.diff_applied(1, res106, applied) is None, 'a tag not applied yet has no difference to show')
st.apply_result(1, res106, 'ideal', applied)
st.apply_result(1, res119, 'ideal', applied)
data = st.load_applied(1, applied)
check(sorted(data['tags']) == [106, 119] and data['tags'][106]['session'] == 'ideal' and data['tags'][106]['history'] == [],
      'two tags applied, each with its session')
new = yaml.safe_load(yaml.safe_dump(res106))
new['pose']['x_mm'] += 1.5
new['pose']['yaw_deg'] += 0.02
diff = st.diff_applied(1, new, applied)
check(abs(diff['x_mm'][2] - 1.5) < 1e-6 and abs(diff['yaw_deg'][2] - 0.02) < 1e-6 and diff['y_mm'][2] == 0.0,
      'the difference is shown before applying')
keep119 = dict(st.load_applied(1, applied)['tags'][119])
st.apply_result(1, new, 'second', applied)
data = st.load_applied(1, applied)
e = data['tags'][106]
check(e['session'] == 'second' and abs(e['x_mm'] - new['pose']['x_mm']) < 1e-9 and len(e['history']) == 1
      and e['history'][0]['session'] == 'ideal' and abs(e['history'][0]['x_mm'] - res106['pose']['x_mm']) < 1e-9,
      're-calibrated tag: the new value replaces the old, the old one is in its history')
check(data['tags'][119] == keep119, 'the other tag\'s entry did not change')
try:
    st.apply_result(2, res106, 'ideal', os.path.join(TMP, 'plate_calib_plate2.yaml'))
    check(False, 'a plate-1 tag cannot be applied to plate 2')
except ValueError:
    check(True, 'a plate-1 tag cannot be applied to plate 2')
out_csv, n = st.export_planner_csv(1, applied, os.path.join(TMP, 'planner.csv'))
with open(out_csv) as f:
    table = list(csv.DictReader(f))
check(n == 2 and [x['tag_id'] for x in table] == ['106', '119'] and table[0]['session'] == 'second'
      and abs(float(table[0]['arm_base_x_mm']) - new['pose']['x_mm']) < 1e-3 and table[0]['lift_mm'] == '0.0',
      'planner table: one row per applied tag, with the session it came from')
check(list(table[0])[:9] == ['plate', 'tag_id', 'zone', 'arm_base_x_mm', 'arm_base_y_mm', 'arm_base_z_mm',
                             'arm_base_yaw_deg', 'arm_base_roll_deg', 'arm_base_pitch_deg']
      and all(abs(float(table[0]['arm_base_' + k]) - new['pose'][k]) < 1e-3 for k in st.POSE_KEYS)
      and not any(k in table[0] for k in st.POSE_KEYS),
      'planner table: the pose columns carry the names sent to the planner side (arm_base_*), all six filled')
from apriltag_nav import paths as _paths      # noqa: E402
check(os.path.basename(_paths.plate_calib_planner_csv_path(1)) == 'plate1_calib_arm_base_poses.csv'
      and os.path.basename(_paths.plate_calib_planner_csv_path(2)) == 'plate2_calib_arm_base_poses.csv',
      'planner table: file name as sent (plate<N>_calib_arm_base_poses.csv)')
check(os.path.isfile(os.path.join(TMP, 'ideal', 'tag106_raw.csv')) and os.path.isfile(os.path.join(TMP, 'resume', 'tag107_raw_attempt1.csv')),
      'raw files are never overwritten')

# =====================================================================
section('10. the waveform the robot showed (groove probe, tag 103, 2026-12-10)')


def rounded_ns_pass(seed, land, t0=20.0, t1=80.0, step=0.5, near=36.9, wall=67.34, slope=2.0, rng_far=-12.3):
    """A N-S pass as recorded: land, one shoulder sample, out of range, the far
    wall's ramp (slope 1 / sin 30 deg) whose top ~1.5 mm reads deeper than the
    wall line (rounded edge), land."""
    rng = np.random.RandomState(seed)
    tt = np.arange(t0, t1 + 1e-9, step)
    raw, okk = np.full(len(tt), land), np.ones(len(tt), bool)
    for i, x in enumerate(tt):
        if near - 0.5 < x <= near:
            raw[i] = land - 0.4                               # on the rounded near corner
        elif x > near and slope * (x - wall) < rng_far - land:
            okk[i] = False                                    # the groove floor is out of range
        elif x > near and x < wall + 1.4:
            line = slope * (x - wall)                         # the wall itself
            rnd = -0.5 * (wall + 1.4 - x) ** 2 / 1.4          # the rounded top: deeper than the line near the land
            raw[i] = land + min(line if line < -2.2 else min(line, rnd) - 0.3, rnd if x > wall else line)
    return tt, raw + rng.randn(len(tt)) * 0.04, okk


tf, rf, of = rounded_ns_pass(1, -1.61)
tb, rb, ob = rounded_ns_pass(2, -1.54)
ef, _ = sv.find_edges(tf, rf, of, 2)
eb, _ = sv.find_edges(tb[::-1], rb[::-1], ob[::-1], 2)
check(ef[1].method == 'ramp_fit' and eb[1].method == 'ramp_fit' and abs(ef[1].t - 67.34) < 0.08 and abs(eb[1].t - ef[1].t) < 0.06,
      'rounded far wall: the wall line from the deep ramp samples, forward %.3f / backward %.3f (true 67.34)' % (ef[1].t, eb[1].t))
check(ef[0].method == 'step' and abs(ef[0].t - eb[0].t) < 1e-9, 'near edge: in range -> out of range, same sample pair both ways')
check(abs(ef[1].slope - 2.0) < 0.1, 'the ramp slope is reported (%.2f = 1 / sin of the beam angle)' % ef[1].slope)
# the rim's chamfer sampled finely outnumbers the land: the land line must not follow it
tc = np.concatenate([np.arange(0.0, 46.0, 2.0), np.arange(46.0, 64.0, 0.2)])
rc = np.where(tc < 50.0, 0.0, -1.25 * (tc - 50.0))
oc = tc < 60.0
ec, info = sv.find_edges(tc, rc, oc, 1)
check(ec[0].method == 'ramp_fit' and abs(ec[0].t - 50.0) < 0.05 and abs(info['land_slope']) < 0.01,
      'a chamfer with more samples than the land: the knee is still at %.2f (land slope %.4f)' % (ec[0].t, info['land_slope']))

REAL = os.path.join(HERE, '..', '..', '..', 'log', 'apriltag_nav', 'plate_calib', 'probe_20261210_204543')
if os.path.isfile(os.path.join(REAL, 'tag103_raw.csv')):
    from apriltag_nav.plate_calib import probe as pb
    rows = st.TagStore(REAL, 103).load_rows(1)
    rep = pb.analyse_probe(rows, pl.plan_for_tag(103, MAP_TAGS), MODEL, ['x_ns_lo', 'x_ew'])
    ns, ew = rep['crossings']['x_ns_lo'], rep['crossings']['x_ew']
    check(all(ns[k]['edges'][1]['method'] == 'ramp_fit' and ns[k]['edges'][0]['method'] == 'step' for k in ('x_ns_lo_fwd', 'x_ns_lo_bwd')),
          'real record: N-S near edge abrupt, far edge a wall line, in both directions')
    check(abs(ns['bwd_minus_fwd']['wall_along_pass_mm']) < 0.05,
          'real record: the far wall found backward is %+.3f mm from forward (was 0.62 mm with the first edge finder)'
          % ns['bwd_minus_fwd']['wall_along_pass_mm'])
    check(abs(ew['bwd_minus_fwd']['centre_along_pass_mm']) < 0.05,
          'real record: E-W groove centre backward - forward %+.3f mm' % ew['bwd_minus_fwd']['centre_along_pass_mm'])
    wn = [ns[k]['width_mm'] - ns[k]['width_expected_mm'] for k in ('x_ns_lo_fwd', 'x_ns_lo_bwd')]
    we = [ew[k]['width_mm'] - ew[k]['width_expected_mm'] for k in ('x_ew_fwd', 'x_ew_bwd')]
    check(max(abs(v) for v in wn) < 0.3 and max(abs(v) for v in we) < 0.55,
          'real record: widths read %+.2f / %+.2f (N-S) and %+.2f / %+.2f (E-W, 0.5 mm steps) from what they should'
          % (wn[0], wn[1], we[0], we[1]))
    bc = rep['beam_check']
    check(29.0 < bc['from_wall_ramp_deg'] < 33.0 and 29.0 < bc['from_height_steps_deg'] < 33.0,
          'real record: the beam reads %.1f deg (height steps) and %.1f deg (wall ramp); robot.yaml says %.1f'
          % (bc['from_height_steps_deg'], bc['from_wall_ramp_deg'], bc['model_deg']))
else:
    print('     (the 2026-12-10 probe record is not on disk: real-record checks skipped)')

# a sensor whose beam is not at the model's angle (the probe read ~31 deg, robot.yaml has 37.1)
o_b, rig_b, plan_b, T_b = run(106, 'beam', beam_true_deg=30.5)
check(o_b['status'] == 'done', 'beam at 30.5 deg, model at %.1f: tag 106 completes: %s' % (MODEL.beam_angle_deg, o_b.get('reason', '')))
if o_b['status'] == 'done':
    dp, dyaw, dtilt = pose_error(o_b['result'], T_b)
    check(dp < 0.3 and dyaw < 0.01, '  pose error %.3f mm, yaw %.4f deg (the tip rides near the land, so the angle hardly enters)' % (dp, dyaw))
    bc = o_b['result']['beam_check']
    check(abs(bc['from_height_steps_deg'] - 30.5) < 1.0 and abs(bc['from_wall_ramp_deg'] - 30.5) < 1.0,
          '  the result reports it: %.1f deg from height steps, %.1f deg from the wall ramp'
          % (bc['from_height_steps_deg'], bc['from_wall_ramp_deg']))

# =====================================================================
section('11. front_cam view after every step (O-21)')
plan_v = pl.plan_for_tag(106, MAP_TAGS)
T_v = true_pose(plan_v.stop)
rig_v = sim.SimRig(T_v, MODEL, chain_err=sim.pose_T(12.0, -9.0, 6.0, 0.4), noise_mm=0.01)
calls, base_view = [0], dict(rig_v.view)


def moving_view():
    """The base shifts 1.2 mm / 0.03 deg between the views after s06 and after s07."""
    calls[0] += 1                      # call 1 = the start of the run, 2 and 3 = the start gate (arm out, after
    v = dict(base_view)                # one swing), call k + 3 = after the k-th step
    if calls[0] >= 11:
        v['lateral_mm'] += 1.2
        v['angle_deg'] += 0.03
    return v


rig_v.front_cam_view = moving_view
out_v = pr.run_tag(rig_v, os.path.join(TMP, 'views'), plan_v, MODEL)
fs = out_v.get('front_cam_steps') or []
check(out_v['status'] == 'done' and [e['step'] for e in fs] == plan_v.steps() and calls[0] == len(plan_v.steps()) + 4,
      'one view per step, in the plan\'s order (%d steps; + the start, the two of the start gate and the end)' % len(fs))
check(fs[6]['step'] == 's06' and fs[6]['d_lateral_mm'] == 0.0 and abs(fs[7]['d_lateral_mm'] - 1.2) < 1e-9
      and abs(fs[-1]['d_angle_deg'] - 0.03) < 1e-9, 'each view carries its change since the start of the run')
dr = out_v.get('front_cam_drift') or {}
check(abs(dr.get('max_lateral_mm', 0) - 1.2) < 1e-9 and dr.get('max_lateral_mm_at') == 's07'
      and dr.get('largest_step_change_at') == 's07', 'the summary names the step the base moved at: %s' % pr.drift_line(out_v))
check(sum('BASE HAS MOVED' in l for l in rig_v.logs) == 1 and sum('front_cam vs start' in l for l in rig_v.logs) == len(fs),
      'logged after every step; the warning comes once')
dp, dyaw, _ = pose_error(out_v['result'], T_v)
check(dp < 0.15 and abs(out_v['front_cam_moved']['lateral_mm'] - 1.2) < 1e-9,
      'the measurement itself goes on unchanged (pose %.3f mm); after - before still reported' % dp)
rig_q = sim.SimRig(T_v, MODEL, noise_mm=0.01)
out_q = pr.run_tag(rig_q, os.path.join(TMP, 'views_off'), plan_v, MODEL, cfg=pr.Config(view_every_step=False))
check(out_q['status'] == 'done' and not out_q.get('front_cam_steps') and out_q.get('front_cam_drift') is None,
      'view_every_step False: no per-step views')
p1, _, _, _ = run(107, 'views_resume', cancel_after_reads=300)
n1 = len(p1.get('front_cam_steps') or [])
p2, _, _, _ = run(107, 'views_resume')
st2 = [e['step'] for e in p2.get('front_cam_steps') or []]
check(p1['status'] == 'cancelled' and 0 < n1 < len(st2) and st2 == pl.plan_for_tag(107, MAP_TAGS).steps(),
      'a resumed run keeps the earlier views and adds the rest (%d + %d, none twice)' % (n1, len(st2) - n1))

# =====================================================================
section('12. joint zero offsets in the sensor model (analysis switch; tags 104-106, 2026-12-11, O-22)')
DQ = [0.0, -0.34, -0.53, 0.0, 0.0, 0.0]
m0 = sensor.SensorModel(dq_deg=np.zeros(6))
q_t = [-70.0, -75.0, 95.0, -110.0, -90.0, 20.0]
check(np.allclose(m0.tip(q_t), MODEL.tip(q_t), atol=1e-9) and np.allclose(m0.beam(q_t), MODEL.beam(q_t), atol=1e-12),
      'dq None and dq 0 are the same model')
m_dq = sensor.SensorModel(dq_deg=DQ)
check(2.0 < np.linalg.norm(m_dq.tip(q_t) - MODEL.tip(q_t)) < 30.0,
      'J2 / J3 offsets of -0.34 / -0.53 deg move the tip %.1f mm at this pose' % np.linalg.norm(m_dq.tip(q_t) - MODEL.tip(q_t)))
# two neighbouring stops that take y from DIFFERENT E-W grooves (104: y = -1200 on one side of the arm,
# 105: y = 0 on the other), same true pose error at both, an arm whose zeros are off by DQ
res = {}
for tag in (104, 105):
    out_j, _, plan_j, T_j = run(tag, 'dq_pair', dq_deg=DQ, seed=tag)
    rows_j = st.TagStore(os.path.join(TMP, 'dq_pair'), tag).load_rows()
    res[tag] = (out_j, sv.solve_tag(rows_j, plan_j, m_dq, None, sv.LAND_TOL), T_j)
ok12 = all(r[0]['status'] == 'done' for r in res.values())
check(ok12, 'both stops measured with the mis-zeroed arm')
if ok12:
    true_d = res[105][2][1, 3] - res[104][2][1, 3]
    d_urdf = res[105][0]['result']['pose']['y_mm'] - res[104][0]['result']['pose']['y_mm']
    d_dq = res[105][1]['pose']['y_mm'] - res[104][1]['pose']['y_mm']
    check(abs(d_urdf - true_d) > 4.0, 'solved with the URDF alone the distance between the two stops is %+.1f mm off '
          '(the two y values are biased in opposite directions)' % (d_urdf - true_d))
    check(abs(d_dq - true_d) < 0.5, 'solved with the offsets it is right to %.2f mm' % abs(d_dq - true_d))
    e_dq = max(pose_error(res[t][1], res[t][2])[0] for t in res)
    e_urdf = max(pose_error(res[t][0]['result'], res[t][2])[0] for t in res)
    check(e_dq < 0.3 < e_urdf, 'pose error %.2f mm with the offsets, %.1f mm without' % (e_dq, e_urdf))
    check(all(res[t][1]['plane']['rms_mm'] < 0.5 * res[t][0]['result']['plane']['rms_mm'] for t in res),
          'the flat plate reads flat again: plane rms %s -> %s mm' % (
              ['%.2f' % res[t][0]['result']['plane']['rms_mm'] for t in res], ['%.2f' % res[t][1]['plane']['rms_mm'] for t in res]))

# =====================================================================
section('13. model check: extra crossings in the groove probe (2026-12-14, O-22)')
from apriltag_nav.plate_calib import probe as pb13      # noqa: E402
stop13 = pl.plan_for_tag(104, MAP_TAGS).stop
EX13 = [('x_ew2', 'ew', 0, -860), ('x_ns_mid', 'ns', -600, -800), ('x_ns300', 'ns', -300, -600), ('x_ew_near', 'ew', -1200, -750)]
made = [pl.extra_crossing(stop13, *e) for e in EX13]
check([c.step for c in made] == [e[0] for e in EX13] and made[0].a == (-860.0, -50.0) and made[1].b == (-550.0, -800.0),
      'the four extra crossings of tag 104 are built (second E-W groove, N-S groove straight ahead, next N-S groove, near E-W)')
bad13 = [('x_ew', 'ew', 0, -860), ('x_q', 'ew', 1200, -860), ('x_q', 'ns', -600, -1180), ('x_q', 'ns', -300, -800),
         ('x_q', 'ns', 0, -800), ('x_q', 'ew', 0, -610), ('x_q', 'ns', -450, -800), ('x_q', 'zz', 0, 0), ('q', 'ew', 0, -860)]
refused = 0
for e in bad13:
    try:
        pl.extra_crossing(stop13, *e)
    except ValueError:
        refused += 1
check(refused == len(bad13), 'refused: a standard name, out of reach, at an intersection, beside a recess, no such groove, '
      'bad kind, bad name (%d of %d)' % (refused, len(bad13)))


def check13(name, dq):
    plan = pl.plan_for_tag(104, MAP_TAGS)
    plan.crossings += [pl.extra_crossing(plan.stop, *e) for e in EX13]
    rig = sim.SimRig(true_pose(plan.stop), MODEL, chain_err=sim.pose_T(12.0, -9.0, 6.0, 0.4), noise_mm=0.01, dq_deg=dq)
    out = pb13.run_model_check(rig, os.path.join(TMP, name), plan, MODEL)
    return out, st.TagStore(os.path.join(TMP, name), 104).load_rows(), plan, rig


o13, rows13, plan13, rig13 = check13('mc_perfect', None)
check(o13['status'] == 'done' and o13['steps'][-5:] == [e[0] for e in EX13] + ['recheck']
      and o13['probe_settings']['mode'] == 'model_check' and len(o13['probe_settings']['extra']) == 4,
      'the calibration procedure runs over the plan + the extras (%s; %d readings)' % (o13.get('reason', 'done'), rig13.n_reads))
if o13['status'] == 'done':
    f13 = o13['model_check']['features']
    check(sorted(f13) == sorted(e[0] for e in EX13) and all(abs(v['diff_mm']) < 0.4 for v in f13.values()),
          'a right arm reads every extra groove where the plate has it: %s mm' % {k: v['diff_mm'] for k, v in f13.items()})
    T13 = true_pose(plan13.stop)
    check(pose_error(o13['result'], T13)[0] < 0.2, 'and the pose is the calibration\'s own (%.2f mm from the true one)'
          % pose_error(o13['result'], T13)[0])
    check(rig13.min_case_clearance > 12.0, 'case clearance %.1f mm' % rig13.min_case_clearance)
DQ13 = [0.0, -0.34, -0.53, 0.0, 0.0, 0.0]
o13, rows13, plan13, rig13 = check13('mc_dq', DQ13)
check(o13['status'] == 'done', 'the same run with joint zeros off by -0.34 / -0.53 deg (%s)' % o13.get('reason', 'done'))
if o13['status'] == 'done':
    f_u = o13['model_check']['features']
    f_t = pb13.model_check(rows13, plan13, sensor.SensorModel(dq_deg=DQ13))['features']
    check(-19.0 < f_u['x_ew2']['diff_mm'] < -13.0, 'solved with the URDF the second E-W groove reads %+.1f mm off its 1200 mm '
          '(no drive record needed)' % f_u['x_ew2']['diff_mm'])
    check(-5.0 < f_u['x_ns_mid']['diff_mm'] < -2.5 and 1.5 < f_u['x_ew_near']['diff_mm'] < 4.0,
          'and the wall straight ahead / the near E-W crossing %+.1f / %+.1f mm' % (f_u['x_ns_mid']['diff_mm'], f_u['x_ew_near']['diff_mm']))
    check(all(abs(v['diff_mm']) < 0.4 for v in f_t.values()),
          'solved with the true offsets every extra is back: %s mm' % {k: v['diff_mm'] for k, v in f_t.items()})
    check(len(pb13.model_check_lines(o13['model_check'])) == 5, 'report text: one line per extra groove')
# the waveform probe is what it was; backward=False is new
o13 = pb13.run_probe(sim.SimRig(true_pose(stop13), MODEL, noise_mm=0.01), os.path.join(TMP, 'mc_plain'),
                     pl.plan_for_tag(104, MAP_TAGS), MODEL, surface_points=8)
check(o13['status'] == 'done' and sorted(o13['probe']['crossings']) == ['x_ew', 'x_ns_lo'] and 'model_check' not in o13
      and any(s_.endswith('_bwd') for s_ in o13['steps']), 'the waveform probe is unchanged: both directions, no model check')
o13 = pb13.run_probe(sim.SimRig(true_pose(stop13), MODEL, noise_mm=0.01), os.path.join(TMP, 'mc_fwd'),
                     pl.plan_for_tag(104, MAP_TAGS), MODEL, surface_points=8, crossings=['x_ew'], backward=False)
check(o13['status'] == 'done' and o13['steps'][-1] == 'x_ew_fwd' and not any(s_.endswith('_bwd') for s_ in o13['steps']),
      'backward=False: forward passes only')

# =====================================================================
section('14. start gate: the base must hold still with the arm out (O-23)')
plan_g = pl.plan_for_tag(106, MAP_TAGS)
T_g = true_pose(plan_g.stop)
HOME_V = dict(fore_mm=-1.6, lateral_mm=-4.44, angle_deg=-0.16)


def gate_run(name, views, cfg=None, plan=plan_g, **hooks):
    """views: what front_cam reads at call 1 (arm home), 2 (arm out), 3 (after swing 1) ...; the last
    entry repeats.  An entry is (d_lateral_mm, d_angle_deg) from HOME_V, or None = tag not seen."""
    rig = sim.SimRig(T_g, MODEL, chain_err=sim.pose_T(12.0, -9.0, 6.0, 0.4), noise_mm=0.01)
    for k, v in hooks.items():
        setattr(rig, k, v)
    n = [0]

    def view():
        e = views[min(n[0], len(views) - 1)]
        n[0] += 1
        if e is None:
            return None
        return dict(fore_mm=HOME_V['fore_mm'], lateral_mm=HOME_V['lateral_mm'] + e[0], angle_deg=HOME_V['angle_deg'] + e[1])
    rig.front_cam_view = view
    out = pr.run_tag(rig, os.path.join(TMP, name), plan, MODEL, cfg=cfg)
    return out, rig, n[0]


o_ref, rig_ref, _ = gate_run('gate_off', [(0.0, 0.0)], cfg=pr.Config(start_gate=False))
o_g, rig_g, _ = gate_run('gate_lean', [(0.0, 0.0), (0.30, -0.04)])           # tags 104 / 105: the lean, then still
gt = o_g.get('start_gate') or {}
check(o_g['status'] == 'done' and gt.get('checked') and gt.get('settled') and gt.get('cycles') == 1
      and not gt.get('moved_on_loading'), 'the usual lean (+0.30 mm / -0.04 deg) and then still: one swing, measured')
check(abs(gt['on_loading']['lateral_mm'] - 0.30) < 1e-9 and abs(gt['changes'][0]['angle_deg']) < 1e-9,
      'recorded: arm home -> arm out, and the change over the swing')
check(rig_g.n_moves == rig_ref.n_moves + 2 and 'start_gate' not in o_ref,
      'the gate costs two moves (out is the first descent\'s own move; the swing there and back); start_gate False = none')
z_top = float(rig_g.to_arm([plan_g.surface[0][0], plan_g.surface[0][1], 0.0])[2]) + pr.Config.travel_above
first3 = rig_g.lowest_commanded[:3]
far_g = max(plan_g.surface, key=lambda p: abs(p[1] - plan_g.surface[0][1]))
check(all(abs(m[2] - z_top) < 15.0 for m in first3) and np.allclose(first3[0], first3[2])
      and abs(first3[1][0] - float(rig_g.to_arm([far_g[0], far_g[1], 0.0])[0])) < 1e-6,
      'the gate moves at the travel height: above the first point, to the far end of the surface points, back')
check(pose_error(o_g['result'], T_g)[0] < 0.15 and pr.gate_line(o_g).startswith('start gate: arm out moved'),
      'the measurement is unchanged (pose %.3f mm)' % pose_error(o_g['result'], T_g)[0])
o_g, rig_g, _ = gate_run('gate_106', [(0.0, 0.0), (1.16, 0.10)])             # tag 106: moved when the arm went out, then still
gt = o_g.get('start_gate') or {}
check(o_g['status'] == 'done' and gt.get('settled') and gt.get('moved_on_loading')
      and any('MORE than the usual lean' in l for l in rig_g.logs),
      'the base moved 1.16 mm / 0.10 deg on loading and then stayed: measured, and said (the pose after the move)')
o_g, rig_g, _ = gate_run('gate_settles', [(0.0, 0.0), (0.6, 0.05), (1.0, 0.09), (1.05, 0.10), (1.05, 0.10)])
gt = o_g.get('start_gate') or {}
check(o_g['status'] == 'done' and gt.get('cycles') == 2 and gt.get('settled') and len(gt.get('changes')) == 2
      and sum('start gate, swing' in l for l in rig_g.logs) == 1,
      'still moving over the first swing, at rest over the second: starts after two')
creep = [(0.0, 0.0)] + [(0.3 + 0.3 * k, 0.04 * k) for k in range(12)]
o_g, rig_g, n_views = gate_run('gate_creep', creep)
gt = o_g.get('start_gate') or {}
rows_g = st.TagStore(os.path.join(TMP, 'gate_creep'), 106).load_rows()
check(o_g['status'] == 'failed' and 'does not hold still' in o_g['reason'] and gt.get('cycles') == pr.Config.gate_max_cycles
      and not gt.get('settled'), 'a base that keeps creeping (0.3 mm / 0.04 deg per swing) is REFUSED after %d swings'
      % pr.Config.gate_max_cycles)
check(len(rows_g) == 0 and rig_g.n_reads == 0 and min(m[2] for m in rig_g.lowest_commanded) > z_top - 15.0,
      'nothing was measured and the tip never went below the travel height')
o_g, rig_g, _ = gate_run('gate_creep', [(1.5, 0.2), (1.8, 0.2)])             # the next run: the base is elsewhere, and still
check(o_g['status'] == 'done' and o_g['attempt'] == 2 and (o_g.get('start_gate') or {}).get('settled'),
      'the next run of that tag starts over and measures once the base is at rest')
o_g, rig_g, _ = gate_run('gate_blind', [None])
check(o_g['status'] == 'done' and (o_g.get('start_gate') or {}).get('checked') is False
      and any('start gate NOT checked' in l for l in rig_g.logs),
      'no front_cam view at all (a rig without the camera): not checked, said so, measured')
o_g, rig_g, _ = gate_run('gate_lost', [(0.0, 0.0), None])
check(o_g['status'] == 'failed' and 'lost the drive tag' in o_g['reason'] and rig_g.n_reads == 0,
      'the tag lost once the arm is out: refused, nothing measured')
o_g, rig_g, _ = gate_run('gate_dead', [(0.0, 0.0)], sensor_dead=True)
check(o_g['status'] == 'failed' and rig_g.n_moves == 0, 'sensor silent: the arm does not leave home for the gate')
o_g, rig_g, _ = gate_run('gate_resume', [(0.0, 0.0), (0.3, 0.0)], cancel_after_reads=200)
n1_g = rig_g.n_moves
o_g2, rig_g2, _ = gate_run('gate_resume', [(0.0, 0.0), (0.3, 0.0)])
check(o_g['status'] == 'cancelled' and o_g2['status'] == 'done' and 'resumed' in (o_g2.get('note') or '')
      and (o_g2.get('start_gate') or {}).get('cycles') == 1 and np.allclose(rig_g2.lowest_commanded[0], rig_g2.lowest_commanded[2]),
      'a resumed run passes the gate again before its first remaining step')
plan_e = pl.plan_for_tag(100, MAP_TAGS)                                       # a lane-end stop: all points on one side
rig_e = sim.SimRig(true_pose(plan_e.stop), MODEL, noise_mm=0.01)
o_e = pr.run_tag(rig_e, os.path.join(TMP, 'gate_end'), plan_e, MODEL)
check(o_e['status'] == 'done' and (o_e.get('start_gate') or {}).get('settled'), 'a lane-end stop (tag 100) passes the gate too')
from apriltag_nav.plate_calib import probe as pb14              # noqa: E402
rig_p = sim.SimRig(T_g, MODEL, noise_mm=0.01)
seq = [(0.0, 0.0)] + [(0.3 + 0.3 * k, 0.04 * k) for k in range(12)]
cnt = [0]


def creeping():
    e = seq[min(cnt[0], len(seq) - 1)]
    cnt[0] += 1
    return dict(fore_mm=0.0, lateral_mm=e[0], angle_deg=e[1])


rig_p.front_cam_view = creeping
o_p = pb14.run_probe(rig_p, os.path.join(TMP, 'gate_probe'), pl.plan_for_tag(106, MAP_TAGS), MODEL, surface_points=8)
check(o_p['status'] == 'failed' and 'does not hold still' in o_p['reason'] and rig_p.n_reads == 0,
      'the groove probe (and so the model check) is held to the same gate')

# =====================================================================
section('15. the arm model of the result: URDF + the September joint zero offsets (user decision 2026-12-15, O-22)')
from apriltag_nav import tf_chain as tfc15                      # noqa: E402
m_cfg = sensor.SensorModel.from_config()
dq_cfg = np.asarray(tfc15.load_joint_offsets(), dtype=float)
check(m_cfg.dq_deg is not None and np.allclose(m_cfg.dq_deg, dq_cfg) and np.abs(dq_cfg).max() > 0.1,
      'from_config() carries config/tf/arm_joint_offsets.yaml: %s deg' % np.round(dq_cfg, 3).tolist())
m_urdf = sensor.SensorModel.from_config(dq_deg=None)
check(m_urdf.dq_deg is None and m_urdf.describe()['name'] == 'urdf' and m_cfg.describe()['name'] == 'urdf+joint_offsets'
      and np.allclose(m_cfg.describe()['joint_offsets_deg'], dq_cfg, atol=1e-6),
      'from_config(dq_deg=None) is the planner URDF; describe() names the model and its offsets')
cm = m_cfg.command_model()
check(cm.dq_deg is None and np.allclose(cm.tip(q_t), MODEL.tip(q_t), atol=1e-6) and m_urdf.command_model() is m_urdf
      and cm.beam_angle_deg == m_cfg.beam_angle_deg,
      'command_model() is the controller frame (nominal zeros), the same sensor')
check(sensor.SensorModel(dq_deg=[0.0] * 6).describe()['name'] == 'urdf', 'an all-zero offset set is the URDF')
# an arm whose zeros ARE off by the config offsets, measured and solved with the config model
m15 = sensor.SensorModel(dq_deg=dq_cfg)
res15 = {}
for tag in (104, 105):
    plan15 = pl.plan_for_tag(tag, MAP_TAGS)
    T15 = true_pose(plan15.stop)
    rig15 = sim.SimRig(T15, MODEL, chain_err=sim.pose_T(12.0, -9.0, 6.0, 0.4), noise_mm=0.01, dq_deg=dq_cfg, seed=tag)
    o15 = pr.run_tag(rig15, os.path.join(TMP, 'cfg_model'), plan15, m15)
    res15[tag] = (o15, T15, rig15, plan15)
ok15 = all(r[0]['status'] == 'done' for r in res15.values())
check(ok15, 'tags 104 / 105 measured on that arm with the offset model: %s' % [r[0].get('reason') or r[0]['status'] for r in res15.values()])
if ok15:
    e15 = max(pose_error(r[0]['result'], r[1])[0] for r in res15.values())
    check(e15 < 0.3, 'the planted poses come back to %.2f mm' % e15)
    d_true = res15[105][1][1, 3] - res15[104][1][1, 3]
    d_meas = res15[105][0]['result']['pose']['y_mm'] - res15[104][0]['result']['pose']['y_mm']
    check(abs(d_meas - d_true) < 0.5, 'the distance between the two stops is right to %.2f mm' % abs(d_meas - d_true))
    check(all(r[0]['result']['arm_model'] == m15.describe() for r in res15.values()), 'every result carries its arm model')
    o104, _, rig104, plan104 = res15[104]
    rows104 = st.TagStore(os.path.join(TMP, 'cfg_model'), 104).load_rows()
    land = [abs(r['raw']) for r in rows104 if r['phase'] == 'coarse' and r['side'] == 'ok' and abs(r['raw']) < 8.0]
    q_far = [r for r in rows104 if r['phase'] == 'coarse' and r['side'] == 'ok'][0]['joints']
    check(land and float(np.median(land)) < 3.0,
          'a crossing rides on the plate: land readings median %.2f mm although the two frames differ %.1f mm at the tip'
          % (float(np.median(land)), float(np.linalg.norm(m15.tip(q_far) - MODEL.tip(q_far)))))
    # the mistake this guards against: tip heights predicted in the RESULT's frame and sent in the controller's
    rig_w = sim.SimRig(res15[104][1], MODEL, chain_err=sim.pose_T(12.0, -9.0, 6.0, 0.4), noise_mm=0.01, dq_deg=dq_cfg, seed=104)
    run_w = pr.TagRun(rig_w, st.TagStore(os.path.join(TMP, 'cfg_model_wrong'), 104), plan104, m15)
    check(run_w.cmd_model.dq_deg is None, 'TagRun predicts tip heights with the command model')
    run_w.cmd_model = m15
    o_w = run_w.run()
    check(o_w['status'] == 'failed' and 'x_ns' in o_w['reason'],
          'with the result\'s model there instead, the first crossing loses the plate (%s)' % o_w.get('reason'))
    # before the plane is known a new point is approached from pre_plane_above over the last point's
    # height: with these planted tilts (roll 0.3, pitch -0.4, chain yaw 0.4 deg) on top of the offsets
    # the command frame sees ~1 deg of slope, and without the margin the case came to 5 mm at s03
    # (the 2026-12-11 runs on the robot, slope under 0.4 deg: 12.5 mm at the same step)
    check(rig104.min_case_clearance > 10.0, 'the case stays %.1f mm off the plate with ~1 deg of slope in the command frame'
          % rig104.min_case_clearance)
    rig_n = sim.SimRig(res15[104][1], MODEL, chain_err=sim.pose_T(12.0, -9.0, 6.0, 0.4), noise_mm=0.01, dq_deg=dq_cfg, seed=104)
    o_n = pr.run_tag(rig_n, os.path.join(TMP, 'cfg_model_nomargin'), plan104, m15, pr.Config(pre_plane_above=0.0))
    check(o_n['status'] == 'done' and rig_n.min_case_clearance < rig104.min_case_clearance - 4.0,
          '  without that margin: %.1f mm' % rig_n.min_case_clearance)
    # the same raw file solved with the URDF alone, then again with the offsets: both kept apart
    sdir15 = os.path.join(TMP, 'cfg_model')
    r_u = pr.resolve_tag(sdir15, plan104, MODEL)
    check(r_u['result']['arm_model']['name'] == 'urdf' and len(r_u['superseded_results']) == 1
          and r_u['superseded_results'][0]['arm_model'] == m15.describe()
          and r_u['superseded_results'][0]['pose'] == o104['result']['pose'],
          're-solved with the URDF alone: the result says so and the replaced pose is kept with ITS model')
    r_b = pr.resolve_tag(sdir15, plan104, m15)
    check(r_b['result']['pose'] == o104['result']['pose'] and len(r_b['superseded_results']) == 2,
          're-solved with the offsets: the first pose again, both earlier ones on record')
    r_c = pr.resolve_tag(sdir15, plan104, m15)
    check(len(r_c['superseded_results']) == 2, 'a re-solve that changes nothing adds no record')
    # applied file + planner table
    ap15 = os.path.join(TMP, 'plate_calib_plate1_model.yaml')
    st.apply_result(1, res15[104][0]['result'], 'cfg_model', ap15)
    try:
        st.apply_result(1, pr.resolve_tag(sdir15, res15[105][3], MODEL)['result'], 'cfg_model', ap15)
        mixed_ok = False
    except ValueError as e:
        mixed_ok = 'another arm model' in str(e)
    check(mixed_ok and sorted(st.load_applied(1, ap15)['tags']) == [104],
          'a tag solved with another arm model is NOT applied next to it (one applied file = one model)')
    st.apply_result(1, res15[105][0]['result'], 'cfg_model', ap15)
    csv15, n15 = st.export_planner_csv(1, ap15, os.path.join(TMP, 'planner_model.csv'))
    with open(csv15) as f:
        rows_csv = list(csv.DictReader(f))
    check(n15 == 2 and all(r['arm_model'] == 'urdf+joint_offsets' for r in rows_csv)
          and all(abs(float(r['dq_j%d_deg' % (k + 1)]) - dq_cfg[k]) < 1e-5 for r in rows_csv for k in range(6)),
          'the planner table names the arm model and the six offsets on every row')
    check(st.same_arm_model(None, sensor.SensorModel().describe()) and not st.same_arm_model(None, m15.describe()),
          'a result from before results carried a model counts as the URDF')

# =====================================================================
section('16. the NEW tag layout (config/map_new_layout.yaml, stops on +-250 ... +-2250; tag layout plan A2)')
sys.path.insert(0, HERE)
import copy                                                      # noqa: E402
import make_new_layout_map as NL                                 # noqa: E402
with open(os.path.join(HERE, '..', 'config', 'map_new_layout.yaml')) as f:
    NEW_TAGS = yaml.safe_load(f)['tags']
with open(os.path.join(HERE, '..', 'config', 'robot.yaml')) as f:
    NEW_ROBOT = yaml.safe_load(f)
NEW_ROBOT = copy.deepcopy(NEW_ROBOT)
NEW_ROBOT['robot']['stop_offset_by_tag'] = dict(NL.build()[2])          # the re-lay day's config
NEW_ROBOT['robot_camera']['ground_plane']['front_cam']['height_m'] = NL.LENS_HEIGHT_M
NEW_TABLE = {  # |stop y|: (lane features with their |x|, surface points)
    250: ([('ew', 450)], 16), 750: ([('ew', 450)], 16), 1250: ([('ew', 450)], 16),
    1750: ([('ew', 450), ('edge', 860)], 16), 2250: ([('edge', 450)], 11)}
new_work = sorted(t for t, i in NEW_TAGS.items() if i.get('type') == 'WORK')
bad, reach_hi, reach_lo, stops = [], 0.0, 1e9, set()
for tag in new_work:
    p = pl.plan_for_tag(tag, NEW_TAGS, NEW_ROBOT)
    s = p.stop
    stops.add((s.zone, int(s.stop_y)))
    feats = [(c.kind, int(abs(c.a[0]))) for c in p.crossings[2:]]
    if abs(s.stop_y) not in NEW_TABLE or (feats, len(p.surface)) != NEW_TABLE[int(abs(s.stop_y))] or s.arm_dist != 1610.0:
        bad.append((tag, s.stop_y, feats, len(p.surface), s.arm_dist))
    for c in p.crossings:
        for x, y in (c.a, c.b):
            rr = pl.flange_reach(s.side * (y - s.stop_y), s.arm_dist - s.side * x)
            reach_hi, reach_lo = max(reach_hi, rr), min(reach_lo, rr)
            if not g.on_land(x, y, 10.0) and c.kind != 'edge':
                bad.append((tag, 'crossing end off the land', c.step))
    for x, y in p.surface:
        if not g.on_land(x, y, pl.MARGIN):
            bad.append((tag, 'surface point off the land', (x, y)))
check(len(new_work) == 39 and not bad, 'all 39 work tags plan: lane features, point counts, arm base 1610 mm on both plates %s' % (bad[:3] or ''))
check(len(stops) == 39 and {abs(y) for _, y in stops} == set(NEW_TABLE), 'their stops are +-250, +-750, +-1250, +-1750, +-2250 (no D north end)')
check(pl.REACH_MIN <= reach_lo and reach_hi <= pl.REACH_MAX, 'every crossing end within the flange reach band: %.0f .. %.0f mm' % (reach_lo, reach_hi))
p109 = pl.plan_for_tag(109, NEW_TAGS, NEW_ROBOT)
check(p109.stop.stop_y == 2250.0 and pl.end_stop_neighbour(p109.stop) is not None
      and pl.end_stop_neighbour(pl.plan_for_tag(108, NEW_TAGS, NEW_ROBOT).stop) is None,
      'tag 109 (its own stop column) is the +2250 end stop; 108 (+1750) measures a groove itself')
check(pl.plan_for_tag(132, MAP_TAGS).stop.arm_dist == 1620.0 and pl.plan_for_tag(144, MAP_TAGS).stop.arm_dist == 1600.0,
      'the map on the floor: plate 2 arm base distances unchanged (1620 / 1600)')


def run_new(tag, session, e2g=None):
    plan = pl.plan_for_tag(tag, NEW_TAGS, NEW_ROBOT)
    T = true_pose(plan.stop)
    rig = sim.SimRig(T, MODEL, chain_err=sim.pose_T(12.0, -9.0, 6.0, 0.4), noise_mm=0.01)
    out = pr.run_tag(rig, os.path.join(TMP, session), plan, MODEL, edge_to_groove_mm=e2g)
    return out, plan, T


for tag in (103, 106, 114, 125, 133):          # 450 / 550 mm from their groove, both plates, all four zones
    out, plan, T = run_new(tag, 'new_mid')
    dp, dyaw, _ = pose_error(out['result'], T) if out['status'] == 'done' else (9, 9, 9)
    check(out['status'] == 'done' and dp < 0.15 and dyaw < 0.01 and out['result']['y_source'] == 'groove',
          'tag %d (zone %s, stop %+.0f): %.3f mm, %.4f deg %s' % (tag, plan.stop.zone, plan.stop.stop_y, dp, dyaw, out.get('reason', '')))
y_edge = g.Y_EDGE
g.Y_EDGE = y_edge + 0.8                         # a plate 0.8 mm longer than the CAD
try:
    o108, plan108, T108 = run_new(108, 'new_ends')
    dp, dyaw, _ = pose_error(o108['result'], T108) if o108['status'] == 'done' else (9, 9, 9)
    e2g = (o108.get('result') or {}).get('edge_to_groove_measured_mm')
    check(o108['status'] == 'done' and dp < 0.15 and e2g is not None and abs(e2g - 1290.8) < 0.25,
          'tag 108 (+1750) measures the groove AND the edge 740 mm away (pass at |x| = 860): %.3f mm, edge-to-groove %s'
          % (dp, e2g))
    o109, plan109, T109 = run_new(109, 'new_ends')
    err_cad = abs(np.array(o109['result']['T_plate_arm'])[1, 3] - T109[1, 3]) if o109['status'] == 'done' else 9
    d, src = pr.neighbour_edge_distance(os.path.join(TMP, 'new_ends'), plan109, NEW_TAGS)
    o109b = pr.resolve_tag(os.path.join(TMP, 'new_ends'), plan109, MODEL, edge_to_groove_mm=d)
    err_meas = abs(np.array(o109b['result']['T_plate_arm'])[1, 3] - T109[1, 3])
    dp, dyaw, _ = pose_error(o109b['result'], T109)
    check(o109['status'] == 'done' and src == 108 and err_cad > 0.6 and err_meas < 0.3 and dp < 0.3 and dyaw < 0.02,
          'tag 109 (+2250, end stop): y error %.2f mm with the CAD distance, %.2f mm with tag 108\'s measured one; '
          'pose %.3f mm, %.4f deg' % (err_cad, err_meas, dp, dyaw))
    check(o109b['result']['plane']['n_points'] == 11, 'end stop: 11 surface points')
finally:
    g.Y_EDGE = y_edge
o119, plan119n, T119 = run_new(119, 'new_ends_c')
dp, dyaw, _ = pose_error(o119['result'], T119) if o119['status'] == 'done' else (9, 9, 9)
check(o119['status'] == 'done' and dp < 0.25 and dyaw < 0.02, 'tag 119 (zone C, -2250) from the short edge: %.3f mm, %.4f deg' % (dp, dyaw))
check(pr.neighbour_edge_distance(os.path.join(TMP, 'new_ends_c'), plan119n, NEW_TAGS) == (None, None),
      'no neighbour measured in the session: none borrowed')

shutil.rmtree(TMP, ignore_errors=True)
print('\n%d ok, %d failed' % (OK[0], FAILED[0]))
sys.exit(1 if FAILED[0] else 0)

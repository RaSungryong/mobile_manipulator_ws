#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""KTL TCP repeatability record (2026-12-14) as a test of arm-model candidates.

Run from the workspace root with the workspace sourced - it needs ROS (arm_transform
imports rospy), so the robot PC, not the lab PC (reads tf_chain.yaml, the planner
URDF and the KTL runs.csv; moves nothing, writes nothing):

    source devel/setup.bash
    python3 docs/discussions/plate_manual_calibration/arm_model_vs_ktl_record.py

Result of 2026-12-15: 06_measurement_plan_kr.md "KTL 기록으로 팔 모델 후보 시험".

For every landing: world position of the fixed tag = base(robot_pose) * FK(q + dq) * cam * tag_in_cam.
The right model puts the tag at the SAME world point from stop 105 and stop 106."""
import csv, sys, collections, numpy as np
from apriltag_nav.arm_fk import ArmChain
from apriltag_nav.arm_transform import transform_world_to_arm
from apriltag_nav import tf_chain

D = 'log/apriltag_nav/ktl_test/20261214_163058_tcp_repeatability/runs.csv'
rows = [r for r in csv.DictReader(open(D)) if r['valid'] == '1']
chain = ArmChain()
T_hc2ee = tf_chain.load_transform('T_hc2ee')
T_ee_cam = np.linalg.inv(T_hc2ee)          # camera pose in the flange frame
class P: pass
def arm_to_world(rx, ry, th):
    p = P(); p.x, p.y, p.theta = rx, ry, th
    f = lambda x, y, z: np.asarray(transform_world_to_arm(dict(x=x, y=y, z=z, rx=0., ry=0., rz=0.), p, 0.0)[0], float)
    b = f(0, 0, 0); A = np.column_stack([f(1, 0, 0) - b, f(0, 1, 0) - b, f(0, 0, 1) - b]) / 1000.0   # arm mm per world mm
    Ai = np.linalg.inv(A)
    return lambda q: Ai @ (np.asarray(q) - b)      # arm mm -> world mm
CAND = collections.OrderedDict([
    ('URDF (no offsets)', [0, 0, 0, 0, 0, 0]),
    ('September offsets', [0, -0.341, -0.529, -0.051, -0.134, -0.496]),
    ('J2 +3.5 / J3 -4.1', [0, 3.45, -4.14, 0, 0, 0]),
    ('Sept prior + plate', [0, 0.26, -0.90, -0.23, -0.13, -0.496]),
    ('plane-only (J2 -0.66, J3 +0.10)', [0, -0.656, 0.102, 0, 0, 0]),
])
def tag_world(r, dq, which='cam'):
    q = [float(r['j%d' % i]) for i in range(1, 7)]
    T = chain.fk_flange(q, dq_deg=np.asarray(dq, float))
    cam = np.array([float(r['x_mm']), float(r['y_mm']), float(r['range_mm']), 1000.0]) / 1000.0
    p_arm = (T @ T_ee_cam @ cam)[:3] * 1000.0
    return arm_to_world(float(r['robot_x']), float(r['robot_y']), float(r['theta_deg']))(p_arm)
print('landings: %d' % len(rows))
for name, dq in CAND.items():
    out = []
    for pt in ('P1', 'P2'):
        m = {}
        for stop in ('105', '106'):
            W = np.array([tag_world(r, dq) for r in rows if r['point'] == pt and r['stop_tag'] == stop])
            m[stop] = (W.mean(axis=0), W.std(axis=0, ddof=1), len(W))
        d = m['106'][0] - m['105'][0]
        out.append('%s: 106-105 = (%+6.2f, %+6.2f, %+6.2f) mm |xy| %5.2f  sd105 (%.1f,%.1f) sd106 (%.1f,%.1f)' % (
            pt, d[0], d[1], d[2], np.hypot(d[0], d[1]), m['105'][1][0], m['105'][1][1], m['106'][1][0], m['106'][1][1]))
    print('%-32s %s\n%-32s %s' % (name, out[0], '', out[1]))

# ---- sensitivity of the along-lane (world y) mismatch to each joint zero, and a joint solution with the plate data
def mismatch(dq):
    v = []
    for pt in ('P1', 'P2'):
        m = {}
        for stop in ('105', '106'):
            m[stop] = np.mean([tag_world(r, dq) for r in rows if r['point'] == pt and r['stop_tag'] == stop], axis=0)
        v += list((m['106'] - m['105'])[:2])
    return np.array(v)          # P1 x, P1 y, P2 x, P2 y
m0 = mismatch([0] * 6)
print('\nURDF mismatch [P1x P1y P2x P2y] =', np.round(m0, 2))
G = []
for j in range(1, 6):
    dq = [0] * 6; dq[j] = 1.0
    g = mismatch(dq) - m0; G.append(g)
    print('  per +1 deg of J%d: %s mm' % (j + 1, np.round(g, 2)))
G = np.array(G).T                      # 4 x 5
# along-lane rows only (y): the x rows carry the base lateral report
gy = G[[1, 3], :2].mean(axis=0); cy = -m0[[1, 3]].mean()
print('\nKTL (mould height) wants  %.2f*J2 + %.2f*J3 = %.2f mm  ->  %.2f*J2 + J3 = %.2f deg  (J4..J6 = 0)'
      % (gy[0], gy[1], cy, gy[0] / gy[1], cy / gy[1]))
sept = np.array([-0.341, -0.529])
print('   September: %.2f*J2 + J3 = %.2f' % (gy[0] / gy[1], gy[0] / gy[1] * sept[0] + sept[1]))
# plate constraints (06, 2026-12-14): distance 0.87*J2 + J3 = -0.94 +- 0.27 ; plane J2 + J3 = -0.58 (suspect)
A = np.array([[gy[0], gy[1]], [9.9, 11.3], [-5.4, -6.2]]); b = np.array([cy, 399 - 410.1, 401 - 395.4])
w = np.array([1 / 2.0, 1 / 3.0, 1 / 3.0])      # mm uncertainties: KTL 2, drive record 3
sol, res, rk, sv_ = np.linalg.lstsq(A * w[:, None], b * w, rcond=None)
cov = np.linalg.inv((A * w[:, None]).T @ (A * w[:, None]))
print('KTL + the two plate distances (no plane, no prior): J2 %+.2f +- %.2f, J3 %+.2f +- %.2f deg ; residuals %s mm'
      % (sol[0], np.sqrt(cov[0, 0]), sol[1], np.sqrt(cov[1, 1]), np.round(A @ sol - b, 2)))
print('   singular values', np.round(sv_, 2), ' corr', round(cov[0, 1] / np.sqrt(cov[0, 0] * cov[1, 1]), 3))
print('   same three at September:', np.round(A @ sept - b, 2), 'mm')

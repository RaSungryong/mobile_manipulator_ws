#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Tag layout revision: seam positions, current conflicts, candidate layouts.

Run with a sourced workspace (uses apriltag_nav.plate_calib.plan for the
measurement quality of a stop).  Writes 06_candidates.csv and 06_layout.png
next to this file.  Nothing here is read by the robot.

World frame: origin = centre of plate 1, +x east, +y north, metres.
"""
import csv, math, os
import numpy as np, cv2, yaml
from apriltag_nav import paths
from apriltag_nav.plate_calib import plan as P

HERE = os.path.dirname(os.path.abspath(__file__))

# ---- floor (drawing THI-20251210-001, top plates of 8 mm steel) ---------------------------
MODULE_L = 1.4875                 # side strip plate length (drawing)
SEAM_TOP = 2.497                  # top strip / side strip boundary, MEASURED from front_cam photos
SEAMS_Y = [SEAM_TOP - MODULE_L * k for k in range(4)]          # 2.497, 1.0095, -0.478, -1.9655
STRIP_END_Y = SEAM_TOP - 4 * MODULE_L                           # -3.453
TOP_STRIP_Y = (SEAM_TOP, SEAM_TOP + 1.250)
# x: NOT measured.  Assumes the 2520 opening is centred on plate 1 (10 mm each side).
X_B = (-1.260 - 1.250, -1.260)
X_MID = (1.260, 1.260 + 1.370)
X_E = (X_MID[1] + 2.520, X_MID[1] + 2.520 + 1.250)
TOP_X0 = X_B[0] - 0.200
SEAMS_X_TOP = [TOP_X0 + 1.610 + 1.500 * k for k in range(5)]    # -1.10, 0.40, 1.90, 3.40, 4.90
FRAME_SEAMS_Y = [SEAMS_Y[0], SEAMS_Y[2]]                        # frame modules (sheet 002): 2975 long
TAG_PLATE_HALF = 0.0565           # physical tag plate ~113 mm square (measured in the photos)
CLEAR = 0.150                     # design rule: tag centre to seam

CAM = 0.55
HEAD = {'B': +1, 'D': +1, 'C': -1, 'E': -1}                     # +1: faces north (tag = stop + 0.55)


def seam_clear(tag_y):
    return min(abs(tag_y - s) for s in SEAMS_Y)


def quality(zone, stop_y):
    st = P.Stop(0, zone, round(stop_y * 1000.0))
    n = len(P._surface_points(st))
    ylo, yhi = P._yaw_crossing_ys(st)
    yg = min((-1.2, 0.0, 1.2), key=lambda v: abs(v - stop_y))
    d = yg - stop_y
    if abs(stop_y) > 2.0 - 1e-9:
        cls, brg = 'D', float('nan')
    else:
        xa = 450.0 if abs(d) <= 0.5 + 1e-9 else 860.0
        u = st.arm_dist - xa - P.TIP_AHEAD
        brg = math.degrees(math.atan2(abs(d) * 1000.0, u))
        cls = 'A' if abs(d) <= 0.2 + 1e-9 else 'B' if abs(d) <= 0.5 + 1e-9 else 'C'
        if n < 16 or (yhi - ylo) < 1300:
            cls = 'D' if abs(stop_y) >= 1.9 else 'C'
    return dict(n=n, base=yhi - ylo, d=d, brg=brg, cls=cls)


def rows_for(name, zone, stops, note=None):
    out = []
    for s in stops:
        t = s + HEAD[zone] * CAM
        q = quality(zone, s)
        out.append(dict(layout=name, zone=zone, stop_y=round(s, 3), tag_y=round(t, 3),
                        seam_clear_mm=round(seam_clear(t) * 1000), surf_pts=q['n'], yaw_base_mm=int(q['base']),
                        ew_groove_d_mm=round(q['d'] * 1000), ew_bearing_deg=None if math.isnan(q['brg']) else round(q['brg']),
                        calib_class=q['cls'], note=(note or {}).get(round(s, 3), '')))
    return out


def per_module(n, zone):
    """n tags per floor plate, seams midway between tags; stops inside the full-quality window."""
    p = MODULE_L / n
    tags = [SEAM_TOP - p / 2 - p * k for k in range(4 * n)]
    stops = [t - HEAD[zone] * CAM for t in tags]
    return [s for s in stops if -1.80 <= s <= 1.80]


TIP_REACH = 1.65                   # largest tip-to-arm-base horizontal distance in the planner's files so far
TIP_REACH_MIN = 0.70
TCP_Y = (-2.2, 2.3)                # user, 2026-12-15: y range the TCP must reach


def coverage(lay, step=0.01):
    """Cells of plate 1 (|x| <= 1.25, TCP_Y) no stop of zones B / C reaches."""
    xs = np.arange(-1.25, 1.2501, step); ys = np.arange(TCP_Y[0], TCP_Y[1] + 1e-9, step)
    X, Y = np.meshgrid(xs, ys)
    cov = np.zeros(X.shape, bool)
    for z, xa in (('B', -1.61), ('C', 1.61)):
        for s in lay[z]:
            d = np.hypot(X - xa, Y - s)
            cov |= (d <= TIP_REACH) & (d >= TIP_REACH_MIN)
    un = ~cov
    txt = 'unreached %.3f m2' % (un.sum() * step * step)
    for name, m in (('north', un & (Y > 0)), ('south', un & (Y < 0))):
        if m.any():
            txt += '; %s: y %.2f..%.2f, x %.2f..%.2f' % (name, Y[m].min(), Y[m].max(), X[m].min(), X[m].max())
    return un, txt


def main():
    tags = yaml.safe_load(open(paths.MAP_PATH))['tags']
    rows = []
    # current layout (design y: stops on the 0.4 grid)
    for zone in 'BCDE':
        cur = sorted(round((t['y'] - HEAD[zone] * CAM) / 0.1) * 0.1 for t in tags.values() if t.get('zone') == zone and t['type'] == 'WORK')
        ids = {round(round((t['y'] - HEAD[zone] * CAM) / 0.1) * 0.1, 3): i for i, t in tags.items() if t.get('zone') == zone and t['type'] == 'WORK'}
        rows += rows_for('current', zone, cur, {k: 'tag %d' % v for k, v in ids.items()})
    # A: groove-anchored 0.4 grid, ends removed, seam conflicts shifted
    A = {'B': [-1.6, -1.2, -0.8, -0.4, 0.0, 0.30, 0.8, 1.2, 1.6],
         'C': [-1.6, -1.2, -0.8, -0.4, -0.10, 0.4, 0.8, 1.2, 1.75]}
    A['D'], A['E'] = A['B'], A['C']
    noteA = {'B': {0.30: 'moved from 0.40'}, 'C': {-0.10: 'moved from 0.00', 1.75: 'moved from 1.60 (weaker: optional)'}}
    noteA['D'], noteA['E'] = noteA['B'], noteA['C']
    for z in 'BCDE':
        rows += rows_for('A', z, A[z], noteA[z])
    # A2 (2026-12-15, after the user's TCP range -2.2 .. +2.3 m): end stops at +-1.8 instead of +-1.6
    A2 = {'B': [-1.80, -1.2, -0.8, -0.4, 0.0, 0.30, 0.8, 1.2, 1.78],
          'C': [-1.80, -1.2, -0.8, -0.4, -0.10, 0.4, 0.8, 1.2, 1.80]}
    A2['D'], A2['E'] = A2['B'], A2['C']
    noteA2 = {'B': {-1.80: 'new (was -1.60)', 0.30: 'new (was 0.40)', 1.78: 'new (was 1.60)'},
              'C': {-1.80: 'new (was -1.60)', -0.10: 'new (was 0.00)', 1.80: 'new (was 1.60)'}}
    noteA2['D'], noteA2['E'] = noteA2['B'], noteA2['C']
    for z in 'BCDE':
        rows += rows_for('A2', z, A2[z], noteA2[z])
    # U500 (2026-12-15, user: one pitch for zones B, C, D, E; numbers restart at 100): 500 mm, the same stop y everywhere
    # 2026-12-15 (D-10): one more stop at each end (+-2.25), ten per zone, numbers 100 .. 139
    U = [-2.25, -1.75, -1.25, -0.75, -0.25, 0.25, 0.75, 1.25, 1.75, 2.25]
    U500 = {z: list(U) for z in 'BCDE'}
    first = {'B': 100, 'C': 110, 'D': 120, 'E': 130}
    noteU = {z: {s: 'tag %d' % (first[z] + (i if HEAD[z] > 0 else len(U) - 1 - i)) for i, s in enumerate(U)} for z in 'BCDE'}
    for z in 'BCDE':
        rows += rows_for('U500', z, U500[z], noteU[z])
    print('coverage %-18s %s' % ('U500', coverage(U500)[1]))
    cur = {z: sorted(round((t['y'] - HEAD[z] * CAM) / 0.1) * 0.1 for t in tags.values() if t.get('zone') == z and t['type'] == 'WORK') for z in 'BC'}
    for nm, lay in (('current', cur), ('A', A), ('A2', A2), ('A2 + C north 1.95', dict(A2, C=A2['C'][:-1] + [1.95])),
                    ('B3', {z: sorted(per_module(3, z)) for z in 'BC'})):
        print('coverage %-18s %s' % (nm, coverage(lay)[1]))
    for n, nm in ((3, 'B3'), (4, 'B4')):
        for z in 'BCDE':
            rows += rows_for(nm, z, sorted(per_module(n, z)))
    with open(os.path.join(HERE, '06_candidates.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(rows)
    for r in rows:
        if r['zone'] in 'BC':
            print('%-8s %s stop %+6.3f tag %+6.3f seam %4d mm  pts %2d base %4d  d %+5d brg %s  %s  %s' % (
                r['layout'], r['zone'], r['stop_y'], r['tag_y'], r['seam_clear_mm'], r['surf_pts'], r['yaw_base_mm'],
                r['ew_groove_d_mm'], r['ew_bearing_deg'], r['calib_class'], r['note']))
    print('seams y', [round(s, 4) for s in SEAMS_Y], 'strip end', round(STRIP_END_Y, 3))
    print('top strip seams x (predicted)', [round(s, 3) for s in SEAMS_X_TOP])
    for i, t in sorted(tags.items()):
        if t['type'] in ('MOVE', 'PIVOT', 'DOCK'):
            if t.get('zone') in ('A', 'DOCK'):
                c = min(abs(t['x'] - s) for s in SEAMS_X_TOP)
                print('  top strip tag %d x %+.3f: nearest x seam %3.0f mm%s' % (i, t['x'], c * 1000, '  <-- check' if c < CLEAR else ''))
            else:
                c = abs(t['y'] - SEAM_TOP)
                print('  exit tag %d y %+.3f: boundary seam %3.0f mm%s' % (i, t['y'], c * 1000, '  <-- check' if c < CLEAR else ''))
    draw(tags, U500, coverage(U500)[0])


def draw(tags, A, un=None):
    sc = 110.0; x0, x1, y0, y1 = -3.0, 6.8, -3.8, 4.8
    W, H = int((x1 - x0) * sc), int((y1 - y0) * sc)
    img = np.full((H, W, 3), 255, np.uint8)
    P2 = lambda x, y: (int((x - x0) * sc), int((y1 - y) * sc))
    grey, seamc = (225, 225, 225), (0, 0, 230)
    for xa, xb in (X_B, X_MID, X_E):
        cv2.rectangle(img, P2(xa, SEAM_TOP), P2(xb, STRIP_END_Y), grey, -1)
        for s in SEAMS_Y:
            cv2.line(img, P2(xa, s), P2(xb, s), seamc, 3 if s in FRAME_SEAMS_Y else 1)
    cv2.rectangle(img, P2(TOP_X0, TOP_STRIP_Y[1]), P2(X_E[1], TOP_STRIP_Y[0]), grey, -1)
    for s in SEAMS_X_TOP:
        cv2.line(img, P2(s, TOP_STRIP_Y[0]), P2(s, TOP_STRIP_Y[1]), seamc, 1)
    for cx in (0.0, 3.90):
        cv2.rectangle(img, P2(cx - 1.25, 2.5), P2(cx + 1.25, -2.5), (150, 150, 150), 2)
        for gx in (-0.6, -0.3, 0, 0.3, 0.6):
            cv2.line(img, P2(cx + gx, 2.5), P2(cx + gx, -2.5), (200, 200, 160), 1)
        for gy in (-1.2, 0, 1.2):
            cv2.line(img, P2(cx - 1.25, gy), P2(cx + 1.25, gy), (200, 200, 160), 1)
    if un is not None:                               # cells of plate 1 the plan cannot reach
        ys = np.arange(TCP_Y[0], TCP_Y[1] + 1e-9, 0.01); xs = np.arange(-1.25, 1.2501, 0.01)
        for iy, ix in zip(*np.nonzero(un)):
            cv2.circle(img, P2(xs[ix], ys[iy]), 1, (0, 140, 255), -1)
        for yy in TCP_Y:
            cv2.line(img, P2(-1.25, yy), P2(1.25, yy), (0, 140, 255), 1)
    lane = {'B': -1.71, 'C': 1.71, 'D': 2.18, 'E': 5.60}
    for i, t in tags.items():
        z = t.get('zone')
        if t['type'] == 'WORK':
            x = lane[z] + (-0.13 if z in 'BD' else 0.13)
            bad = seam_clear(t['y']) < 0.100
            p = P2(x, t['y'])
            cv2.rectangle(img, (p[0] - 5, p[1] - 5), (p[0] + 5, p[1] + 5), (0, 0, 255) if bad else (130, 130, 130), -1 if bad else 1)
            cv2.putText(img, str(i), (p[0] - (38 if z in 'BD' else -9), p[1] + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.33, (110, 110, 110), 1)
        else:
            p = P2(t['x'], t['y']); cv2.rectangle(img, (p[0] - 4, p[1] - 4), (p[0] + 4, p[1] + 4), (130, 130, 130), 1)
    for z, stops in A.items():
        for s in stops:
            ty = s + HEAD[z] * CAM
            x = lane[z] + (0.13 if z in 'BD' else -0.13)
            p = P2(x, ty); cv2.rectangle(img, (p[0] - 6, p[1] - 6), (p[0] + 6, p[1] + 6), (0, 150, 0), -1)
            q = P2(lane[z] + (0.33 if z in 'BD' else -0.33), s); cv2.circle(img, q, 4, (200, 100, 0), -1)
    for k, (txt, c) in enumerate((('grey square: current tag (red = within 100 mm of a seam)', (0, 0, 255)),
                                  ('green square: plan U500 tag   blue dot: plan U500 base stop (arm base y)', (0, 150, 0)),
                                  ('red line: floor seam (thick = frame module joint; top strip x seams are PREDICTED)', seamc),
                                  ('orange: TCP range y -2.2 .. +2.3 (user) and the cells of plate 1 that plan U500 cannot reach (tip reach 1.65 m)', (0, 140, 255)))):
        cv2.putText(img, txt, (20, 22 + 20 * k), cv2.FONT_HERSHEY_SIMPLEX, 0.5, c, 1)
    cv2.imwrite(os.path.join(HERE, '06_layout.png'), img)


if __name__ == '__main__':
    main()

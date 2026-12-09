#!/usr/bin/env python3
"""Nominal per-tag measurement plan for the plate manual calibration (plate 1).

Planning aid only: it prints / writes NOMINAL world coordinates (mm, plate-1 centre origin)
of the points to touch and the grooves to cross at every stop.  Nothing here talks to the
robot.  Geometry: docs/plate_cad/README.md.  Rules: 06_measurement_plan_kr.md.

    python3 make_measurement_plan.py            # writes 06_plan_summary.csv, 06_plan_surface_points.csv
"""
import csv
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))

# ---- plate (world mm) -------------------------------------------------------
X_EDGE, Y_EDGE, CHAMFER = 1250.0, 2500.0, 10.0
NS_GROOVES = (-600.0, -300.0, 0.0, 300.0, 600.0)      # x of grooves running along y
EW_GROOVES = (-1200.0, 0.0, 1200.0)                   # y of grooves running along x
HALF_W = 15.0
RECESS = [(sx * 420.0, sy * 820.0) for sx in (-1, 1) for sy in (-1, 1)]   # dia 140
RECESS_R = 70.0
NOTCH_X, NOTCH_Y = 185.0, 235.0                       # corner notches
CROSS_TAG_SURFACE_KEEPOUT = 0.0                       # cross tags are REMOVED for the calibration (D-25)
CROSS_TAG_KEEPOUT = 60.0                              # a groove crossing stays this far from an intersection (no walls there)

# ---- robot (design values) ---------------------------------------------------
ARM_FROM_PLATE_CENTRE = 1610.0     # |x| of the arm base: lane 1710 - 100 mm mount offset
TIP_AHEAD = 252.0                  # tool straight down, arm-frame rz 0: tip is 252 mm
                                   # further INTO the plate than the flange axis
REACH_MIN, REACH_MAX = 650.0, 1150.0   # flange horizontal reach used by the plan
STOPS = [-2400.0 + 400.0 * i for i in range(13)]
TAGS_B = list(range(100, 113))            # stop y ascending
TAGS_C = list(range(125, 112, -1))        # stop y ascending

MARGIN = 25.0                      # keep-out from groove walls / edges for surface points
REACHES = (700.0, 850.0, 1000.0, 1150.0)
AZIMUTHS = (-45.0, -22.5, 0.0, 22.5, 45.0)


def flange_reach(s, u):
    """Horizontal flange reach for a tip at (s along lane, u into the plate) from the arm base."""
    return math.hypot(s, u - TIP_AHEAD)


def on_land(xa, y, margin=MARGIN):
    """xa = |x| measured on the robot's side: xa = ARM_FROM_PLATE_CENTRE - u."""
    x = -xa                                           # evaluate on the zone-B side; plate is symmetric
    if abs(x) > X_EDGE - CHAMFER - margin or abs(y) > Y_EDGE - CHAMFER - margin:
        return False
    if abs(x) > X_EDGE - NOTCH_X - margin and abs(y) > Y_EDGE - NOTCH_Y - margin:
        return False
    if any(abs(x - g) < HALF_W + margin for g in NS_GROOVES):
        return False
    if any(abs(y - g) < HALF_W + margin for g in EW_GROOVES):
        return False
    if any(math.hypot(x - cx, y - cy) < RECESS_R + margin for cx, cy in RECESS):
        return False
    # cross tags sit on the |x| = 600 intersections (1 mm thick; size unverified, V-06)
    if abs(abs(x) - 600.0) < CROSS_TAG_SURFACE_KEEPOUT and any(abs(y - g) < CROSS_TAG_SURFACE_KEEPOUT for g in EW_GROOVES):
        return False
    return True


def surface_points(stop_y):
    pts = []
    for r in REACHES:
        for az in AZIMUTHS:
            a = math.radians(az)
            s, uf = r * math.sin(a), r * math.cos(a)
            u = uf + TIP_AHEAD
            # nudge along the lane (reach changes little) until the point is on a land
            for ds in (0, 40, -40, 80, -80, 120, -120):
                y = stop_y + s + ds
                xa = ARM_FROM_PLATE_CENTRE - u
                rr = flange_reach(s + ds, u)
                if on_land(xa, y) and REACH_MIN <= rr <= REACH_MAX + 50.0:   # a nudged point may sit up to 50 mm further out
                    pts.append(dict(reach_nom=r, az_deg=az, s=s + ds, u=u, y=y, xa=xa, reach=rr))
                    break
    return pts


def clear_of_intersections(y):
    return all(abs(y - g) >= CROSS_TAG_KEEPOUT for g in EW_GROOVES)


def yaw_crossings(stop_y):
    """Two crossings of the nearest N-S groove (|x| = 600, u = 1010), as far apart as reach allows."""
    lo_lim, hi_lim = -Y_EDGE + 100.0, Y_EDGE - 100.0
    best = None
    for s1 in range(-850, 1, 50):
        for s2 in range(0, 851, 50):
            y1, y2 = stop_y + s1, stop_y + s2
            if not (lo_lim <= y1 and y2 <= hi_lim):
                continue
            if not (clear_of_intersections(y1) and clear_of_intersections(y2)):
                continue
            if max(flange_reach(s1, 1010.0), flange_reach(s2, 1010.0)) > 1100.0:
                continue
            key = (s2 - s1, -abs(s1 + s2))            # longest baseline, then most symmetric
            if best is None or key > best[0]:
                best = (key, y1, y2)
    _, y1, y2 = best
    return y1, y2


def y_feature(stop_y):
    """What fixes the along-lane position: an E-W groove, or the plate's short edge at the lane ends."""
    g = min(EW_GROOVES, key=lambda v: abs(v - stop_y))
    d = abs(g - stop_y)
    out = []
    if d <= 400.0 + 1e-6:
        out.append(('groove', g, 1160.0))              # cross at |x| = 450
    elif d <= 800.0 + 1e-6:
        out.append(('groove', g, 750.0))               # cross at |x| = 860
    if abs(stop_y) >= 2000.0 - 1e-6:
        e = math.copysign(Y_EDGE - CHAMFER, stop_y)    # start of the chamfer
        out.append(('edge', e, 1160.0))
    return out


def main():
    rows, prow = [], []
    for i, sy in enumerate(STOPS):
        y1, y2 = yaw_crossings(sy)
        feats = y_feature(sy)
        pts = surface_points(sy)
        ftxt = []
        fmax = 0.0
        for kind, yv, u in feats:
            r = flange_reach(yv - sy, u)
            fmax = max(fmax, r)
            ftxt.append('%s y=%+.0f at |x|=%.0f (reach %.0f)' % (kind, yv, ARM_FROM_PLATE_CENTRE - u, r))
        rmax = max([p['reach'] for p in pts] + [fmax, flange_reach(y1 - sy, 1010.0), flange_reach(y2 - sy, 1010.0)])
        rows.append(dict(stop_y=sy, tag_B=TAGS_B[i], tag_C=TAGS_C[i], yaw_y1=y1, yaw_y2=y2,
                         yaw_baseline=y2 - y1, y_features=' ; '.join(ftxt),
                         n_surface=len(pts), max_reach=round(rmax)))
        for k, p in enumerate(pts, 1):
            prow.append(dict(stop_y=sy, tag_B=TAGS_B[i], tag_C=TAGS_C[i], n=k,
                             reach_nom=p['reach_nom'], az_deg=p['az_deg'],
                             x_B=round(-p['xa']), x_C=round(p['xa']), y=round(p['y']),
                             s=round(p['s']), u=round(p['u']), flange_reach=round(p['reach'])))
    for name, data in (('06_plan_summary.csv', rows), ('06_plan_surface_points.csv', prow)):
        with open(os.path.join(HERE, name), 'w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=list(data[0].keys()))
            w.writeheader()
            w.writerows(data)
    for r in rows:
        print('| %+.1f | %d | %d | %+.0f, %+.0f | %.0f | %s | %d | %d |' % (
            r['stop_y'] / 1000, r['tag_B'], r['tag_C'], r['yaw_y1'], r['yaw_y2'], r['yaw_baseline'],
            r['y_features'], r['n_surface'], r['max_reach']))


if __name__ == '__main__':
    main()

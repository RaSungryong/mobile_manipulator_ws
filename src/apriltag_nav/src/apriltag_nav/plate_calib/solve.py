# -*- coding: utf-8 -*-
"""From the recorded rows of one tag to the arm base pose in the plate frame.

    surface rows  -> plane (z, roll, pitch) and the height map
    N-S crossings -> two points on one groove centre line  -> yaw, x
    E-W crossing or the short edge                         -> y

Edges (D-19, D-24, D-28).  Every reading of a crossing is placed at the point
where its beam crosses the fitted plate plane (`t` along the pass), whether or
not the sensor returned a value.  A reading is "land" when it is in range and
within `land_tol` of a straight line fitted to the land readings of that same
pass (not an absolute level - the base may be tilted).  Where land ends:

  * an abrupt end (the beam drops into the groove)  -> the middle of the last
    land sample and the first non-land sample;
  * a ramp (the beam climbs the far wall of a N-S groove, or runs down the
    chamfer)  -> a straight line fitted to the ramp, intersected with the land
    line.  A threshold alone would put this edge ~0.4 mm inside the groove.
"""
import math

import numpy as np

from . import geometry as g
from .sensor import SIDE_OK

LAND_TOL = 0.5            # mm, land / not-land (D-23, D-28)
MIN_GROOVE_GAP = 10.0     # mm, a narrower non-land run is not the groove
RAMP_MIN_POINTS = 3
RAMP_MIN_SPAN = 0.4       # mm of t
RAMP_MAX_RMS = 0.3        # mm of reading
RAMP_MAX_SHIFT = 1.5      # mm the fitted edge may sit from the land / non-land boundary
MIN_SURFACE_POINTS = 4
QUADRIC_MIN_POINTS = 8


class SolveError(Exception):
    pass


# --------------------------------------------------------------------- plane
def fit_plane(P):
    """Least-squares plane through the points (N x 3).  Returns (n, c, res):
    unit normal with n_z > 0, n . p = c, signed residual of every point."""
    P = np.asarray(P, dtype=float)
    if len(P) < 3:
        raise SolveError('a plane needs 3 points, got %d' % len(P))
    c0 = P.mean(axis=0)
    _, sv, vt = np.linalg.svd(P - c0)
    if sv[1] < 1e-6 * max(sv[0], 1e-9):
        raise SolveError('the surface points are collinear')
    n = vt[2]
    if n[2] < 0:
        n = -n
    c = float(n @ c0)
    return n, c, P @ n - c


def level_axes(n):
    """In-plane axes e1, e2 of the plate plane seen from the arm: e1 is the
    arm x axis projected onto the plane, e2 = n x e1."""
    x = np.array([1.0, 0.0, 0.0])
    e1 = x - (x @ n) * n
    e1 /= np.linalg.norm(e1)
    return e1, np.cross(n, e1)


def plane_z(n, c, x, y):
    """Arm z of the plane at arm (x, y)."""
    return (c - n[0] * x - n[1] * y) / n[2]


def _quadric_design(l):
    x, y = l[:, 0] / 1000.0, l[:, 1] / 1000.0        # metres, for conditioning
    return np.column_stack([np.ones(len(l)), x, y, x * x, x * y, y * y])


# --------------------------------------------------------------------- edges
class Edge(object):
    def __init__(self, t, method, unc, bracket, n_ramp=0):
        self.t, self.method, self.unc, self.bracket, self.n_ramp = float(t), method, float(unc), bracket, n_ramp

    def as_dict(self):
        return dict(t_mm=round(self.t, 4), method=self.method, unc_mm=round(self.unc, 4), n_ramp=self.n_ramp)


def _land_line(t, raw, ok, land_tol):
    """Robust straight line through the land readings: (k, b, land mask)."""
    if ok.sum() < 5:
        raise SolveError('only %d in-range readings in the pass' % int(ok.sum()))
    k, b = 0.0, float(np.median(raw[ok]))
    sel = ok & (np.abs(raw - b) <= 2.0 * land_tol)
    for _ in range(8):
        if sel.sum() < 3:
            raise SolveError('no land found in the pass')
        if np.ptp(t[sel]) > 1e-6:
            k, b = np.polyfit(t[sel], raw[sel], 1)
        else:
            k, b = 0.0, float(raw[sel].mean())
        new = ok & (np.abs(raw - (k * t + b)) <= land_tol)
        if (new == sel).all():
            break
        sel = new
    return float(k), float(b), sel


def _refine(t, dev, ok, land, i_land, i_out, step):
    """The edge between land sample i_land and non-land sample i_out
    (`step` = +1 / -1 = the direction away from the land)."""
    mid = 0.5 * (t[i_land] + t[i_out])
    gap = abs(t[i_out] - t[i_land])
    bracket = (float(min(t[i_land], t[i_out])), float(max(t[i_land], t[i_out])))
    ramp, j = [], i_out
    while 0 <= j < len(t) and ok[j] and not land[j]:
        ramp.append(j)
        j += step
    if len(ramp) >= RAMP_MIN_POINTS and np.ptp(t[ramp]) >= RAMP_MIN_SPAN:
        k, b = np.polyfit(t[ramp], dev[ramp], 1)
        rms = float(np.sqrt(np.mean((dev[ramp] - (k * t[ramp] + b)) ** 2)))
        if abs(k) > 1e-6 and rms <= RAMP_MAX_RMS:
            t0 = -b / k
            if abs(t0 - mid) <= max(RAMP_MAX_SHIFT, 2.0 * gap):
                return Edge(t0, 'ramp_fit', rms / abs(k) / math.sqrt(len(ramp)), bracket, len(ramp))
    return Edge(mid, 'step', 0.5 * gap, bracket)


def find_edges(t, raw, ok, n_edges, land_tol=LAND_TOL):
    """Edges of one pass.  t: position along the pass (mm, increasing in the
    direction of travel), raw: readings (anything where not ok), ok: in range.
    n_edges 2 = a groove (land, gap, land), 1 = an edge (land, then nothing
    to the end).  Returns (edges sorted by t, info)."""
    t = np.asarray(t, dtype=float)
    ok = np.asarray(ok, dtype=bool)
    raw = np.where(ok, np.asarray([0.0 if v is None else v for v in raw], dtype=float), 0.0)
    order = np.argsort(t, kind='mergesort')
    t, raw, ok = t[order], raw[order], ok[order]
    k, b, land = _land_line(t, raw, ok, land_tol)
    dev = raw - (k * t + b)
    # maximal runs of non-land samples
    runs, i, n = [], 0, len(t)
    while i < n:
        if not land[i]:
            j = i
            while j + 1 < n and not land[j + 1]:
                j += 1
            runs.append((i, j))
            i = j + 1
        else:
            i += 1
    info = dict(land_slope=k, land_offset=b, n=int(n), n_land=int(land.sum()),
                land_rms=float(np.sqrt(np.mean(dev[land] ** 2))))
    if n_edges == 2:
        inner = [(i, j) for i, j in runs if i > 0 and j < n - 1]
        if not inner:
            raise SolveError('no groove in the pass (land on both sides of a gap not found)')
        i, j = max(inner, key=lambda r: t[r[1] + 1] - t[r[0] - 1])
        if t[j + 1] - t[i - 1] < MIN_GROOVE_GAP:
            raise SolveError('widest gap in the pass is %.1f mm, not a groove' % (t[j + 1] - t[i - 1]))
        return [_refine(t, dev, ok, land, i - 1, i, +1), _refine(t, dev, ok, land, j + 1, j, -1)], info
    tail = [(i, j) for i, j in runs if j == n - 1 and i > 0]
    if not tail:
        raise SolveError('the pass does not end off the plate (no edge found)')
    i, _ = tail[0]
    return [_refine(t, dev, ok, land, i - 1, i, +1)], info


def analyse_crossing(rows, model, n, c, n_edges, land_tol=LAND_TOL):
    """Edges of a crossing in 3-D.  rows: dicts with joints / raw / side / tau.
    Returns a dict: edges (Edge), points (arm xyz of every edge), centre (arm
    xyz of the groove centre, or the edge itself), width, land_rms."""
    if len(rows) < 6:
        raise SolveError('crossing has only %d readings' % len(rows))
    Q = np.array([model.plane_hit(r['joints'], n, c) for r in rows])
    tau = np.array([float(r['tau']) for r in rows])
    # the pass's axis: principal direction of the plane hits, pointing the way tau grows
    q0 = Q.mean(axis=0)
    _, _, vt = np.linalg.svd(Q - q0)
    u = vt[0]
    if np.dot(Q[np.argmax(tau)] - Q[np.argmin(tau)], u) < 0:
        u = -u
    t = (Q - q0) @ u
    ok = np.array([r['side'] == SIDE_OK and r['raw'] is not None for r in rows])
    edges, info = find_edges(t, [r['raw'] for r in rows], ok, n_edges, land_tol)
    pts = [q0 + e.t * u for e in edges]
    out = dict(edges=edges, points=pts, axis=u, info=info)
    if n_edges == 2:
        out['centre'] = 0.5 * (pts[0] + pts[1])
        out['width'] = float(edges[1].t - edges[0].t)
    else:
        out['centre'] = pts[0]
        out['width'] = None
    return out


# ---------------------------------------------------------------------- pose
def _rpy_deg(R):
    """Fixed-axis x, y, z angles (deg) of R = Rz(yaw) Ry(pitch) Rx(roll)."""
    pitch = math.asin(max(-1.0, min(1.0, -R[2, 0])))
    roll = math.atan2(R[2, 1], R[2, 2])
    yaw = math.atan2(R[1, 0], R[0, 0])
    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)


def solve_tag(rows, plan, model, edge_to_groove_mm=None, land_tol=LAND_TOL):
    """The result of one tag from its recorded rows (see store.RAW_COLUMNS).

    edge_to_groove_mm: for an END stop (only the short edge is measured), the
    distance from the edge to the y = +-1200 groove as measured at the
    neighbouring stop; None = the CAD value (flagged in the result).
    """
    stop = plan.stop
    by_step = {}
    for r in rows:
        by_step.setdefault(r['step'], []).append(r)

    # ---- surface -> plane, height map
    surf = [r for r in rows if r['phase'] == 'surface' and r['side'] == SIDE_OK]
    if len(surf) < MIN_SURFACE_POINTS:
        raise SolveError('%d surface points, need %d' % (len(surf), MIN_SURFACE_POINTS))
    P = np.array([model.spot(r['joints'], r['raw']) for r in surf])
    n, c, res = fit_plane(P)
    e1, e2 = level_axes(n)
    L = np.column_stack([P @ e1, P @ e2])
    hm = dict(frame='arm base, levelled to the plate: lx along arm x, ly = n x lx; mm',
              points=[dict(step=r['step'], lx=round(float(l[0]), 2), ly=round(float(l[1]), 2),
                           reach=round(float(np.hypot(*l)), 1), res=round(float(v), 4))
                      for r, l, v in zip(surf, L, res)])
    if len(surf) >= QUADRIC_MIN_POINTS:
        A = _quadric_design(L)
        coef, _, rank, _ = np.linalg.lstsq(A, res, rcond=None)
        if rank == 6:
            after = res - A @ coef
            hm['quadric'] = dict(terms='1, x, y, x^2, x*y, y^2 with x = lx / 1000, y = ly / 1000 (m); value in mm',
                                 coef=[round(float(v), 5) for v in coef],
                                 rms_after_mm=round(float(np.sqrt(np.mean(after ** 2))), 4))

    def lvl(p):
        return np.array([p @ e1, p @ e2])

    # ---- crossings
    cross, problems = {}, []
    for cr in plan.crossings:
        cr_rows = [r for r in by_step.get(cr.step, []) if r['phase'] in ('coarse', 'fine') ]
        if not cr_rows:
            continue
        try:
            cross[cr.step] = analyse_crossing(cr_rows, model, n, c, cr.n_edges, land_tol)
        except SolveError as e:
            problems.append('%s: %s' % (cr.step, e))
    if 'x_ns_lo' not in cross or 'x_ns_hi' not in cross:
        raise SolveError('both N-S groove crossings are needed for yaw' + ('; ' + '; '.join(problems) if problems else ''))

    # ---- yaw and x: the groove centre line through the two N-S centres
    c_lo, c_hi = lvl(cross['x_ns_lo']['centre']), lvl(cross['x_ns_hi']['centre'])
    baseline = float(np.linalg.norm(c_hi - c_lo))
    if baseline < 100.0:
        raise SolveError('N-S crossings are only %.0f mm apart' % baseline)
    ey = (c_hi - c_lo) / baseline                    # plate +y in levelled arm coordinates
    ex = np.array([ey[1], -ey[0]])                   # plate +x
    xg = plan.crossing('x_ns_lo').feature
    x_o = xg - float(ex @ c_lo)

    # ---- y: an E-W groove centre, or the short edge
    y_o, y_source, e2g_meas, e2g_used = None, None, None, None
    if 'x_ew' in cross:
        yg = plan.crossing('x_ew').feature
        y_o, y_source = yg - float(ey @ lvl(cross['x_ew']['centre'])), 'groove'
    if 'x_edge' in cross:
        ye_nom = plan.crossing('x_edge').feature
        v = float(ey @ lvl(cross['x_edge']['centre']))
        if y_o is not None:
            e2g_meas = abs((y_o + v) - math.copysign(1200.0, ye_nom))
        else:
            e2g_used = float(edge_to_groove_mm) if edge_to_groove_mm is not None else g.EDGE_TO_GROOVE
            y_edge = math.copysign(1200.0 + e2g_used, ye_nom)
            y_o = y_edge - v
            y_source = 'edge (measured edge-to-groove distance)' if edge_to_groove_mm is not None \
                else 'edge (CAD edge-to-groove distance)'
    if y_o is None:
        raise SolveError('no lane-direction feature was measured' + ('; ' + '; '.join(problems) if problems else ''))

    # ---- the transform plate <- arm
    R_ap = np.column_stack([ex[0] * e1 + ex[1] * e2, ey[0] * e1 + ey[1] * e2, n])   # plate axes in arm coords
    T = np.eye(4)
    T[:3, :3] = R_ap.T
    T[:3, 3] = [x_o, y_o, -c]
    roll, pitch, yaw = _rpy_deg(T[:3, :3])

    # ---- quality
    widths = {k: v['width'] for k, v in cross.items() if v['width'] is not None}
    width_err = max([abs(w - 2.0 * g.GROOVE_HALF_W) for w in widths.values()]) if widths else None
    recheck = None
    rc = [r for r in rows if r['phase'] == 'recheck' and r['side'] == SIDE_OK]
    first = [r for r in surf if r['step'] == plan.surface_step(0)]
    if rc and first:
        p0 = model.spot(first[-1]['joints'], first[-1]['raw'])
        p1 = model.spot(rc[-1]['joints'], rc[-1]['raw'])
        recheck = float((p1 - p0) @ n)
    nom = stop.T_plate_arm()
    nroll, npitch, nyaw = _rpy_deg(nom[:3, :3])
    dyaw = (yaw - nyaw + 180.0) % 360.0 - 180.0

    def r4(v):
        return None if v is None else round(float(v), 4)

    return dict(
        tag=stop.tag, plate=stop.plate, zone=stop.zone,
        pose=dict(x_mm=r4(x_o), y_mm=r4(y_o), z_mm=r4(-c), yaw_deg=r4(yaw), roll_deg=r4(roll), pitch_deg=r4(pitch)),
        pose_convention='arm base in the plate frame; R = Rz(yaw) Ry(pitch) Rx(roll); plate origin = top centre',
        T_plate_arm=[[round(float(v), 6) for v in row] for row in T],
        vs_nominal=dict(dx_mm=r4(x_o - nom[0, 3]), dy_mm=r4(y_o - nom[1, 3]), dz_mm=r4(-c - nom[2, 3]), dyaw_deg=r4(dyaw)),
        plane=dict(normal=[round(float(v), 7) for v in n], c_mm=r4(c), n_points=len(surf),
                   rms_mm=r4(np.sqrt(np.mean(res ** 2))), max_mm=r4(np.abs(res).max())),
        height_map=hm,
        crossings={k: dict(kind=plan.crossing(k).kind, feature_mm=plan.crossing(k).feature,
                           width_mm=r4(v['width']), edges=[e.as_dict() for e in v['edges']],
                           centre_arm_mm=[round(float(x), 3) for x in v['centre']],
                           land_rms_mm=r4(v['info']['land_rms']), n_readings=v['info']['n'])
                   for k, v in cross.items()},
        y_source=y_source, edge_to_groove_measured_mm=r4(e2g_meas), edge_to_groove_used_mm=r4(e2g_used),
        quality=dict(plane_rms_mm=r4(np.sqrt(np.mean(res ** 2))), groove_width_err_mm=r4(width_err),
                     groove_widths_mm={k: r4(v) for k, v in widths.items()},
                     yaw_baseline_mm=r4(baseline), recheck_dz_mm=r4(recheck), problems=problems),
    )

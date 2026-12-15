# -*- coding: utf-8 -*-
"""From the recorded rows of one tag to the arm base pose in the plate frame.

    surface rows  -> plane (z, roll, pitch) and the height map
    N-S crossings -> two points on one groove centre line  -> yaw, x
    E-W crossing or the short edge                         -> y

Edges (D-19, D-24, D-28), as the 2026-12-10 groove probe showed them.  `t` is
the TIP's position along the pass.  A reading is "land" when it is in range
and within `land_tol` of a straight line fitted to the land readings of that
same pass (not an absolute level - the base may be tilted and the fitted
plane is 1-2 mm off locally).  Every groove edge has a ~1.4 mm 45 deg chamfer
(geometry.EDGE_CHAMFER), so the first not-land sample is not the edge:

  * a RAMP (the beam climbs the far wall of a N-S groove, or runs down the
    rim's chamfer): a straight line through the ramp samples DEEPER than
    RAMP_DEEP below the land, intersected with the land line.  That is the
    wall itself, whatever the edge break looks like (forward and backward
    passes agreed to 0.02 mm).
  * an ABRUPT end (the beam drops into the groove, D-19): the middle of the
    last in-range sample and the first out-of-range one.

An edge's 3-D point is where the beam meets the LOCAL land at that t
(tip - land_reading(t) * beam), so it does not depend on the fitted plane.

x comes from the far WALL of the N-S groove (x = groove -+ the half width,
geometry.GROOVE_HALF_W), not from the middle of its two edges: the near edge
is seen where the beam clears the chamfer, leg x tan(beam) ~0.8-1.1 mm before
the wall, which would pull the middle ~0.5 mm toward the robot.  When a crossing has no wall line the middle
is used and the result says so.
"""
import math

import numpy as np

from . import geometry as g
from .sensor import SIDE_OK

LAND_TOL = 0.5            # mm, land / not-land (D-23, D-28)
LAND_MAX_SLOPE = 0.06     # mm of reading per mm of pass a land may show (3.4 deg of leftover tilt)
MIN_GROOVE_GAP = 10.0     # mm, a narrower non-land run is not the groove
RAMP_DEEP = 3.0           # mm of reading below the land: only deeper ramp samples define a wall line.
                          # The grooves' chamfer is ~2 mm (user, measured 2026-12-11) = 2.3 mm of reading
                          # at a 30 deg beam; 2.5 (2026-12-10) sat right on it
RAMP_MIN_POINTS = 3
RAMP_MIN_SPAN = 0.4       # mm of t
RAMP_MAX_RMS = 0.3        # mm of reading
RAMP_MAX_SHIFT = 3.0      # mm the fitted edge may sit from the land / non-land boundary
BEAM_PAIR_MIN_DZ = 0.3    # mm of height change between two readings at one spot (beam angle check)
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
    """t: the edge (mm along the pass).  method: 'ramp_fit' (wall / chamfer
    line), 'step' (in range -> out of range), 'ramp_all' / 'step_land'
    (fallbacks: a line through a shallow ramp / the land boundary).
    bracket: the land sample and the first not-land sample.  extent: from the
    land sample to the end of the edge's readings (the first out-of-range
    sample) - what a finer pass has to cover."""

    def __init__(self, t, method, unc, bracket, n_ramp=0, extent=None, slope=None):
        self.t, self.method, self.unc, self.bracket, self.n_ramp = float(t), method, float(unc), bracket, n_ramp
        self.extent = bracket if extent is None else extent
        self.slope = slope                       # mm of reading per mm of t on the ramp (ramp_fit only)

    def as_dict(self):
        d = dict(t_mm=round(self.t, 4), method=self.method, unc_mm=round(self.unc, 4), n_ramp=self.n_ramp)
        if self.slope is not None:
            d['ramp_slope'] = round(self.slope, 4)
        return d


def _land_line(t, raw, ok, land_tol):
    """Robust straight line through the land readings: (k, b, land mask).
    Starts from the level most readings sit at (a long ramp - the rim's
    chamfer sampled finely - can outnumber the land, but its readings are
    spread out) and never follows a slope steeper than LAND_MAX_SLOPE."""
    if ok.sum() < 5:
        raise SolveError('only %d in-range readings in the pass' % int(ok.sum()))
    v = raw[ok]
    near = (np.abs(v[:, None] - v[None, :]) <= land_tol).sum(axis=1)
    k, b = 0.0, float(np.median(v[near == near.max()]))
    sel = ok & (np.abs(raw - b) <= 2.0 * land_tol)
    for _ in range(8):
        if sel.sum() < 3:
            raise SolveError('no land found in the pass')
        if np.ptp(t[sel]) > 1e-6:
            k, b = np.polyfit(t[sel], raw[sel], 1)
            if abs(k) > LAND_MAX_SLOPE:
                k = math.copysign(LAND_MAX_SLOPE, k)
                b = float(np.median(raw[sel] - k * t[sel]))
        else:
            k, b = 0.0, float(raw[sel].mean())
        new = ok & (np.abs(raw - (k * t + b)) <= land_tol)
        if (new == sel).all():
            break
        sel = new
    return float(k), float(b), sel


def _line_zero(t, dev, idx, step):
    """Zero crossing of a line through dev[idx]: (t0, slope, rms) or None.
    The readings must get deeper going away from the land (`step`)."""
    if len(idx) < RAMP_MIN_POINTS or np.ptp(t[idx]) < RAMP_MIN_SPAN:
        return None
    k, b = np.polyfit(t[idx], dev[idx], 1)
    rms = float(np.sqrt(np.mean((dev[idx] - (k * t[idx] + b)) ** 2)))
    if abs(k) < 1e-6 or k * step >= 0 or rms > RAMP_MAX_RMS:
        return None
    return -b / k, float(k), rms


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
    ends_out_of_range = 0 <= j < len(t) and not ok[j]
    last = j if ends_out_of_range else (ramp[-1] if ramp else i_out)
    extent = (float(min(t[i_land], t[last])), float(max(t[i_land], t[last])))
    ramp = np.array(ramp, dtype=int)
    deep = ramp[dev[ramp] < -RAMP_DEEP] if len(ramp) else ramp
    fit = _line_zero(t, dev, deep, step)
    if fit is not None and abs(fit[0] - mid) <= RAMP_MAX_SHIFT + gap:
        t0, k, rms = fit
        return Edge(t0, 'ramp_fit', rms / abs(k) / math.sqrt(len(deep)), bracket, len(deep), extent, k)
    if ends_out_of_range:
        i_ok = ramp[-1] if len(ramp) else i_land
        return Edge(0.5 * (t[i_ok] + t[j]), 'step', 0.5 * abs(t[j] - t[i_ok]), bracket, len(ramp), extent)
    fit = _line_zero(t, dev, ramp, step)
    if fit is not None and abs(fit[0] - mid) <= RAMP_MAX_SHIFT + gap:
        t0, k, rms = fit
        return Edge(t0, 'ramp_all', rms / abs(k) / math.sqrt(len(ramp)), bracket, len(ramp), extent)
    return Edge(mid, 'step_land', 0.5 * gap, bracket, len(ramp), extent)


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


def analyse_crossing(rows, model, n_edges, land_tol=LAND_TOL):
    """Edges of a crossing in 3-D.  rows: dicts with joints / raw / side / tau.
    Returns a dict: edges (Edge), points (arm xyz of every edge), centre (arm
    xyz of the middle of a groove's two edges, or the edge itself), width,
    wall (arm xyz of the one edge found as a wall line, else None), axis, info."""
    if len(rows) < 6:
        raise SolveError('crossing has only %d readings' % len(rows))
    tips, beams = [], []
    for r in rows:
        R, p = model.flange(r['joints'])
        tips.append(p + R @ model.tip_mm)
        beams.append(R @ model.beam_ee)
    tips, beam = np.array(tips), np.mean(beams, axis=0)
    tau = np.array([float(r['tau']) for r in rows])
    # the pass's axis: principal direction of the tip positions, pointing the way tau grows
    q0 = tips.mean(axis=0)
    _, _, vt = np.linalg.svd(tips - q0)
    u = vt[0]
    if np.dot(tips[np.argmax(tau)] - tips[np.argmin(tau)], u) < 0:
        u = -u
    t = (tips - q0) @ u
    ok = np.array([r['side'] == SIDE_OK and r['raw'] is not None for r in rows])
    edges, info = find_edges(t, [r['raw'] for r in rows], ok, n_edges, land_tol)
    # the edge point: where the beam meets the local land when the tip is at the edge's t
    pts = [q0 + e.t * u - (info['land_slope'] * e.t + info['land_offset']) * beam for e in edges]
    out = dict(edges=edges, points=pts, axis=u, info=info, wall=None, wall_index=None)
    if n_edges == 2:
        out['centre'] = 0.5 * (pts[0] + pts[1])
        out['width'] = float(edges[1].t - edges[0].t)
        ramps = [i for i, e in enumerate(edges) if e.method == 'ramp_fit']
        if len(ramps) == 1:
            out['wall'], out['wall_index'] = pts[ramps[0]], ramps[0]
    else:
        out['centre'] = pts[0]
        out['width'] = None
    return out


def near_edge_lead(beam_angle_deg):
    """How far before the near wall of a N-S groove the reading goes out of
    range (mm): the beam leans `beam_angle` into the groove and stays on the
    45 deg chamfer only until its hit point reaches the wall, i.e. while the
    tip is more than leg * tan(angle) short of it."""
    return g.EDGE_CHAMFER * math.tan(math.radians(beam_angle_deg))


def expected_width(kind, wall_index, beam_angle_deg):
    """The width a crossing should READ for a groove 2 * GROOVE_HALF_W wide."""
    w = 2.0 * g.GROOVE_HALF_W
    return w + near_edge_lead(beam_angle_deg) if kind == 'ns' and wall_index is not None else w


def beam_check(rows, model, cross=None):
    """The beam angle as this tag's own readings show it (a diagnostic; the
    model's angle comes from robot.yaml).  Two independent ways:
      * two in-range readings at one spot at different heights: the reading
        changes by dz / cos(angle);
      * a N-S groove's far wall: the reading changes by dt / sin(angle)."""
    out = dict(model_deg=round(model.beam_angle_deg, 2))
    num = den = 0.0
    n_pairs, prev = 0, None
    for r in rows:
        if r['phase'] not in ('descent', 'settle', 'surface') or r['side'] != SIDE_OK or r['raw'] is None:
            prev = None
            continue
        tip = model.tip(r['joints'])
        if prev is not None and prev[0] == r['step'] and np.hypot(*(tip[:2] - prev[1][:2])) < 0.05:
            dz, dr = float(tip[2] - prev[1][2]), float(r['raw'] - prev[2])
            if abs(dz) >= BEAM_PAIR_MIN_DZ:
                num, den, n_pairs = num - dz * dr, den + dz * dz, n_pairs + 1
        prev = (r['step'], tip, float(r['raw']))
    if n_pairs >= 3 and den > 0 and num / den > 1.0:
        out.update(from_height_steps_deg=round(math.degrees(math.acos(den / num)), 2), n_height_steps=n_pairs)
    slopes = [abs(e.slope) for v in (cross or {}).values() for e in v['edges'] if e.slope is not None and abs(e.slope) > 1.0]
    walls = [v for v in (cross or {}).values() if v.get('wall') is not None]
    if slopes and walls:
        out.update(from_wall_ramp_deg=round(math.degrees(math.asin(1.0 / float(np.mean(slopes)))), 2), n_walls=len(slopes))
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
            cross[cr.step] = analyse_crossing(cr_rows, model, cr.n_edges, land_tol)
        except SolveError as e:
            problems.append('%s: %s' % (cr.step, e))
    if 'x_ns_lo' not in cross or 'x_ns_hi' not in cross:
        raise SolveError('both N-S groove crossings are needed for yaw' + ('; ' + '; '.join(problems) if problems else ''))

    # ---- yaw and x: the line through the same feature of the two N-S crossings -
    # the far wall when both have its line (see the module text), else the middle
    lo, hi = cross['x_ns_lo'], cross['x_ns_hi']
    use_wall = lo['wall'] is not None and hi['wall'] is not None and lo['wall_index'] == hi['wall_index']
    c_lo, c_hi = (lvl(lo['wall']), lvl(hi['wall'])) if use_wall else (lvl(lo['centre']), lvl(hi['centre']))
    baseline = float(np.linalg.norm(c_hi - c_lo))
    if baseline < 100.0:
        raise SolveError('N-S crossings are only %.0f mm apart' % baseline)
    ey = (c_hi - c_lo) / baseline                    # plate +y in levelled arm coordinates
    ex = np.array([ey[1], -ey[0]])                   # plate +x
    xg = plan.crossing('x_ns_lo').feature
    if use_wall:
        side = 1.0 if float(ex @ (lvl(lo['wall']) - lvl(lo['centre']))) > 0 else -1.0
        x_o = xg + side * g.GROOVE_HALF_W - float(ex @ c_lo)
        x_source = 'far wall of the N-S groove (wall line) and the groove half width %.2f mm' % g.GROOVE_HALF_W
    else:
        x_o = xg - float(ex @ c_lo)
        x_source = 'middle of the N-S groove edges (no wall line in both crossings)'
        problems.append('x from the middle of the groove edges: biased ~%.1f mm toward the near edge'
                        % (0.5 * near_edge_lead(model.beam_angle_deg)))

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
    w_exp = {k: expected_width(plan.crossing(k).kind, cross[k]['wall_index'], model.beam_angle_deg) for k in widths}
    width_err = max([abs(widths[k] - w_exp[k]) for k in widths]) if widths else None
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
        x_source=x_source, y_source=y_source,
        arm_model=model.describe() if hasattr(model, 'describe') else None,
        edge_to_groove_measured_mm=r4(e2g_meas), edge_to_groove_used_mm=r4(e2g_used),
        beam_check=beam_check(rows, model, cross),
        quality=dict(plane_rms_mm=r4(np.sqrt(np.mean(res ** 2))), groove_width_err_mm=r4(width_err),
                     groove_widths_mm={k: r4(v) for k, v in widths.items()},
                     groove_widths_expected_mm={k: r4(v) for k, v in w_exp.items()},
                     yaw_baseline_mm=r4(baseline), recheck_dz_mm=r4(recheck), problems=problems),
    )

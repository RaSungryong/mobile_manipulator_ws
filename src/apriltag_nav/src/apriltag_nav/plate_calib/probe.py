# -*- coding: utf-8 -*-
"""The groove waveform experiment (V-05): what does the sensor really read
while the beam crosses a groove, in both directions?

The edge finder in solve.py was written from geometry alone (06 "빔 기울기와
모서리 모양").  This run records the waveform on the robot so that its
constants (LAND_TOL, RAMP_*) and the method can be checked before a whole
plate is measured:

    surface points of the tag (as in the real run: first point by the stepped
    descent, the plane from the rest)
    for each chosen crossing of the tag's plan:
        a dense pass in the plan's direction  (<step>_fwd)
        the same pass backwards               (<step>_bwd)

Every reading goes into the tag's raw file (phase 'probe'; `tau` is the
position along the PLAN's crossing for both directions, so the two passes
share one axis).  The report compares, per crossing, the groove width with
the CAD's 30.0 mm and the centre found forward with the one found backward.

Pure logic against a Rig, like procedure.py; runs against sim.SimRig offline.
A Rig may expose `last_read_note` (text about the individual samples behind
the last reading); it is stored in the row's note.

MODEL CHECK (2026-12-14, O-22) - `run_model_check`.  A stop's own plan
measures exactly what its pose needs - two N-S crossings (x, yaw), one E-W
groove (y) - so the pose always fits and nothing says whether the ARM MODEL is
right.  Give the plan extra crossings (plan.extra_crossing: a second E-W
groove, the N-S groove straight ahead, the next N-S groove) and run the
ordinary calibration procedure over it: the pose comes from the standard
crossings as always, and `model_check` reports where each extra feature READS
in the plate frame against where the plate has it (CAD; the E-W groove pitch
1200 mm is the user's tape reading).  A right model reads every extra within
its edge uncertainty; joint zero errors of a few tenths of a degree read the
second E-W groove ~15 mm off.  The record is a probe session, not a
calibration session.
"""
import numpy as np

from . import geometry as g
from . import procedure as pr
from . import solve as sv
from . import store as st
from .sensor import SIDE_FAR, SIDE_NEAR, SIDE_OK

PROBE_PHASE = 'probe'


def pass_names(step):
    return step + '_fwd', step + '_bwd'


STANDARD = ('x_ns_lo', 'x_ns_hi', 'x_ew', 'x_edge')


def extras_of(plan):
    return [c.step for c in plan.crossings if c.step not in STANDARD]


def default_crossings(plan):
    """One N-S groove crossing and the lane-direction feature(s) of the tag."""
    return ['x_ns_lo'] + [c.step for c in plan.crossings if c.kind in ('ew', 'edge')]


class ProbeRun(pr.TagRun):
    def _dense_pass(self, cr, name, taus):
        n, c = self.plane
        first = True
        for tau in taus:
            px, py = cr.at(float(tau))
            x, y, _ = [float(v) for v in self.rig.to_arm([px, py, 0.0])]
            xyz = [x, y, float(sv.plane_z(n, c, x, y))]
            if first:
                self._go_above(*xyz)
                first = False
            else:
                self._move(xyz)
            self._check_cancel()
            joints, raw, side = self.rig.read()
            self.n_reads += 1
            row = self.store.append(self.attempt, name, PROBE_PHASE, joints=joints,
                                    raw=raw if side == SIDE_OK else None, side=side, tau=float(tau),
                                    plate_xy=(px, py), target=self.pos,
                                    note=str(getattr(self.rig, 'last_read_note', '') or ''))
            self.rows.append(row)
        self._move([self.pos[0], self.pos[1], self.pos[2] + self.cfg.hop])

    def run_probe(self, crossings=None, step=0.5, half=30.0, surface_points=None, backward=True):
        """crossings: step ids of the plan (default_crossings); step: mm between
        readings; half: a groove pass covers the groove centre +- this (an
        edge pass always covers the plan's whole pass); surface_points: how
        many of the plan's surface points to take first (None = all);
        backward: False = the forward pass only (half the time; the two
        directions agreed to 0.01 mm on tags 103 - 105)."""
        ways = (0, 1) if backward else (0,)
        plan = self.plan
        names = list(crossings or default_crossings(plan))
        n_surf = len(plan.surface) if surface_points is None else max(1, min(int(surface_points), len(plan.surface)))
        try:
            for nm in names:
                plan.crossing(nm)                       # KeyError for an unknown step, before anything moves
            _, view = self._start(resume=False)
            self.store.update(kind='groove waveform probe (V-05), not a calibration',
                              steps=[plan.surface_step(i) for i in range(n_surf)]
                              + [pass_names(nm)[w] for nm in names for w in ways],
                              probe_settings=dict(crossings=names, step_mm=float(step), half_mm=float(half),
                                                  backward=bool(backward)))
            self._start_gate(view)                      # O-23: the base must hold still with the arm out
            for i in range(n_surf):
                s = plan.surface_step(i)
                self.store.mark_start(self.attempt, s)
                self._surface_point(i)
                self.store.mark_done(self.attempt, s)
                self.rig.log('[plate_calib probe] tag %d: %s done' % (self.store.tag, s))
                self._note_view(s)
            if self.plane is None:
                raise pr.Abort('no plate plane after %d surface point(s) (%d settled; they must not lie on one line)'
                               % (n_surf, len(self._surface_rows())))
            for nm in names:
                cr = plan.crossing(nm)
                L = cr.length
                if cr.kind == 'edge':
                    lo, hi = 0.0, L
                else:
                    lo, hi = max(0.0, L / 2.0 - half), min(L, L / 2.0 + half)
                taus = np.arange(lo, hi + 1e-6, float(step))
                for w in ways:
                    name, seq = pass_names(nm)[w], (taus, taus[::-1])[w]
                    self.store.mark_start(self.attempt, name)
                    self._dense_pass(cr, name, seq)
                    self.store.mark_done(self.attempt, name)
                    self.rig.log('[plate_calib probe] tag %d: %s done (%d readings)' % (self.store.tag, name, len(seq)))
                    self._note_view(name)
            self._retreat()
            rows = self.store.load_rows(self.attempt)
            report = analyse_probe(rows, plan, self.model, names, self.cfg.land_tol)
            return self.store.update(status=pr.STATUS_DONE, finished_at=st.now_stamp(),
                                     front_cam_after=self.rig.front_cam_view(), front_cam_drift=self._view_summary(),
                                     n_readings=len(rows), probe=report)
        except pr.Cancelled:
            return self.store.update(status=pr.STATUS_CANCELLED, reason='cancelled by the operator')
        except (pr.Abort, sv.SolveError, KeyError) as e:
            self.rig.log('[plate_calib probe] tag %d FAILED: %s' % (self.store.tag, e))
            self._retreat()
            return self.store.update(status=pr.STATUS_FAILED, reason=str(e))


def run_probe(rig, session_dir, plan, model, cfg=None, crossings=None, step=0.5, half=30.0,
              surface_points=None, lift_mm=0.0, backward=True):
    store = st.TagStore(session_dir, plan.stop.tag)
    return ProbeRun(rig, store, plan, model, cfg, None, lift_mm).run_probe(crossings, step, half, surface_points,
                                                                           backward)


# ------------------------------------------------------------------ analysis
def _r(v, nd=4):
    return None if v is None else round(float(v), nd)


def _waveform(rows):
    """What the readings of one pass looked like, without any model."""
    ok = [r for r in rows if r['side'] == SIDE_OK and r['raw'] is not None]
    out = dict(n=len(rows), n_ok=len(ok), n_far=sum(r['side'] == SIDE_FAR for r in rows),
               n_near=sum(r['side'] == SIDE_NEAR for r in rows))
    if ok:
        raw = np.array([r['raw'] for r in ok])
        out.update(raw_min_mm=_r(raw.min()), raw_max_mm=_r(raw.max()), raw_median_mm=_r(np.median(raw)))
    return out


def analyse_pass(rows, model, n_edges, land_tol=sv.LAND_TOL, kind=None):
    """Edges of one probe pass, plus the readings that are neither land nor
    out of range (the far wall's ramp, or anything unexpected)."""
    out = dict(waveform=_waveform(rows))
    try:
        a = sv.analyse_crossing(rows, model, n_edges, land_tol)
    except sv.SolveError as e:
        out['error'] = str(e)
        return out, None
    info = a['info']
    out.update(width_mm=_r(a['width']), edges=[e.as_dict() for e in a['edges']],
               edge_points_arm_mm=[[_r(v, 3) for v in p] for p in a['points']],
               centre_arm_mm=[_r(v, 3) for v in a['centre']],
               land_rms_mm=_r(info['land_rms']), land_slope_mm_per_mm=_r(info['land_slope'], 6),
               land_reading_mm=_r(info['land_offset']), n_land=info['n_land'])
    if a['width'] is not None:
        out['width_expected_mm'] = _r(sv.expected_width(kind, a['wall_index'], model.beam_angle_deg))
    if a['wall'] is not None:
        out['wall_arm_mm'] = [_r(v, 3) for v in a['wall']]
    return out, a


def analyse_probe(rows, plan, model, crossings, land_tol=sv.LAND_TOL):
    """The probe's report from its raw rows (also usable on a stored session)."""
    surf = [r for r in rows if r['phase'] == 'surface' and r['side'] == SIDE_OK]
    if len(surf) < 3:
        raise sv.SolveError('%d surface points, need 3 for the plane' % len(surf))
    P = np.array([model.spot(r['joints'], r['raw']) for r in surf])
    n, c, res = sv.fit_plane(P)
    report = dict(plane=dict(normal=[_r(v, 7) for v in n], c_mm=_r(c), n_points=len(surf),
                             rms_mm=_r(np.sqrt(np.mean(res ** 2))), max_mm=_r(np.abs(res).max()),
                             tilt_deg=_r(np.degrees(np.arccos(min(1.0, abs(n[2])))))),
                  cad_groove_width_mm=2.0 * g.GROOVE_HALF_W, land_tol_mm=land_tol, crossings={})
    for nm in crossings:
        cr = plan.crossing(nm)
        entry = dict(kind=cr.kind, feature_mm=cr.feature)
        found = {}
        for name in pass_names(nm):
            prow = [r for r in rows if r['step'] == name and r['phase'] == PROBE_PHASE]
            if not prow:
                continue
            entry[name], found[name] = analyse_pass(prow, model, cr.n_edges, land_tol, cr.kind)
        f, b = found.get(nm + '_fwd'), found.get(nm + '_bwd')
        if f is not None and b is not None:
            u = f['axis']
            d = np.asarray(b['centre']) - np.asarray(f['centre'])
            entry['bwd_minus_fwd'] = dict(
                centre_along_pass_mm=_r(d @ u), centre_total_mm=_r(np.linalg.norm(d)),
                width_mm=None if f['width'] is None else _r(b['width'] - f['width']),
                edges_along_pass_mm=[_r((np.asarray(pb) - np.asarray(pf)) @ u)
                                     for pf, pb in zip(f['points'], b['points'])])
            if f['wall'] is not None and b['wall'] is not None:
                entry['bwd_minus_fwd']['wall_along_pass_mm'] = _r((b['wall'] - f['wall']) @ u)
        report['crossings'][nm] = entry
        report.setdefault('_found', {}).update(found)
    report['beam_check'] = sv.beam_check(rows, model, {k: v for k, v in report.pop('_found', {}).items() if v is not None})
    return report


def run_model_check(rig, session_dir, plan, model, cfg=None, lift_mm=0.0):
    """The calibration procedure over a plan that carries extra crossings
    (module text), in its own session.  Returns the tag's yaml content with
    `model_check` added; a failed extra crossing fails the run but whatever
    was measured before it is still reported."""
    store = st.TagStore(session_dir, plan.stop.tag)
    cfg = cfg or pr.Config()
    out = pr.TagRun(rig, store, plan, model, cfg, None, lift_mm).run(resume=False)
    upd = dict(kind='arm model check (O-22): the calibration procedure with extra crossings; not a calibration session',
               probe_settings=dict(mode='model_check', extra=[
                   dict(step=c.step, kind=c.kind, feature_mm=c.feature, a=list(c.a), b=list(c.b))
                   for c in plan.crossings if c.step in extras_of(plan)]))
    if out.get('status') in (pr.STATUS_DONE, pr.STATUS_FAILED):
        try:
            upd['model_check'] = model_check(store.load_rows(out.get('attempt')), plan, model, cfg.land_tol)
        except sv.SolveError as e:
            upd['model_check'] = dict(error=str(e))
    return store.update(**upd)


def model_check(rows, plan, model, land_tol=sv.LAND_TOL):
    """Where the plan's EXTRA crossings read in the plate frame, through the
    pose solved from the same run's standard crossings (module text).
    rows: a calibration-procedure record (phases coarse / fine).  For a N-S groove the far wall's line (CAD: the
    groove's x toward the plate centre by the half width), else / for an E-W
    groove the middle of its two edges.  `model` may carry joint offsets
    (SensorModel(dq_deg=)): the same rows, another arm model."""
    res = sv.solve_tag(rows, plan, model, None, land_tol)
    T = np.array(res['T_plate_arm'])
    s = plan.stop.side
    out = dict(pose=res['pose'], plane_rms_mm=res['plane']['rms_mm'], y_source=res['y_source'], features={})
    by_step = {}
    for r in rows:
        by_step.setdefault(r['step'], []).append(r)
    for nm in extras_of(plan):
        cr = plan.crossing(nm)
        prow = [r for r in by_step.get(nm, []) if r['phase'] in ('coarse', 'fine')]
        if not prow:
            continue
        try:
            a = sv.analyse_crossing(prow, model, cr.n_edges, land_tol)
        except sv.SolveError as e:
            out['features'][nm] = dict(kind=cr.kind, error=str(e))
            continue
        axis = 0 if cr.kind == 'ns' else 1
        if cr.kind == 'ns' and a['wall'] is not None:
            p, cad, what = a['wall'], cr.feature - s * g.GROOVE_HALF_W, 'far wall'
        else:
            p, cad, what = a['centre'], cr.feature, 'middle of the two edges'
        reads = T[:3, :3] @ np.asarray(p, dtype=float) + T[:3, 3]
        out['features'][nm] = dict(kind=cr.kind, what=what, axis='xy'[axis], at_mm=_r(cr.a[1 - axis], 1),
                                   cad_mm=_r(cad, 3), reads_mm=_r(reads[axis], 3), diff_mm=_r(reads[axis] - cad, 3),
                                   height_mm=_r(reads[2], 3), width_mm=_r(a['width']))
    return out


def model_check_lines(mc, label=''):
    if not mc:
        return []
    if mc.get('error'):
        return ['model check%s: NOT possible - %s' % (label, mc['error'])]
    p = mc['pose']
    out = ['model check%s: pose from this probe x %+.2f y %+.2f z %.2f mm yaw %+.3f deg, plane rms %.2f mm'
           % (label, p['x_mm'], p['y_mm'], p['z_mm'], p['yaw_deg'], mc['plane_rms_mm'])]
    for nm, f in mc['features'].items():
        if f.get('error'):
            out.append('  %-10s NO EDGES: %s' % (nm, f['error']))
            continue
        out.append('  %-10s %s groove, %s: reads %s = %+9.2f mm, the plate has %+9.2f  ->  %+6.2f mm'
                   % (nm, f['kind'], f['what'], f['axis'], f['reads_mm'], f['cad_mm'], f['diff_mm']))
    return out


def summary_lines(report):
    """The report as text lines (for the operator log)."""
    p = report['plane']
    out = ['plane: %d points, rms %.3f mm, max %.3f mm, tilt %.3f deg'
           % (p['n_points'], p['rms_mm'], p['max_mm'], p['tilt_deg'])]
    for nm, e in report['crossings'].items():
        out.append('%s (%s, feature %+.0f):' % (nm, e['kind'], e['feature_mm']))
        for name in pass_names(nm):
            q = e.get(name)
            if q is None:
                continue
            w = q['waveform']
            head = '  %-12s %3d readings: %d in range, %d far, %d near' % (name, w['n'], w['n_ok'], w['n_far'], w['n_near'])
            if 'error' in q:
                out.append(head + '   NO EDGES: ' + q['error'])
                continue
            edges = ', '.join('%s%s +-%.2f' % (ed['method'], ' (%d pts)' % ed['n_ramp'] if ed['n_ramp'] else '',
                                               ed['unc_mm']) for ed in q['edges'])
            width = '' if q['width_mm'] is None else '   width %.3f mm (should read %.2f)' % (
                q['width_mm'], q.get('width_expected_mm', report['cad_groove_width_mm']))
            out.append(head + width + '   edges: ' + edges + '   land rms %.3f mm' % q['land_rms_mm'])
        d = e.get('bwd_minus_fwd')
        if d:
            out.append('  backward - forward: centre %+.3f mm along the pass%s; edges %s mm%s'
                       % (d['centre_along_pass_mm'],
                          '' if d['width_mm'] is None else ', width %+.3f mm' % d['width_mm'],
                          ', '.join('%+.3f' % v for v in d['edges_along_pass_mm']),
                          '' if d.get('wall_along_pass_mm') is None else '; wall line %+.3f mm' % d['wall_along_pass_mm']))
    b = report.get('beam_check') or {}
    if 'from_height_steps_deg' in b or 'from_wall_ramp_deg' in b:
        out.append('beam angle: model %.1f deg; this tag reads %s'
                   % (b['model_deg'], ', '.join(x for x in (
                       '%.1f deg from %d height steps' % (b['from_height_steps_deg'], b['n_height_steps'])
                       if 'from_height_steps_deg' in b else '',
                       '%.1f deg from the far wall ramp' % b['from_wall_ramp_deg'] if 'from_wall_ramp_deg' in b else '') if x)))
    return out


# ---------------------------------------------------------------------- plot
def plot_probe(rows, plan, crossings, path, report=None):
    """One panel per crossing: reading vs position along the pass, forward and
    backward.  Needs cv2; returns the path, or None when cv2 is missing or
    there is nothing to draw."""
    try:
        import cv2
    except ImportError:
        return None
    W, H, ML, MR, MT, MB = 1400, 420, 90, 30, 40, 50
    Y_LO, Y_HI = -24.0, 4.0                       # mm of reading shown; out of range is drawn on the frame
    panels = []
    for nm in crossings:
        cr = plan.crossing(nm)
        prow = {name: [r for r in rows if r['step'] == name and r['phase'] == PROBE_PHASE] for name in pass_names(nm)}
        taus = [r['tau'] for rs in prow.values() for r in rs]
        if not taus:
            continue
        t0, t1 = min(taus) - 1.0, max(taus) + 1.0
        img = np.full((H, W, 3), 255, np.uint8)

        def X(t):
            return int(round(ML + (t - t0) / (t1 - t0) * (W - ML - MR)))

        def Y(v):
            return int(round(MT + (Y_HI - v) / (Y_HI - Y_LO) * (H - MT - MB)))
        cv2.rectangle(img, (ML, MT), (W - MR, H - MB), (0, 0, 0), 1)
        for v in range(int(Y_LO), int(Y_HI) + 1, 4):
            cv2.line(img, (ML, Y(v)), (W - MR, Y(v)), (225, 225, 225), 1)
            cv2.putText(img, '%+d' % v, (ML - 45, Y(v) + 5), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 1)
        for t in range(int(np.ceil(t0 / 5.0)) * 5, int(t1) + 1, 5):
            cv2.line(img, (X(t), H - MB), (X(t), H - MB + 5), (0, 0, 0), 1)
            cv2.putText(img, '%d' % t, (X(t) - 10, H - MB + 22), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 1)
        cv2.line(img, (ML, Y(0.0)), (W - MR, Y(0.0)), (150, 150, 150), 1)
        colours = {nm + '_fwd': (200, 80, 0), nm + '_bwd': (0, 0, 220)}       # BGR: blue forward, red backward
        for k, (name, rs) in enumerate(prow.items()):
            col = colours[name]
            for r in rs:
                if r['side'] == SIDE_OK and r['raw'] is not None:
                    v = min(Y_HI, max(Y_LO, r['raw']))
                    if k == 0:                              # forward: open ring, backward: dot inside it
                        cv2.circle(img, (X(r['tau']), Y(v)), 5, col, 1)
                    else:
                        cv2.circle(img, (X(r['tau']), Y(v)), 2, col, -1)
                else:                                       # out of range: a tick on the bottom (far) / top (near) frame
                    yy = (H - MB - 4 - 8 * k) if r['side'] == SIDE_FAR else (MT + 4 + 8 * k)
                    cv2.line(img, (X(r['tau']), yy - 3), (X(r['tau']), yy + 3), col, 1)
            cv2.putText(img, name, (ML + 10 + 260 * k, MT - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.55, col, 2)
        title = 'tag %d %s (%s %+.0f)  x: mm along the pass, y: reading mm, frame ticks: out of range' % (
            plan.stop.tag, nm, cr.kind, cr.feature)
        cv2.putText(img, title, (ML + 540, MT - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 1)
        if report:
            e = report['crossings'].get(nm, {})
            txt = []
            for name in pass_names(nm):
                q = e.get(name) or {}
                if q.get('width_mm') is not None:
                    txt.append('%s width %.2f' % (name[-3:], q['width_mm']))
            d = e.get('bwd_minus_fwd')
            if d:
                txt.append('bwd-fwd centre %+.2f' % d['centre_along_pass_mm'])
            cv2.putText(img, '   '.join(txt), (ML + 10, H - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 1)
        panels.append(img)
    if not panels:
        return None
    cv2.imwrite(path, np.vstack(panels))
    return path

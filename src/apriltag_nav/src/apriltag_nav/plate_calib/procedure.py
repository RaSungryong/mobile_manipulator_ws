# -*- coding: utf-8 -*-
"""The measurement sequence of ONE tag, against an abstract Rig.

Pure logic: the Rig is the only thing that touches hardware, so the same
sequence runs against the simulator (sim.SimRig) and, on the robot PC, against
an adapter over /arm/* and /keyence/value.

The Rig (duck-typed; see class Rig for the contract):

    to_arm(plate_xyz) -> arm xyz   where the tf chain THINKS a plate point is.
                                   Used to get near a point, never in a result.
    move_tip(arm_xyz) -> bool      straight move of the vision tip, tool
                                   orientation fixed (arm rpy 180, 0, 0)
    read() -> (joints_deg, raw, side)   one settled reading (the adapter
                                   waits for the arm to rest and takes the
                                   median of fresh sensor values)
    sensor_alive() -> bool         fresh sensor messages are arriving
    front_cam_view() -> dict|None  {fore_mm, lateral_mm, angle_deg} of the drive
                                   tag at rest (D-27)
    cancelled() -> bool            operator stop
    wait(seconds)                  optional: a cancel-aware pause (default time.sleep)
    log(text)

Sequence (06_measurement_plan_kr.md): the start gate (O-23: arm out, the base
must hold still), first point by a stepped descent from
above (D-34), surface points, groove crossings along the fitted plane (D-28),
a re-read of the first point, solve.  Every reading is written to the tag's
raw file as it is taken, and every finished step is marked, so an interrupted
tag resumes at the first unfinished step - but only when front_cam still sees
the drive tag where it was (D-32); otherwise that tag starts over.
"""
import time

import numpy as np

from . import solve as sv
from . import store as st
from .sensor import SIDE_NEAR, SIDE_OK

STATUS_RUNNING, STATUS_DONE, STATUS_FAILED, STATUS_CANCELLED = 'running', 'done', 'failed', 'cancelled'


class Rig(object):
    """The hardware contract (documentation; any object with these methods works)."""

    def to_arm(self, plate_xyz):
        raise NotImplementedError

    def move_tip(self, arm_xyz):
        raise NotImplementedError

    def read(self):
        raise NotImplementedError

    def sensor_alive(self):
        raise NotImplementedError

    def front_cam_view(self):
        return None

    def cancelled(self):
        return False

    def log(self, text):
        pass


class Config(object):
    """Distances in mm, angles in deg."""
    travel_above = 100.0       # tip height above the estimated plate top while travelling in from home
    first_above = 40.0         # the first descent starts here (D-34)
    descent_step = 5.0         # must stay under the sensor window (~20 mm along the beam)
    descent_below = 30.0       # give up this far below the chain's estimate of the plate top
    hop = 10.0                 # lift between surface points
    zero_tol = 0.2             # a surface reading is settled inside this
    zero_iters = 6
    accept_raw = 1.0           # an unsettled surface reading is still usable inside this
    seek_step = 2.0            # local search when a later point arrives out of range
    seek_max = 10.0            #   before the plane is known (only the last height to go by)
    seek_max_plane = 4.0       #   once the plane predicts the height
    pre_plane_above = 6.0      # until the plane is known a new point is approached this far ABOVE the last
                               # point's height and read down from there: the plate's slope in the command
                               # frame is not known yet (robot, 2026-12-11: arrival up to 5 mm too close at
                               # s03; simulator with 1 deg of slope: case 5 mm from the plate)
    settle_max_down = 12.0     # a settle never takes the tip further down than this from where it started
    plane_min_spread = 0.15    # the surface points must not be near-collinear (2nd / 1st singular value)
    min_surface_points = 6     # fewer settled surface points than this fails the tag
    coarse_step = 2.0          # crossing: first pass
    fine_step = 0.2            # crossing: second pass around each edge
    fine_half = 3.0
    land_tol = sv.LAND_TOL
    plane_min_points = 4       # surface points before the plane predicts heights
    resume_tol_mm = 0.5        # front_cam view "unchanged" (O-14: proposal, not confirmed by the user)
    resume_tol_deg = 0.05
    view_every_step = True     # record front_cam's at-rest view of the drive tag after every step (O-21):
                               # the base was seen to move 0.45 mm / 0.05 deg during a run (tag 104, 2026-12-11)
    view_warn_mm = 1.0         # say so once when a step's view is this far from the start-of-run view.
    view_warn_deg = 0.10       # Above the normal wander: with the arm out over the plate the view sits
                               # 0.3-0.5 mm / up to 0.06 deg from the arm-at-home view and comes back
                               # (tag 104 calibration, 2026-12-11) - the chassis leaning, not sliding

    # --- start gate (O-23).  At tag 106 (2026-12-11) the base turned 0.10 deg / 1.2 mm the moment the arm went
    # out and 0.09 deg more while it moved about, so the surface points and the crossings were taken at
    # different base poses.  The size of the arrival's align residual did not predict it (tag 103 arrived at
    # -0.20 deg and stayed put).  So the gate tests the thing itself: arm out over the first point, swing to
    # the far end of the surface points and back, and front_cam must read the same before and after.
    start_gate = True
    gate_wait_s = 2.0          # arm at rest this long before each gate view
    gate_still_mm = 0.20       # "the same": fore / lateral change of the view over one swing ...
    gate_still_deg = 0.03      # ... and its angle (at-rest repeatability 0.01 mm / 0.013 deg; same arm pose,
                               # so the chassis lean cancels)
    gate_max_cycles = 4        # swings before the tag is refused
    gate_lean_mm = 0.8         # arm-home view -> arm-out view: more than this is not the usual lean
    gate_lean_deg = 0.07       # (0.1-0.4 mm / up to 0.05 deg at tags 104, 105); recorded and said, not refused

    def __init__(self, **kw):
        for k, v in kw.items():
            if not hasattr(Config, k):
                raise TypeError('unknown Config key %r' % k)
            setattr(self, k, v)


class Abort(Exception):
    """The tag cannot go on (recorded as failed; the data taken so far stays)."""


class NotSettled(Abort):
    """A surface point whose reading could not be brought to 0 (that point is skipped)."""


class Cancelled(Exception):
    pass


class Paused(Exception):
    """The run was asked to stop after a given step (`stop_after`): a staged
    first run.  Recorded like a cancel, so the next run resumes (D-32)."""


def same_view(a, b, cfg):
    """Has the base stayed where it was?  Both front_cam views must exist."""
    if not a or not b:
        return False
    return (abs(a['fore_mm'] - b['fore_mm']) <= cfg.resume_tol_mm
            and abs(a['lateral_mm'] - b['lateral_mm']) <= cfg.resume_tol_mm
            and abs(a['angle_deg'] - b['angle_deg']) <= cfg.resume_tol_deg)


def view_change(a, b):
    """b - a of two front_cam views."""
    return dict(fore_mm=round(b['fore_mm'] - a['fore_mm'], 3), lateral_mm=round(b['lateral_mm'] - a['lateral_mm'], 3),
                angle_deg=round(b['angle_deg'] - a['angle_deg'], 4))


def gate_line(data):
    """One line on the start gate of a run (from a tag's yaml content), or None."""
    g = (data or {}).get('start_gate')
    if not g:
        return None
    if not g.get('checked'):
        return 'start gate NOT checked: %s' % g.get('reason', '')
    d = g.get('on_loading') or {}
    line = ('start gate: arm out moved the front_cam view by fore %+.2f, lateral %+.2f mm, angle %+.3f deg; '
            % (d.get('fore_mm', 0.0), d.get('lateral_mm', 0.0), d.get('angle_deg', 0.0)))
    if g.get('settled'):
        line += 'at rest after %d swing(s)' % g.get('cycles', 0)
    else:
        line += 'NOT at rest after %d swing(s)' % g.get('cycles', 0)
    if g.get('moved_on_loading'):
        line += ' - MORE than the usual lean: the base moved when the arm went out; the result is the pose after that'
    return line


def drift_line(data):
    """One line on how far the front_cam view wandered during a run (from a
    tag's yaml content), or None when it was not recorded."""
    d = (data or {}).get('front_cam_drift')
    if not d:
        return None
    return ('front_cam during the run (%d views): fore %+.2f mm (at %s), lateral %+.2f mm (at %s), angle %+.3f deg (at %s); '
            'largest change between two steps at %s'
            % (d['n_views'], d['max_fore_mm'], d['max_fore_mm_at'], d['max_lateral_mm'], d['max_lateral_mm_at'],
               d['max_angle_deg'], d['max_angle_deg_at'], d['largest_step_change_at']))


class TagRun(object):
    def __init__(self, rig, store, plan, model, cfg=None, edge_to_groove_mm=None, lift_mm=0.0, stop_after=None):
        self.rig, self.store, self.plan, self.model = rig, store, plan, model
        # `model` solves the result.  Targets are sent in the controller's frame (nominal joint
        # zeros), so what predicts a tip height during the run is the command model.
        self.cmd_model = model.command_model() if hasattr(model, 'command_model') else model
        self.cfg = cfg or Config()
        self.edge_to_groove_mm = edge_to_groove_mm
        self.lift_mm = float(lift_mm)
        self.stop_after = stop_after   # a step id: stop (tip raised) once that step is done; the next run resumes
        self.attempt = 1
        self.rows = []
        self.pos = None            # last commanded tip position (arm), None = unknown (coming from home)
        self.z_last = None         # tip z of the last settled surface reading
        self.plane = None          # (n, c) once enough surface points exist
        self.n_moves = 0
        self.n_reads = 0
        self.views = []            # front_cam view after each step (dicts; d_* = change since the start)
        self._view0 = None
        self._view_warned = False

    # ------------------------------------------------------------ primitives
    def _check_cancel(self):
        if self.rig.cancelled():
            raise Cancelled()

    def _move(self, xyz):
        self._check_cancel()
        xyz = [float(v) for v in xyz]
        if not self.rig.move_tip(xyz):
            if self.rig.cancelled():             # the move was stopped by the operator, not refused
                raise Cancelled()
            raise Abort('move to arm (%.1f, %.1f, %.1f) failed' % tuple(xyz))
        self.pos = xyz
        self.n_moves += 1

    def _read(self, step, phase, tau=None, plate_xy=None, note=''):
        self._check_cancel()
        joints, raw, side = self.rig.read()
        self.n_reads += 1
        row = self.store.append(self.attempt, step, phase, joints=joints, raw=raw if side == SIDE_OK else None,
                                side=side, tau=tau, plate_xy=plate_xy, target=self.pos, note=note)
        self.rows.append(row)
        return row

    def _surface_rows(self):
        return [r for r in self.rows if r['phase'] == 'surface' and r['side'] == SIDE_OK]

    def _update_plane(self):
        surf = self._surface_rows()
        if len(surf) >= self.cfg.plane_min_points:
            P = np.array([self.cmd_model.spot(r['joints'], r['raw']) for r in surf])
            s = np.linalg.svd(P - P.mean(axis=0), compute_uv=False)
            if s[1] < self.cfg.plane_min_spread * s[0]:
                return                       # nearly on one line: the tilt across it is not known yet
            n, c, _ = sv.fit_plane(P)
            self.plane = (n, c)

    def _z_estimate(self, x, y):
        """Tip z that should read ~0 at arm (x, y), from what has been measured."""
        if self.plane is not None:
            n, c = self.plane
            return float(sv.plane_z(n, c, x, y))
        return self.z_last

    def _go_above(self, x, y, z):
        """Bring the tip to (x, y, z): from home through a high point, otherwise by a hop."""
        cfg = self.cfg
        if self.pos is None:
            self._move([x, y, z + cfg.travel_above])
        else:
            zt = max(self.pos[2], z) + cfg.hop
            self._move([self.pos[0], self.pos[1], zt])
            self._move([x, y, zt])
        self._move([x, y, z])

    def _retreat(self):
        """Straight up, as far as the travel height.  Up is the safe direction."""
        if self.pos is None:
            return
        try:
            if self.z_last is None:
                return                       # nothing measured: the first descent already went back up
            zt = self.z_last + self.cfg.travel_above
            if zt > self.pos[2]:
                self._move([self.pos[0], self.pos[1], zt])
        except (Abort, Cancelled):
            pass

    # ------------------------------------------------- front_cam per step
    def _note_view(self, step):
        """front_cam's at-rest view of the drive tag right after `step`, with
        its change since the start of the run.  Recorded, not acted on: it
        shows WHEN the base moves during a measurement and by how much."""
        if not self.cfg.view_every_step:
            return
        v = self.rig.front_cam_view()
        e = dict(step=step, stamp=st.now_stamp())
        if v:
            e.update(fore_mm=round(float(v['fore_mm']), 3), lateral_mm=round(float(v['lateral_mm']), 3),
                     angle_deg=round(float(v['angle_deg']), 4))
            b = self._view0
            if b:
                e.update(d_fore_mm=round(v['fore_mm'] - b['fore_mm'], 3),
                         d_lateral_mm=round(v['lateral_mm'] - b['lateral_mm'], 3),
                         d_angle_deg=round(v['angle_deg'] - b['angle_deg'], 4))
                self.rig.log('[plate_calib] tag %d: after %s front_cam vs start: fore %+.2f, lateral %+.2f mm, angle %+.3f deg'
                             % (self.store.tag, step, e['d_fore_mm'], e['d_lateral_mm'], e['d_angle_deg']))
                if not self._view_warned and (max(abs(e['d_fore_mm']), abs(e['d_lateral_mm'])) > self.cfg.view_warn_mm
                                              or abs(e['d_angle_deg']) > self.cfg.view_warn_deg):
                    self._view_warned = True
                    self.rig.log('[plate_calib] tag %d: the BASE HAS MOVED since the start of this run (more than '
                                 '%.1f mm / %.2f deg) - recorded, the measurement goes on'
                                 % (self.store.tag, self.cfg.view_warn_mm, self.cfg.view_warn_deg))
        else:
            e['seen'] = False
        self.views.append(e)
        self.store.update(front_cam_steps=self.views)

    def _view_summary(self):
        """Largest change of the front_cam view during the run and the step it was first reached at."""
        seen = [e for e in self.views if 'd_lateral_mm' in e]
        if not seen:
            return None
        out = dict(n_views=len(seen))
        for key, name in (('d_fore_mm', 'fore_mm'), ('d_lateral_mm', 'lateral_mm'), ('d_angle_deg', 'angle_deg')):
            worst = max(seen, key=lambda e: abs(e[key]))
            out['max_' + name] = worst[key]
            out['max_' + name + '_at'] = worst['step']
        # the largest change between two consecutive steps: where the base moved
        jump, at = 0.0, None
        prev = dict(d_lateral_mm=0.0, d_angle_deg=0.0, d_fore_mm=0.0)
        for e in seen:
            j = max(abs(e['d_lateral_mm'] - prev['d_lateral_mm']), abs(e['d_fore_mm'] - prev['d_fore_mm']),
                    abs(e['d_angle_deg'] - prev['d_angle_deg']) * 10.0)        # 0.1 deg counts like 1 mm
            if j > jump:
                jump, at = j, e['step']
            prev = e
        out['largest_step_change_at'] = at
        return out

    # ------------------------------------------------------------ start gate
    def _wait(self, seconds):
        if seconds > 0:
            getattr(self.rig, 'wait', time.sleep)(seconds)
        self._check_cancel()

    def _start_gate(self, home_view):
        """O-23: do not measure on a base that is still moving.  Arm out over
        the first surface point at the travel height, then swing to the surface
        point furthest along the lane and back until front_cam reads the same
        before and after a swing.  Raises Abort when it never does."""
        cfg, tag = self.cfg, self.store.tag
        if not cfg.start_gate:
            return
        if not home_view:
            gate = dict(checked=False, reason='front_cam does not see the drive tag at rest')
            self.store.update(start_gate=gate)
            self.rig.log('[plate_calib] tag %d: start gate NOT checked (%s)' % (tag, gate['reason']))
            return
        if not self.rig.sensor_alive():            # the arm does not leave home for a gate it cannot follow up
            raise Abort('the sensor is not sending values; the arm was not moved')
        p0 = self.plan.surface[0]
        far = max(self.plan.surface, key=lambda p: abs(p[1] - p0[1]))
        A = [float(v) for v in self.rig.to_arm([p0[0], p0[1], 0.0])]
        B = [float(v) for v in self.rig.to_arm([far[0], far[1], 0.0])]
        A[2] += cfg.travel_above
        B[2] += cfg.travel_above

        def view():
            self._wait(cfg.gate_wait_s)
            v = self.rig.front_cam_view()
            if not v:
                raise Abort('start gate: front_cam lost the drive tag with the arm out')
            return v

        self._move(A)
        prev = view()
        on_loading = view_change(home_view, prev)
        gate = dict(checked=True, settled=False, cycles=0, on_loading=on_loading, changes=[])
        for n in range(1, cfg.gate_max_cycles + 1):
            self._move(B)
            self._move(A)
            v = view()
            d = view_change(prev, v)
            gate['cycles'] = n
            gate['changes'].append(d)
            prev = v
            if max(abs(d['fore_mm']), abs(d['lateral_mm'])) <= cfg.gate_still_mm \
                    and abs(d['angle_deg']) <= cfg.gate_still_deg:
                gate['settled'] = True
                break
            self.rig.log('[plate_calib] tag %d: start gate, swing %d: the base moved (fore %+.2f, lateral %+.2f mm, '
                         'angle %+.3f deg) - again' % (tag, n, d['fore_mm'], d['lateral_mm'], d['angle_deg']))
        total = view_change(home_view, prev)
        gate['loaded_view'] = dict(fore_mm=prev['fore_mm'], lateral_mm=prev['lateral_mm'], angle_deg=prev['angle_deg'])
        gate['home_to_loaded'] = total
        gate['moved_on_loading'] = bool(max(abs(total['fore_mm']), abs(total['lateral_mm'])) > cfg.gate_lean_mm
                                        or abs(total['angle_deg']) > cfg.gate_lean_deg)
        self.store.update(start_gate=gate)
        self.rig.log('[plate_calib] tag %d: %s' % (tag, gate_line(dict(start_gate=gate))))
        if not gate['settled']:
            raise Abort('start gate: the base does not hold still with the arm out (front_cam still changed by '
                        'fore %+.2f, lateral %+.2f mm, angle %+.3f deg over the last of %d swings)'
                        % (d['fore_mm'], d['lateral_mm'], d['angle_deg'], gate['cycles']))

    # ------------------------------------------------------------ surface
    def _first_descent(self, step, x, y, z_chain, plate_xy):
        """D-34: nothing has been measured yet.  Step down from above until the sensor reads."""
        cfg = self.cfg
        if not self.rig.sensor_alive():
            raise Abort('the sensor is not sending values; the first descent was not started')
        top = [x, y, z_chain + cfg.travel_above]
        if self.pos is None or max(abs(a - b) for a, b in zip(self.pos, top)) > 1e-6:   # the start gate leaves the tip here
            self._move(top)
        z = z_chain + cfg.first_above
        self._move([x, y, z])
        while True:
            row = self._read(step, 'descent', plate_xy=plate_xy)
            if row['side'] == SIDE_OK:
                return z
            if row['side'] == SIDE_NEAR:
                self._move([x, y, z_chain + cfg.travel_above])
                raise Abort('the sensor reads TOO CLOSE at %.0f mm above the estimated plate top' % (z - z_chain))
            if not self.rig.sensor_alive():
                self._move([x, y, z_chain + cfg.travel_above])
                raise Abort('the sensor stopped sending values during the first descent')
            if z - cfg.descent_step < z_chain - cfg.descent_below - 1e-6:
                self._move([x, y, z_chain + cfg.travel_above])
                raise Abort('no surface found down to %.0f mm below the estimated plate top'
                            % cfg.descent_below)
            z -= cfg.descent_step
            self._move([x, y, z])

    def _settle(self, step, x, y, z, plate_xy):
        """Bring the reading to 0 and record it as the step's surface reading."""
        cfg = self.cfg
        sought, z_start = 0.0, z
        seek_max = cfg.seek_max if self.plane is None else cfg.seek_max_plane
        for it in range(cfg.zero_iters + int(seek_max / cfg.seek_step) + 1):
            joints, raw, side = self.rig.read()
            self._check_cancel()
            self.n_reads += 1
            last = it >= cfg.zero_iters - 1 and side == SIDE_OK
            settled = side == SIDE_OK and abs(raw) <= cfg.zero_tol
            if settled or (last and abs(raw) <= cfg.accept_raw):
                row = self.store.append(self.attempt, step, 'surface', joints=joints, raw=raw, side=side,
                                        plate_xy=plate_xy, target=self.pos, note='' if settled else 'not zeroed')
                self.rows.append(row)
                self.z_last = z
                return row
            row = self.store.append(self.attempt, step, 'settle', joints=joints,
                                    raw=raw if side == SIDE_OK else None, side=side, plate_xy=plate_xy,
                                    target=self.pos)
            self.rows.append(row)
            if side == SIDE_OK:
                z += raw * self.model.cos_beam          # raw > 0 = too close -> up
            else:
                if sought + cfg.seek_step > seek_max + 1e-6:
                    break
                sought += cfg.seek_step
                z += cfg.seek_step if side == SIDE_NEAR else -cfg.seek_step
            if z < z_start - cfg.settle_max_down - 1e-6:
                raise NotSettled('%s: the reading asks for more than %.0f mm of descent' % (step, cfg.settle_max_down))
            self._move([x, y, z])
        raise NotSettled('%s: the reading did not settle near 0' % step)

    def _surface_point(self, i):
        step = self.plan.surface_step(i)
        px, py = self.plan.surface[i]
        x, y, z_chain = [float(v) for v in self.rig.to_arm([px, py, 0.0])]
        z = self._z_estimate(x, y)
        if z is None:
            z = self._first_descent(step, x, y, z_chain, (px, py))
        else:
            if self.plane is None:
                z += self.cfg.pre_plane_above
            self._go_above(x, y, z)
        try:
            self._settle(step, x, y, z, (px, py))
        except NotSettled as e:
            if i == 0:
                raise
            # one point that will not read (the chain put it on a groove or a recess) is left out
            self.store.append(self.attempt, step, 'skipped', plate_xy=(px, py), target=self.pos, note=str(e))
            self.rig.log('[plate_calib] tag %d: %s skipped (%s)' % (self.store.tag, step, e))
            self._move([x, y, (self.z_last if self.z_last is not None else z) + self.cfg.hop])
        self._update_plane()

    # ------------------------------------------------------------ crossings
    def _crossing(self, cr):
        cfg = self.cfg
        if self.plane is None:
            raise Abort('%s: no plate plane yet (too few surface points)' % cr.step)
        n, c = self.plane
        L = cr.length

        def target(tau):
            px, py = cr.at(tau)
            x, y, _ = [float(v) for v in self.rig.to_arm([px, py, 0.0])]
            return [x, y, float(sv.plane_z(n, c, x, y))], (px, py)

        def scan(taus, phase):
            out = []
            for tau in taus:
                xyz, pxy = target(tau)
                self._move(xyz)
                out.append(self._read(cr.step, phase, tau=tau, plate_xy=pxy))
            return out

        xyz0, _ = target(0.0)
        self._go_above(*xyz0)
        coarse = scan(np.arange(0.0, L + 1e-6, cfg.coarse_step), 'coarse')
        try:
            edges, _ = sv.find_edges([r['tau'] for r in coarse], [r['raw'] for r in coarse],
                                     [r['side'] == SIDE_OK for r in coarse], cr.n_edges, cfg.land_tol)
        except sv.SolveError as e:
            raise Abort('%s: %s' % (cr.step, e))
        for e in edges:
            lo = max(0.0, e.extent[0] - cfg.fine_half)       # the whole edge: land, ramp, first out-of-range
            hi = min(L, e.extent[1] + cfg.fine_half)
            scan(np.arange(lo, hi + 1e-6, cfg.fine_step), 'fine')
        # leave the pass on a land point's height, lifted
        self._move([self.pos[0], self.pos[1], self.pos[2] + cfg.hop])

    def _recheck(self):
        first = [r for r in self._surface_rows() if r['step'] == self.plan.surface_step(0)]
        if not first or first[-1]['target'] is None:
            return
        x, y, z = first[-1]['target']
        self._go_above(x, y, z)
        self._read('recheck', 'recheck', plate_xy=self.plan.surface[0])

    # ------------------------------------------------------------ the run
    def _start(self, resume):
        """Decide between continuing and starting over; returns the done steps."""
        view = self.rig.front_cam_view()
        prev = self.store.read()
        done, resumed, note = [], False, ''
        if prev and prev.get('attempt'):
            self.attempt = int(prev['attempt'])
            unfinished = prev.get('status') in (STATUS_RUNNING, STATUS_FAILED, STATUS_CANCELLED)
            if resume and unfinished and same_view(prev.get('front_cam_before'), view, self.cfg):
                done, resumed = self.store.done_steps(self.attempt), True
                self.rows = self.store.load_rows(self.attempt)
                note = 'resumed: %d step(s) already done' % len(done)
            else:
                if unfinished and resume:
                    note = 'started over: the base is not where it was (front_cam view changed or unknown)'
                else:
                    note = 'measured again in the same session'
                archived = self.store.archive(self.attempt)
                if archived:
                    note += '; earlier readings kept in %s' % archived.split('/')[-1]
                self.attempt += 1
        self._view0 = view if not resumed else (prev.get('front_cam_before') or view)
        self.views = list(prev.get('front_cam_steps') or []) if resumed else []
        self.views = [e for e in self.views if e.get('step') in done]     # a half-done step is measured again
        if not resumed:
            self.store.write(dict(tag=self.store.tag, session=self.store.session))
            self.store.update(plate=self.plan.stop.plate, zone=self.plan.stop.zone, attempt=self.attempt,
                              status=STATUS_RUNNING, started_at=st.now_stamp(), front_cam_before=view,
                              lift_mm=self.lift_mm, note=note, steps=self.plan.steps())
        else:
            self.store.update(status=STATUS_RUNNING, note=note)
        if note:
            self.rig.log('[plate_calib] tag %d: %s' % (self.store.tag, note))
        # state rebuilt from the kept rows
        surf = self._surface_rows()
        if surf:
            self.z_last = surf[-1]['target'][2] if surf[-1]['target'] else None
        self._update_plane()
        return set(done), view

    def run(self, resume=True):
        """Measure the tag.  Returns the tag's yaml content (status done / failed / cancelled)."""
        plan = self.plan
        try:
            done, view = self._start(resume)
            if any(step not in done for step in plan.steps()):
                self._start_gate(view)
            for step in plan.steps():
                if step in done:
                    continue
                self.store.mark_start(self.attempt, step)
                if step == 'recheck':
                    self._recheck()
                elif step.startswith('s'):
                    self._surface_point(int(step[1:]))
                    if step == plan.surface_step(len(plan.surface) - 1) \
                            and len(self._surface_rows()) < self.cfg.min_surface_points:
                        raise Abort('only %d surface points settled' % len(self._surface_rows()))
                else:
                    self._crossing(plan.crossing(step))
                self.store.mark_done(self.attempt, step)
                self.rig.log('[plate_calib] tag %d: %s done' % (self.store.tag, step))
                self._note_view(step)
                if self.stop_after and step == self.stop_after and step != plan.steps()[-1]:
                    raise Paused(step)
            self._retreat()
            view_after = self.rig.front_cam_view()
            rows = self.store.load_rows(self.attempt)
            result = sv.solve_tag(rows, plan, self.model, self.edge_to_groove_mm, self.cfg.land_tol)
            result['lift_mm'] = self.lift_mm
            result['measured_at'] = st.now_stamp()
            before = (self.store.read() or {}).get('front_cam_before')
            moved = None
            if before and view_after:
                moved = dict(fore_mm=round(view_after['fore_mm'] - before['fore_mm'], 3),
                             lateral_mm=round(view_after['lateral_mm'] - before['lateral_mm'], 3),
                             angle_deg=round(view_after['angle_deg'] - before['angle_deg'], 4))
            return self.store.update(status=STATUS_DONE, finished_at=st.now_stamp(), front_cam_after=view_after,
                                     front_cam_moved=moved, front_cam_drift=self._view_summary(),
                                     n_readings=len(rows), result=result)
        except Paused as e:
            self._retreat()
            self.rig.log('[plate_calib] tag %d: stopped after %s as asked (stop_after); run again to continue'
                         % (self.store.tag, e))
            return self.store.update(status=STATUS_CANCELLED, reason='paused after step %s (stop_after)' % e)
        except Cancelled:
            return self.store.update(status=STATUS_CANCELLED, reason='cancelled by the operator')
        except (Abort, sv.SolveError) as e:
            self.rig.log('[plate_calib] tag %d FAILED: %s' % (self.store.tag, e))
            self._retreat()
            return self.store.update(status=STATUS_FAILED, reason=str(e))


def run_tag(rig, session_dir, plan, model, cfg=None, resume=True, edge_to_groove_mm=None, lift_mm=0.0,
            stop_after=None):
    store = st.TagStore(session_dir, plan.stop.tag)
    return TagRun(rig, store, plan, model, cfg, edge_to_groove_mm, lift_mm, stop_after).run(resume=resume)


def result_brief(data):
    """What is kept of a result that a re-solve replaces."""
    r = (data or {}).get('result')
    if not r:
        return None
    return dict(pose=r.get('pose'), arm_model=r.get('arm_model') or dict(name='urdf', joint_offsets_deg=[0.0] * 6,
                                                                       note='solved before results carried their arm model'),
                plane_rms_mm=(r.get('quality') or {}).get('plane_rms_mm'),
                solved_at=data.get('resolved_at') or data.get('finished_at'))


def resolve_tag(session_dir, plan, model, edge_to_groove_mm=None, land_tol=sv.LAND_TOL):
    """Solve a tag again from its raw file (a changed method or arm model, or
    the measured edge-to-groove distance of the neighbour for an end stop).
    The pose it replaces stays in the yaml under `superseded_results`."""
    store = st.TagStore(session_dir, plan.stop.tag)
    data = store.read() or {}
    result = sv.solve_tag(store.load_rows(), plan, model, edge_to_groove_mm, land_tol)
    result['lift_mm'] = data.get('lift_mm', 0.0)
    result['measured_at'] = (data.get('result') or {}).get('measured_at') or data.get('finished_at')
    kept = list(data.get('superseded_results') or [])
    old = result_brief(data)
    if old and (old['pose'] != result['pose'] or old['arm_model'].get('joint_offsets_deg') != result['arm_model']['joint_offsets_deg']):
        kept.insert(0, old)
    return store.update(result=result, resolved_at=st.now_stamp(), superseded_results=kept)


def neighbour_edge_distance(session_dir, plan, map_tags):
    """For an END stop: the edge-to-groove distance measured at the second-
    from-end stop of the same lane end, looked up in this session's results.
    Returns (mm or None, tag or None)."""
    from . import plan as pl
    y_n = pl.end_stop_neighbour(plan.stop)
    if y_n is None:
        return None, None
    # any stop of the same lane end that measured both the edge and a
    # groove will do; the nearest one is taken (which stops exist depends on
    # the tag layout: +-2000 until 2026-12, +-1750 after)
    best = None
    for tag in st.list_session_tags(session_dir):
        try:
            other = pl.stop_for_tag(tag, map_tags)
        except (KeyError, ValueError):
            continue
        if other.zone != plan.stop.zone or other.stop_y * plan.stop.stop_y <= 0 or other.tag == plan.stop.tag:
            continue
        res = (st.TagStore(session_dir, tag).read() or {}).get('result') or {}
        if res.get('edge_to_groove_measured_mm') is None:
            continue
        d = abs(other.stop_y - plan.stop.stop_y)
        if best is None or d < best[0]:
            best = (d, float(res['edge_to_groove_measured_mm']), tag)
    return (best[1], best[2]) if best else (None, None)

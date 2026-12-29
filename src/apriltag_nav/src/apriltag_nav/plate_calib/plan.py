# -*- coding: utf-8 -*-
"""What to measure at one drive tag: surface points and groove crossings.

Rules: docs/discussions/plate_manual_calibration/06_measurement_plan_kr.md.
All coordinates are NOMINAL plate-frame mm (design lane and mount positions);
the procedure goes near them and records what the sensor sees.

Zones: B and C stand on plate 1's west / east side, D and E on plate 2's.
`side` is -1 when the robot stands at x < plate centre (B, D), +1 otherwise.
In the measurement pose (tool straight down, arm rpy (180, 0, 0)) the arm
base +y axis points INTO the plate and the arm +x axis runs along the lane:

    arm_x = side * (y - stop_y)        arm_y = arm_dist - side * x
"""
import math

import numpy as np

from . import geometry as g

CAMERA_OFFSET_M = 0.55                       # base centre to front_cam lens (robot.yaml camera_offset)
ZONES = {                                    # zone -> (plate, side, arm base |x| from the plate centre)
    'B': (1, -1, 1610.0),
    'C': (1, +1, 1610.0),
    'D': (2, -1, 1620.0),                    # lane at 3.89 - 1.71, plate centre at 3.90 (the layout until 2026-12)
    'E': (2, +1, 1600.0),
}
PLATE_CENTRE_X_M = {1: 0.0, 2: 3.90}         # plate centres in the map frame
ARM_TOWARD_PLATE = 100.0                     # the arm base sits this far from the lane toward the plate (design mount)
EW_NEAR_MAX = 550.0                          # the E-W groove is crossed at |x| = 450 up to this far along the lane
EW_FAR_MAX = 800.0                           # ... and at |x| = 860 (nearer the robot) up to this far
EDGE_FROM = 1700.0                           # stops at |y| >= this also cross the plate's short edge
LANE_REACH_MAX = 1100.0                      # flange reach limit of a lane-feature crossing's far end
ARM_Z_ABOVE_PLATE = 572.0                    # nominal: arm base 652 above the floor, plate top 80
TIP_AHEAD = 252.0                            # tip is this far further into the plate than the flange axis
REACH_MIN, REACH_MAX = 650.0, 1150.0         # flange horizontal reach used by the plan
REACHES = (700.0, 850.0, 1000.0, 1150.0)
AZIMUTHS = (-45.0, -22.5, 0.0, 22.5, 45.0)
MARGIN = 35.0                                # surface points keep this far from features (the chain's xy error is ~25)
FIRST_POINT_MARGIN = 100.0                   # the first point of a tag (D-34)
INTERSECTION_KEEPOUT = 60.0                  # a crossing stays this far from a groove intersection
NS_GROOVE_XA = 600.0                         # the N-S groove used for yaw, on the robot's side
CROSS_HALF = 50.0                            # a crossing spans the feature +- this
EDGE_BEFORE, EDGE_AFTER = 50.0, 30.0         # short-edge crossing: from 50 mm inside to 30 mm outside the knee


class Stop(object):
    """A drive tag's stop, nominal."""

    def __init__(self, tag, zone, stop_y, arm_dist=None):
        self.tag = int(tag)
        self.zone = zone
        self.plate, self.side, self.arm_dist = ZONES[zone]
        if arm_dist is not None:
            self.arm_dist = float(arm_dist)
        self.stop_y = float(stop_y)

    # nominal arm base pose in the plate frame, and the two conversions
    def T_plate_arm(self):
        s = self.side
        T = np.eye(4)
        T[:3, :3] = np.array([[0.0, -s, 0.0], [s, 0.0, 0.0], [0.0, 0.0, 1.0]])
        T[:3, 3] = [s * self.arm_dist, self.stop_y, ARM_Z_ABOVE_PLATE]
        return T

    def to_arm(self, p):
        """Nominal plate (x, y, z) -> arm (x, y, z)."""
        T = self.T_plate_arm()
        return T[:3, :3].T @ (np.asarray(p, dtype=float) - T[:3, 3])

    def __repr__(self):
        return 'Stop(tag %d, zone %s, plate %d, y %+.0f)' % (self.tag, self.zone, self.plate, self.stop_y)


STOP_GRID_MM = 50.0                          # nominal stops lie on a 50 mm grid (old layout x00, new layout x50 / x00)


def stop_for_tag(tag, map_tags=None, robot_yaml=None):
    """The Stop of a WORK tag, from map.yaml (zone and y).  The stop is
    0.55 m behind the tag along the lane heading (+y in B / D, -y in C / E),
    plus the distance the tag rests ahead of the lens when it has its own
    stop column (robot.yaml stop_offset_by_tag; `robot_yaml` = that file as
    a dict, read from disk when None); y is snapped to the 50 mm grid
    because the plan is nominal (100 mm until 2026-12-29: the new layout's
    stops are on x50 and round() sends 22.5 to 22)."""
    import yaml
    from apriltag_nav import paths
    from apriltag_nav.stop_columns import rest_fore_m
    if map_tags is None:
        with open(paths.MAP_PATH) as f:
            map_tags = yaml.safe_load(f)['tags']
    if robot_yaml is None:
        with open(paths.CONFIG_PATH) as f:
            robot_yaml = yaml.safe_load(f) or {}
    info = map_tags.get(int(tag)) or map_tags.get(str(tag))
    if info is None:
        raise KeyError('tag %s is not in the map' % tag)
    zone = str(info.get('zone', ''))
    if zone not in ZONES:
        raise ValueError('tag %s is in zone %r, not beside a plate (B / C / D / E)' % (tag, zone))
    heading = +1.0 if zone in ('B', 'D') else -1.0
    behind_mm = (CAMERA_OFFSET_M + rest_fore_m(robot_yaml, tag)) * 1000.0
    stop_y = float(info['y']) * 1000.0 - heading * behind_mm
    return Stop(tag, zone, math.floor(stop_y / STOP_GRID_MM + 0.5) * STOP_GRID_MM, _arm_dist(zone, info))


def _arm_dist(zone, info):
    """Nominal arm base distance from the plate centre. Plate 1 (B / C): the
    design 1610 whatever the map says (its tags carry CALIBRATED x, up to
    17 mm off the lane). Plate 2 (D / E): from the lane x in the map, on a
    10 mm grid within 1600 .. 1620 - the lanes were 2.18 / 5.60 (1620 / 1600)
    and are 2.19 / 5.61 (1610 / 1610) in the new layout (tag layout D-21)."""
    plate, _, table = ZONES[zone]
    if plate != 2:
        return table
    try:
        d = abs(float(info['x']) - PLATE_CENTRE_X_M[plate]) * 1000.0 - ARM_TOWARD_PLATE
    except (KeyError, TypeError, ValueError):
        return table
    return min(1620.0, max(1600.0, math.floor(d / 10.0 + 0.5) * 10.0))


class Crossing(object):
    """One straight pass over a groove or over the plate's short edge.

    kind 'ns'   : a groove running along y, crossed along x.   feature = its x
    kind 'ew'   : a groove running along x, crossed along y.   feature = its y
    kind 'edge' : the short edge (start of the chamfer), crossed along y going
                  outward.                                      feature = its y
    a, b are the plate (x, y) of the pass's start and end.
    """

    def __init__(self, step, kind, feature, a, b):
        self.step, self.kind, self.feature = step, kind, float(feature)
        self.a = (float(a[0]), float(a[1]))
        self.b = (float(b[0]), float(b[1]))

    @property
    def length(self):
        return math.hypot(self.b[0] - self.a[0], self.b[1] - self.a[1])

    def at(self, tau):
        f = tau / self.length
        return (self.a[0] + (self.b[0] - self.a[0]) * f, self.a[1] + (self.b[1] - self.a[1]) * f)

    @property
    def n_edges(self):
        return 1 if self.kind == 'edge' else 2

    def __repr__(self):
        return 'Crossing(%s %s %+.0f, %s -> %s)' % (self.step, self.kind, self.feature, self.a, self.b)


class TagPlan(object):
    def __init__(self, stop, surface, crossings):
        self.stop = stop
        self.surface = surface            # [(x, y)], the first one is the tag's first point
        self.crossings = crossings        # [Crossing], N-S pair first

    def surface_step(self, i):
        return 's%02d' % i

    def steps(self):
        """Step ids in the order they are measured."""
        return ([self.surface_step(i) for i in range(len(self.surface))]
                + [c.step for c in self.crossings] + ['recheck'])

    def crossing(self, step):
        for c in self.crossings:
            if c.step == step:
                return c
        raise KeyError(step)


def flange_reach(s, u):
    """Horizontal flange reach for a tip at (s along the lane, u into the plate) from the arm base."""
    return math.hypot(s, u - TIP_AHEAD)


def _surface_points(stop):
    pts = []
    for r in REACHES:
        for az in AZIMUTHS:
            a = math.radians(az)
            s, u = r * math.sin(a), r * math.cos(a) + TIP_AHEAD
            xa = stop.arm_dist - u
            # nudge along the lane (the reach changes little) until the point is on a land
            for ds in (0, 40, -40, 80, -80, 120, -120):
                y = stop.stop_y + s + ds
                rr = flange_reach(s + ds, u)
                if g.on_land(xa, y, MARGIN) and REACH_MIN <= rr <= REACH_MAX + 50.0:
                    pts.append(dict(x=stop.side * xa, y=y, reach=rr, reach_nom=r, az=az))
                    break
    return pts


def _order_surface(pts):
    """First point: far from every feature (D-34), mid reach, near the front.
    The rest by nearest neighbour, to keep the moves short."""
    cand = [p for p in pts if g.on_land(p['x'], p['y'], FIRST_POINT_MARGIN)]
    if not cand:
        raise ValueError('no surface point is %.0f mm clear of the plate features' % FIRST_POINT_MARGIN)
    first = min(cand, key=lambda p: (abs(p['reach_nom'] - 850.0), abs(p['az'])))
    out, rest = [first], [p for p in pts if p is not first]
    while rest:
        last = out[-1]
        nxt = min(rest, key=lambda p: math.hypot(p['x'] - last['x'], p['y'] - last['y']))
        out.append(nxt)
        rest.remove(nxt)
    return out


def _clear_of_intersections(y):
    return all(abs(y - yg) >= INTERSECTION_KEEPOUT for yg in g.EW_GROOVES)


def _yaw_crossing_ys(stop):
    """Two crossings of the |x| = 600 groove, as far apart as the reach allows."""
    u = stop.arm_dist - NS_GROOVE_XA
    lo_lim, hi_lim = -g.Y_EDGE + 100.0, g.Y_EDGE - 100.0
    best = None
    for s1 in range(-850, 1, 50):
        for s2 in range(0, 851, 50):
            y1, y2 = stop.stop_y + s1, stop.stop_y + s2
            if not (lo_lim <= y1 and y2 <= hi_lim):
                continue
            if not (_clear_of_intersections(y1) and _clear_of_intersections(y2)):
                continue
            if max(flange_reach(s1, u), flange_reach(s2, u)) > 1100.0:
                continue
            key = (s2 - s1, -abs(s1 + s2))            # longest baseline, then most symmetric
            if best is None or key > best[0]:
                best = (key, y1, y2)
    if best is None:
        raise ValueError('no pair of N-S groove crossings is reachable from %r' % stop)
    return best[1], best[2]


def _lane_features(stop):
    """What fixes the along-lane position: an E-W groove, and / or the plate's
    short edge at the lane ends (D-20)."""
    out = []
    yg = min(g.EW_GROOVES, key=lambda v: abs(v - stop.stop_y))
    d = abs(yg - stop.stop_y)
    # |x| = 450 was 400 mm at most until 2026-12-29; 550 takes the new
    # layout's stops 450 / 550 mm from a groove (flange reach 1088 mm at the
    # far end of the pass; the |x| = 860 pass would be closer to the robot)
    if d <= EW_NEAR_MAX + 1e-6:
        out.append(('ew', yg, 450.0))
    elif d <= EW_FAR_MAX + 1e-6:
        out.append(('ew', yg, 860.0))
    if abs(stop.stop_y) >= EDGE_FROM - 1e-6:
        # the short edge, at the |x| the far end of the pass is reachable
        # from: 450 from the last 500 mm of the lane, 860 from further in
        # (new layout: the +-1750 stops, 740 mm from the edge - they measure
        # the groove AND the edge, which is what an end stop borrows)
        ye = g.Y_EDGE - g.CHAMFER
        far = ye + EDGE_AFTER - abs(stop.stop_y)
        for xa in (450.0, 860.0):
            if flange_reach(far, stop.arm_dist - xa) <= LANE_REACH_MAX:
                out.append(('edge', math.copysign(ye, stop.stop_y), xa))
                break
    return out


def plan_tag(stop):
    """The measurement plan of one stop."""
    surface = [(p['x'], p['y']) for p in _order_surface(_surface_points(stop))]
    s = stop.side
    crossings = []
    y_lo, y_hi = _yaw_crossing_ys(stop)
    for name, y in (('x_ns_lo', y_lo), ('x_ns_hi', y_hi)):
        # from the robot's side into the plate: the beam leans the same way
        crossings.append(Crossing(name, 'ns', s * NS_GROOVE_XA,
                                  (s * (NS_GROOVE_XA + CROSS_HALF), y), (s * (NS_GROOVE_XA - CROSS_HALF), y)))
    for kind, yv, xa in _lane_features(stop):
        if kind == 'ew':
            crossings.append(Crossing('x_ew', 'ew', yv, (s * xa, yv - CROSS_HALF), (s * xa, yv + CROSS_HALF)))
        else:
            out = math.copysign(1.0, yv)
            crossings.append(Crossing('x_edge', 'edge', yv,
                                      (s * xa, yv - out * EDGE_BEFORE), (s * xa, yv + out * EDGE_AFTER)))
    return TagPlan(stop, surface, crossings)


def plan_for_tag(tag, map_tags=None, robot_yaml=None):
    return plan_tag(stop_for_tag(tag, map_tags, robot_yaml))


EXTRA_REACH_MAX = REACH_MAX                  # flange reach limit of an extra crossing's two ends


def extra_crossing(stop, name, kind, feature, at):
    """An ADDITIONAL crossing for the groove probe's consistency check (O-22) -
    never part of a calibration.  A stop's own plan has exactly the features
    its pose needs (two N-S crossings, one E-W groove), so nothing in it says
    whether the arm MODEL is right; one more feature of known position does.

    kind 'ns': the groove along y at plate x = `feature`, crossed at y = `at`
               (from the robot's side into the plate, like the plan's own).
    kind 'ew': the groove along x at plate y = `feature`, crossed at x = `at`.
    Refused (ValueError) when the groove does not exist, the pass is not on
    lands at both ends, runs over a recess / notch / the rim, is closer than
    INTERSECTION_KEEPOUT to a groove intersection, or an end is outside the
    plan's flange reach band."""
    s, feature, at = stop.side, float(feature), float(at)
    if name in ('x_ns_lo', 'x_ns_hi', 'x_ew', 'x_edge') or not str(name).startswith('x_'):
        raise ValueError('extra crossing name %r: use a new name that starts with x_ (e.g. x_ew2, x_ns_mid)' % (name,))
    if kind == 'ns':
        if not any(abs(feature - xg) < 1e-6 for xg in g.NS_GROOVES):
            raise ValueError('%s: no N-S groove at x = %+.0f (grooves: %s)' % (name, feature, list(g.NS_GROOVES)))
        if not _clear_of_intersections(at):
            raise ValueError('%s: y = %+.0f is within %.0f mm of an E-W groove (an intersection has no walls)'
                             % (name, at, INTERSECTION_KEEPOUT))
        a, b = (feature + s * CROSS_HALF, at), (feature - s * CROSS_HALF, at)
    elif kind == 'ew':
        if not any(abs(feature - yg) < 1e-6 for yg in g.EW_GROOVES):
            raise ValueError('%s: no E-W groove at y = %+.0f (grooves: %s)' % (name, feature, list(g.EW_GROOVES)))
        if any(abs(at - xg) < INTERSECTION_KEEPOUT for xg in g.NS_GROOVES):
            raise ValueError('%s: x = %+.0f is within %.0f mm of a N-S groove (an intersection has no walls)'
                             % (name, at, INTERSECTION_KEEPOUT))
        a, b = (at, feature - CROSS_HALF), (at, feature + CROSS_HALF)
    else:
        raise ValueError('%s: kind %r (use "ns" or "ew")' % (name, kind))
    for end, (x, y) in (('start', a), ('end', b)):
        if not g.on_land(x, y, 10.0):
            raise ValueError('%s: its %s (%+.0f, %+.0f) is not on a land 10 mm clear of every feature' % (name, end, x, y))
        rr = flange_reach(s * (y - stop.stop_y), stop.arm_dist - s * x)
        if not (REACH_MIN <= rr <= EXTRA_REACH_MAX):
            raise ValueError('%s: flange reach %.0f mm at its %s (allowed %.0f .. %.0f)'
                             % (name, rr, end, REACH_MIN, EXTRA_REACH_MAX))
    xs, ys = np.linspace(a[0], b[0], 101), np.linspace(a[1], b[1], 101)
    if not np.all(np.isfinite(g.height(xs, ys))):
        raise ValueError('%s: the pass runs over a recess, a notch or off the plate' % name)
    return Crossing(str(name), kind, feature, a, b)


def end_stop_neighbour(stop):
    """The stop y of the second-from-end stop whose measured edge-to-groove
    distance an END stop should use (D-20), or None when this stop measures
    a groove itself."""
    kinds = [k for k, _, _ in _lane_features(stop)]
    if 'ew' in kinds or 'edge' not in kinds:
        return None
    # the first stop inward that measures both; which stops exist depends on
    # the layout (+-2000 until 2026-12, +-1750 after), so the caller takes
    # the nearest stop of the same lane end that HAS a measured distance
    y = abs(stop.stop_y)
    while y > 0:
        y -= STOP_GRID_MM
        k = [x for x, _, _ in _lane_features(Stop(stop.tag, stop.zone, math.copysign(y, stop.stop_y), stop.arm_dist))]
        if 'ew' in k and 'edge' in k:
            return math.copysign(y, stop.stop_y)
    return None

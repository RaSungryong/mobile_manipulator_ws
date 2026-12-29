#!/usr/bin/env python3
"""Offline checks of the per-tag stop columns and the dock stop-pose node
(2026-12-24) — the real MobileController and MapManager on the NEW tag
layout (config/map_new_layout.yaml) against check_nav_sequencing's plant
(unicycle, 0.55 s / 0.25 s command delays, simulated front_cam). No ROS.

    python3 src/apriltag_nav/tools/check_stop_columns.py

What "right" means here: after every command the BASE CENTRE stands on the
design stop pose of docs/discussions/tag_layout_revision/07_new_layout_tags
.csv (5 mm / 0.25 deg), although the tags of the new layout are not under
the lens there. Exit status 1 on failure.
"""
import copy
import re
import csv
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import check_nav_sequencing as N  # noqa: E402  (stubs rospy, loads robot.yaml, the plant)

from apriltag_nav.map_manager import MapManager            # noqa: E402
from apriltag_nav.mobile_controller import MobileController  # noqa: E402
from apriltag_nav.stop_columns import (StopColumns, view_nodes_from_tags,  # noqa: E402
                                       overlay_lines, parse_by_tag)
import make_new_layout_map as G  # noqa: E402

WS = os.path.join(HERE, '..')
NEW_MAP = os.path.join(WS, 'config', 'map_new_layout.yaml')
TABLE_CSV = G.TABLE
# the camera the layout's stop columns are computed for
N.FX = N.FY = G.FRONT_CAM_FX
N.Z = G.LENS_HEIGHT_M
CAM, Rate, LOG, CLK = N.CAM, N.Rate, N.LOG, N.CLK
PXM = G.PX_PER_M
HDG = {'A': 0.0, 'DOCK': 0.0, 'B': math.pi / 2, 'D': math.pi / 2, 'C': -math.pi / 2, 'E': -math.pi / 2}

_tags, _edges, BY_TAG, _dock_fore = G.build()
DOCK, DOCK_POSE = G.DOCK_NODE, (G.DOCK_POSE_X, 3.02, 0.0)
# Where tag 500 rests ahead of the lens at the dock and at the zone B entry
# pose, and the hop between the two — from the generator's inputs (207 / 5 /
# 202 mm by design; 198.7 / 9.5 / 189 mm since the plate and the charger were
# moved on 2026-12-29).
DOCK_FORE = G.build()[3]
ENTRY_FORE = G.build()[2][500] / G.PX_PER_M
DOCK_HOP = DOCK_FORE - ENTRY_FORE
with open(TABLE_CSV, newline='') as f:
    STOP = {int(r['id']): (float(r['stop_x_m']), float(r['stop_y_m']), float(r['heading_deg']))
            for r in csv.DictReader(f)}
STOP[DOCK] = DOCK_POSE


class Plant(N.Plant):
    """check_nav_sequencing's plant with the visibility margin as a knob:
    a tag is seen when the whole 90 mm tag plus `margin` px is inside the
    1280x720 frame (the base class has 15 px built in)."""
    margin = 15.0

    def view(self, x, y, psi):
        lx, ly = x + CAM * math.cos(psi), y + CAM * math.sin(psi)
        dets = {}
        for tid, spec in self.tags.items():
            X, Y, hdg = spec
            dx, dy = X - lx, Y - ly
            tx = dx * math.cos(psi) + dy * math.sin(psi)
            ty = dx * math.sin(psi) - dy * math.cos(psi)
            if abs(tx) > 0.6 or abs(ty) > 0.4:
                continue
            cx = N.CX + tx * N.FX / N.Z; cy = N.CY + ty * N.FY / N.Z
            half = 0.045 * N.FX / N.Z + self.margin
            if cx + half > 1280 or cx - half < 0 or cy + half > 720 or cy - half < 0 or tx < -0.03:
                continue
            a = math.radians(math.degrees(N.wrap(psi - hdg)) + 90.0)
            c = np.array([[0, 0], [math.cos(a), math.sin(a)],
                          [math.cos(a) - math.sin(a), math.sin(a) + math.cos(a)],
                          [-math.sin(a), math.cos(a)]]) * (0.09 * N.FX / N.Z) + np.array([cx, cy])
            dets[tid] = {'x': tx, 'y': ty, 'z': N.Z, 'corners': c, 'center_x': cx, 'center_y': cy}
        return dets


def cfg_new(table=None):
    cfg = copy.deepcopy(N.CFG0)
    cfg['robot']['stop_offset_by_tag'] = dict(BY_TAG if table is None else table)
    return cfg


# Visibility margin of the dock scenarios. With the 3 mm tag plates the dock
# column leaves 11 px (4.5 mm) of frame beyond the tag (16 px with 1 mm
# plates) and the plant's reverse rests ~8 px past the column, so the dock is
# only reachable here when the detector needs <= 2 px of white beyond the tag.
# What the real detector needs there is V-11.
DOCK_MARGIN = 2.0


def make(pose, cfg=None, margin=15.0, map_path=NEW_MAP):
    CLK.t = 1000.0; LOG.clear()
    mm = MapManager(map_path)
    c = MobileController(cfg or cfg_new(), mm)
    c.stop_requested = False
    c.poses = []
    c.pose_pub = type('P', (), {'publish': lambda self, m: c.poses.append((m.id, m.x, m.y, m.theta))})()
    tags = {tid: (float(t['x']), float(t['y']), HDG[t.get('zone', 'A')])
            for tid, t in mm.tags.items() if t.get('view_tag') is None}
    Plant.margin = margin
    p = Plant(c, pose[0], pose[1], math.radians(pose[2]), tags)
    N.STEP_HOOK[0] = p.step
    c._last_tag_depth_m = N.Z
    return c, p


def settle(n=20):
    for _ in range(n):
        Rate(20).sleep()


def off(p, node):
    """(distance mm, heading error deg) of the plant's base from the design stop pose of `node`."""
    sx, sy, h = STOP[node]
    return (math.hypot(p.x - sx, p.y - sy) * 1000.0,
            math.degrees(N.wrap(p.psi - math.radians(h))))


def at(p, node, mm_tol=5.0, deg_tol=0.25):
    d, a = off(p, node)
    return d <= mm_tol and abs(a) <= deg_tol


def where(p, node):
    d, a = off(p, node)
    sx, sy, h = STOP[node]
    hx, hy = math.cos(math.radians(h)), math.sin(math.radians(h))
    fwd = (p.x - sx) * hx + (p.y - sy) * hy
    left = -(p.x - sx) * hy + (p.y - sy) * hx
    return (f'base {d:.1f} mm / {a:+.2f} deg from the stop pose of {node} '
            f'(along {fwd * 1000:+.1f}, left {left * 1000:+.1f})')


def spy(c, p, calls):
    N.spy(c, calls)
    real_pivot = c.execute_pivot

    def pivot(d, exit_tag_id=None):
        calls.append(('pivot_from', round(p.x, 4), round(p.y, 4)))
        return real_pivot(d, exit_tag_id=exit_tag_id)
    c.execute_pivot = pivot


def seq(calls):
    return [(x[0], x[1]) if x[0] != 'pp' else (x[0], x[1], x[2]) for x in calls if x[0] != 'pivot_from']


checks = []


def check(name, cond, detail=''):
    checks.append(bool(cond))
    print(('PASS ' if cond else 'FAIL ') + name + (f'  [{detail}]' if detail else ''))


def fore_of(c, tag):
    return c.detected_tags[tag]['x'] if tag in c.detected_tags else float('nan')


def main():
    # ================= 1. the rule itself =================
    old = StopColumns(N.CFG0['robot'])
    same = all(old.offset_px(d, t) == (0.0 if isinstance(t, int) and 500 <= t <= 599
                                       else (0.0 if d == 'forward' else 400.0))
               for t in list(range(90, 160)) + list(range(395, 420)) + list(range(495, 605)) + [None, 'x']
               for d in ('forward', 'backward'))
    check('1a with an EMPTY table every tag gets the old rule (500-series 0, forward 0, reverse +400)',
          not old.by_tag and same, str(old.by_tag))
    # Since 2026-12-29 the files the robot runs ARE the new layout.
    import yaml as _yaml
    ship = _yaml.safe_load(open(os.path.join(WS, 'config', 'robot.yaml')))
    ship_map = _yaml.safe_load(open(os.path.join(WS, 'config', 'map.yaml')))
    gen_map = _yaml.safe_load(open(NEW_MAP))
    check('1a2 robot.yaml as shipped: the table is the new layout\'s, dock_tag = home_tag = the dock node, '
          '3 mm plates (tag_thickness 0.003, height_m 0.300)',
          {int(k): float(v) for k, v in ship['robot']['stop_offset_by_tag'].items()}
          == {int(k): float(v) for k, v in BY_TAG.items()}
          and int(ship['navifra']['charging']['dock_tag']) == DOCK and int(ship['task_flow']['home_tag']) == DOCK
          and abs(float(ship['robot']['tag_thickness']) - 0.003) < 1e-9
          and abs(float(ship['robot_camera']['ground_plane']['front_cam']['height_m']) - 0.300) < 1e-9,
          str(ship['robot']['stop_offset_by_tag']))
    check('1a3 map.yaml as shipped = the generated new-layout map (tags and edges)',
          ship_map['tags'] == gen_map['tags'] and ship_map['edges'] == gen_map['edges'])
    new = StopColumns(cfg_new()['robot'])
    check('1b with the table: a listed tag gets its own column in both directions, ahead of the 500-series rule',
          new.offset_px('forward', 109) == new.offset_px('backward', 109) == BY_TAG[109]
          and new.offset_px('backward', 505) == new.offset_px('forward', 505) == BY_TAG[505]
          and new.offset_px('forward', DOCK) == BY_TAG[DOCK])
    check('1c ... and an unlisted tag is unchanged (108: 0 / +400)',
          new.offset_px('forward', 108) == 0.0 and new.offset_px('backward', 108) == 400.0
          and new.offset_px('backward', 599) == 0.0)
    t, prob = parse_by_tag({109: 248, 'abc': 3, 500: 'x', 501: 9999})
    check('1d bad table entries are dropped and named', t == {109: 248.0} and len(prob) == 3, str(prob))
    n2t, t2n, prob = view_nodes_from_tags({500: {'x': 1, 'y': 2}, 590: {'x': 1, 'y': 2, 'view_tag': 500},
                                           591: {'x': 9, 'y': 2, 'view_tag': 500},
                                           300: {'x': 1, 'y': 2, 'view_tag': 500},
                                           592: {'x': 1, 'y': 2, 'view_tag': 777}})
    check('1e stop-pose nodes: read from view_tag; a node off its tag\'s position or on a missing tag is refused, '
          'a printable id is flagged', n2t == {590: 500, 300: 500} and t2n == {500: [590, 300]} and len(prob) == 3,
          str(prob))
    check('1f overlay lines: tag 109 its own, tag 500 its own + the dock node, tag 108 none',
          overlay_lines(new, {500: [DOCK]}, 109) == [('109', float(BY_TAG[109]), 'tag')]
          and overlay_lines(new, {500: [DOCK]}, 500) == [('500', float(BY_TAG[500]), 'tag'),
                                                         ('%d (on 500)' % DOCK, float(BY_TAG[DOCK]), 'node')]
          and overlay_lines(new, {500: [DOCK]}, 108) == [] and overlay_lines(old, {}, 109) == [])

    # ================= 2. the new map + table, statically =================
    mm = MapManager(NEW_MAP)
    check('2a generated map is up to date with the layout draft, 53 printed tags + the dock node, 106 edges',
          open(NEW_MAP).read() == G.render(*G.build()) and len(mm.tags) == 54
          and sum(len(v) for v in mm.edges.values()) == 106)
    worst = 0.0
    for tid, (sx, sy, h) in STOP.items():
        info = mm.get_tag_info(tid)
        f = BY_TAG.get(tid, 0) / PXM
        hx, hy = math.cos(math.radians(h)), math.sin(math.radians(h))
        worst = max(worst, math.hypot(info['x'] - (CAM + f) * hx - sx, info['y'] - (CAM + f) * hy - sy))
    check('2b every node: tag position - (0.55 + its column) along its heading = the design stop pose (1 mm)',
          worst < 0.001, f'worst {worst * 1000:.2f} mm over {len(STOP)} nodes')
    c, p = make(STOP[100])
    worst, n_move, longest = 0.0, 0, (0.0, None)
    for a, lst in mm.edges.items():
        for e in lst:
            if e['type'] != 'move':
                continue
            b = e['to']
            ia, ib = mm.get_tag_info(a), mm.get_tag_info(b)
            c._store_detections({}, CLK.t)
            c._arrival_fore_m = BY_TAG.get(a, 0) / PXM if (a in BY_TAG or 'backward' not in e['direction']) else 0.0
            # the hop as it is driven: from the column the start node rests on
            # (its own, or the FWD column — a reverse arrival re-seats first
            # for a forward hop, and for a reverse hop the REV column is used)
            if a not in BY_TAG and 'backward' in e['direction']:
                c._arrival_fore_m = 400.0 / PXM
                start_pose_shift = 400.0 / PXM
            else:
                start_pose_shift = 0.0
            d = c._odom_distance_for_hop(math.hypot(ib['x'] - ia['x'], ib['y'] - ia['y']), e['direction'], a, b)
            want = math.hypot(STOP[b][0] - STOP[a][0], STOP[b][1] - STOP[a][1])
            if 'backward' in e['direction']:
                want += (0.0 if b in BY_TAG or 500 <= b <= 599 else 400.0 / PXM) - start_pose_shift
            worst = max(worst, abs(d - want)); n_move += 1
            if want > longest[0]:
                longest = (want, (a, b))
    check('2c every move edge: the odom distance planned from the tag positions and the columns = the distance '
          'between the design stop poses (2 mm)', worst < 0.002,
          f'worst {worst * 1000:.2f} mm over {n_move} edges; longest {longest[0]:.3f} m {longest[1]}')
    check('2d routes: dock -> 100 / 119 / 120 / 138 exist and start 590 -> 500',
          all((mm.find_path(DOCK, t) or [None, None])[:2] == [DOCK, 500] for t in (100, 119, 120, 138))
          and mm.find_path(138, DOCK)[-2:] == [500, DOCK])

    # ================= 3. the dock: one tag, two stop poses =================
    c, p = make(DOCK_POSE, margin=DOCK_MARGIN)
    settle(5)
    check('3a at the dock pose tag 500 rests on the dock column and the base "stands on" node 590',
          c.get_current_tag_id() == DOCK and abs(fore_of(c, 500) - DOCK_FORE) < 0.001 and DOCK in c.detected_tags,
          f'current {c.get_current_tag_id()} fore {fore_of(c, 500):.4f}')
    calls = []; spy(c, p, calls)
    ok = c.move_to_tag(DOCK)
    check('3b CHARGE from the dock (GOTO 590 while on it): nothing moves', ok and calls == []
          and any('Already at target' in l for l in LOG) and c.poses and c.poses[-1][0] == DOCK, str(calls))
    mx, my, th = c.poses[-1][1:]
    check('3c /robot_pose at the dock = the dock pose (manipulator frame x = -world y, y = -world x)',
          abs(-my - DOCK_POSE[0]) < 0.002 and abs(-mx - DOCK_POSE[1]) < 0.002 and abs(th) < 0.2,
          f'world ({-my:.4f}, {-mx:.4f}) theta {th:+.2f}')
    ok = c.move_to_tag(500)
    settle()
    check('3d dock -> zone B entry pose (GOTO 500): align(590) -> pp(500 forward, the dock hop) -> align(500), no re-seat',
          ok and seq(calls) == [('align', DOCK), ('pp', 500, 'forward'), ('align', 500)]
          and abs(calls[1][3] - DOCK_HOP) < 0.004, str(calls))
    check('3e ... base on the entry stop pose, tag 500 on its own column, now "standing on" 500',
          at(p, 500) and abs(fore_of(c, 500) - ENTRY_FORE) < 0.004 and c.get_current_tag_id() == 500,
          f'{where(p, 500)}; fore {fore_of(c, 500) * 1000:+.1f} mm')
    calls.clear()
    ok = c.move_to_tag(DOCK)
    settle()
    check('3f entry pose -> dock (GOTO 590): align(500) -> pp(590 backward, the dock hop) -> align(590)',
          ok and seq(calls) == [('align', 500), ('pp', DOCK, 'backward'), ('align', DOCK)]
          and abs(calls[1][3] - DOCK_HOP) < 0.004, str(calls))
    check('3g ... base on the dock pose within 5 mm / 0.25 deg, tag on the dock column',
          at(p, DOCK) and abs(fore_of(c, 500) - DOCK_FORE) < 0.004 and c.get_current_tag_id() == DOCK,
          f'{where(p, DOCK)}; fore {fore_of(c, 500) * 1000:+.1f} mm')
    # the tag leaves the view before the dock column (a detector that needs
    # more border than the frame leaves there): the reverse must not run on
    # (margin = 20 px more than the frame leaves beyond the tag at the dock column,
    # whatever that column is: 11 px at the designed 207 mm, 32 px at 198.7 mm)
    c, p = make(STOP[500], margin=1280.0 - (N.CX + BY_TAG[DOCK] + 0.045 * PXM) + 20.0)
    settle(5)
    ok = c.move_to_tag(DOCK)
    settle()
    back = STOP[500][0] - p.x
    check('3h tag lost before the dock column: the reverse stops within the overrun limit and the command FAILS',
          (not ok) and 0.15 < back < DOCK_HOP + c.view_node_overrun_m + 0.012
          and any('not in view' in l and 'overrun limit' in l for l in LOG), f'reversed {back * 1000:.0f} mm')
    # How much frame the dock leaves: at the dock column the tag's black border
    # ends 11 px (4.5 mm) inside the right edge of the 1280 px frame with the
    # 3 mm plates (16 px / 6.4 mm with 1 mm plates). The detector
    # needs some of that, and the reverse stop's scatter takes the rest: the
    # plant rolls 3 mm (8 px) past the column (its linear delay is 0.25 s
    # against the 0.08 s the stop lead is tuned to on the robot, where
    # arrivals rest within ~1 mm).
    room = 1280.0 - (N.CX + BY_TAG[DOCK] + 0.045 * PXM)
    lim, past = None, None
    for m in (0, 2, 4, 6, 8, 10, 12):
        c, p = make(STOP[500], margin=float(m))
        settle(5)
        if c.move_to_tag(DOCK) and at(p, DOCK):
            lim, past = m, (STOP[DOCK][0] - p.x) * PXM
    print(f'INFO dock: {room:.0f} px ({room / PXM * 1000:.1f} mm) of frame beyond the tag at the dock column; in the '
          f'plant the reverse rests {past:.0f} px past it and docking works while the detector needs <= {lim} px of '
          f'that. On the robot: V-11 (is tag 500 detected there at rest?)')
    check('3i the dock column leaves the whole tag inside the frame (>= 8 px) and the plant docks when the '
          'detector needs no more than 2 px of it', room >= 8 and lim is not None and lim >= 2,
          f'room {room:.1f} px, works up to {lim} px')

    # ================= 4. zone B from the dock and back =================
    c, p = make(DOCK_POSE, margin=DOCK_MARGIN)
    settle(5)
    calls = []; spy(c, p, calls)
    ok = c.move_to_tag(109)
    settle()
    pf = [x for x in calls if x[0] == 'pivot_from']
    check('4a GOTO 109 from the dock: 590 -> 500 -> pivot -> 504 -> reverse to 109, no re-seat anywhere',
          ok and seq(calls) == [('align', DOCK), ('pp', 500, 'forward'), ('align', 500), ('pivot', 'turn_ccw_90'),
                                ('align', 504), ('pp', 109, 'backward'), ('align', 109)], str(seq(calls)))
    check('4b ... the pivot turned about the zone B pivot position (5 mm)',
          len(pf) == 1 and math.hypot(pf[0][1] - STOP[500][0], pf[0][2] - STOP[500][1]) < 0.005, str(pf))
    check('4c ... base on the stop pose of 109 (tag 100 mm ahead of the lens), reverse arrival NOT re-seated',
          at(p, 109) and abs(fore_of(c, 109) - 0.100) < 0.004 and not any(l.startswith('[Reseat] tag') for l in LOG),
          f'{where(p, 109)}; fore {fore_of(c, 109) * 1000:+.1f} mm')
    mx, my, th = c.poses[-1][1:]
    check('4d /robot_pose at 109 = its design stop pose (3 mm)',
          c.poses[-1][0] == 109 and math.hypot(-my - STOP[109][0], -mx - STOP[109][1]) < 0.003 and abs(th - 90) < 0.25,
          f'world ({-my:.4f}, {-mx:.4f}) theta {th:+.2f}')
    la = [l for l in LOG if l.startswith('[LaunchAim]')]
    m_la = re.search(r'aim ([+-][0-9.]+) deg', la[0]) if la else None
    check('4d2 LAUNCH AIM (D-30: the zone B pivot and tag 504 are 35 mm west of the lane line): ONE launch aim on '
          '504 -> 109, +2..+3 deg (nose west, the base backs south-east onto the lane line), none on the dock hop',
          len(la) == 1 and '504 -> 109' in la[0] and m_la is not None and 2.0 < float(m_la.group(1)) < 3.0
          and 'map step +35.0 mm' in la[0], str(la))
    calls.clear(); LOG.clear()
    ok = c.move_to_tag(107)
    settle()
    check('4e GOTO 107 (two reverse hops over ordinary tags): REV column + the command-end re-seat as before',
          ok and seq(calls)[-2:] == [('pp', 107, 'forward'), ('align', 107)] and at(p, 107)
          and abs(fore_of(c, 107)) < 0.004, f'{seq(calls)}; {where(p, 107)}')
    check('4e2 ... and no launch aim between tags on one line (109 -> 108 -> 107)',
          not any(l.startswith('[LaunchAim]') for l in LOG), str([l for l in LOG if l.startswith('[LaunchAim]')]))
    calls.clear(); LOG.clear()
    ok = c.move_to_tag(DOCK)
    settle()
    s = seq(calls)
    pf = [x for x in calls if x[0] == 'pivot_from']
    check('4f GOTO 590 from 107: forward 108, 109 (its own column), 504, pivot, reverse onto the dock',
          ok and [x for x in s if x[0] in ('pp', 'pivot')] == [
              ('pp', 108, 'forward'), ('pp', 109, 'forward'), ('pp', 504, 'forward'), ('pivot', 'turn_cw_90'),
              ('pp', DOCK, 'backward')], str(s))
    check('4g ... forward arrival at 504 stopped on ITS column: the pivot began on the zone B exit stop pose (5 mm)',
          len(pf) == 1 and math.hypot(pf[0][1] - STOP[504][0], pf[0][2] - STOP[504][1]) < 0.005, str(pf))
    check('4h ... and the base is docked: on the dock pose within 8 mm / 0.25 deg (the pivot before it leaves '
          'the base on the zone B exit pose, 10 mm north of the corridor line — the map\'s own 3.03 vs 3.02)',
          at(p, DOCK, mm_tol=8.0) and c.get_current_tag_id() == DOCK, where(p, DOCK))

    la = [l for l in LOG if l.startswith('[LaunchAim]')]
    check('4h2 ... with ONE launch aim, on 109 -> 504 (the base goes 35 mm west on the way north)',
          len(la) == 1 and '109 -> 504' in la[0] and 'map step -35.0 mm' in la[0], str(la))
    # 109 as a VIA tag: the dock -> 107 in one command passes 504 -> 109 with the launch aim and goes on
    c, p = make(DOCK_POSE, margin=DOCK_MARGIN)
    settle(5)
    ok = c.move_to_tag(107)
    settle()
    check('4i GOTO 107 from the dock in one command (109 is a via tag after the launch aim): base on the stop pose '
          'of 107', ok and at(p, 107) and sum(l.startswith('[LaunchAim]') for l in LOG) == 1, where(p, 107))
    # control: without the launch aim the 35 mm step is beyond the arrival aim (0.12 m of view in reverse)
    cfg = cfg_new(); cfg['robot']['launch_aim'] = {'enabled': False}
    c, p = make(STOP[504], cfg=cfg)
    settle(5)
    ok = c.move_to_tag(109)
    settle()
    check('4j control: launch_aim off -> 504 -> 109 does NOT arrive (the capped arrival aim loses the tag)',
          (not ok) and not at(p, 109, mm_tol=20.0) and not any(l.startswith('[LaunchAim]') for l in LOG), where(p, 109))

    # ================= 5. zone C: the REV-distance exit tag (D-11) =================
    c, p = make(STOP[501])
    settle(5)
    check('5a at the zone C entry pose tag 501 rests 30 mm ahead of the lens (its column)',
          c.get_current_tag_id() == 501 and abs(fore_of(c, 501) - 0.030) < 0.001, f'{fore_of(c, 501):.4f}')
    calls = []; spy(c, p, calls)
    ok = c.move_to_tag(110)
    settle()
    check('5b GOTO 110: align(501) -> pivot -> align(505) -> pp(110 forward 0.77) -> align; 501 not re-seated '
          'before the pivot, 505 not re-seated before the forward hop',
          ok and seq(calls) == [('align', 501), ('pivot', 'turn_cw_90'), ('align', 505), ('pp', 110, 'forward'),
                                ('align', 110)] and abs([x for x in calls if x[0] == 'pp'][0][3] - 0.77) < 0.01,
          str(calls))
    check('5c ... base on the stop pose of 110', at(p, 110), where(p, 110))
    calls.clear(); LOG.clear()
    ok = c.move_to_tag(505)
    settle()
    check('5d GOTO 505 (reverse arrival, command ends there): stops on its column, NO forward re-seat',
          ok and seq(calls) == [('align', 110), ('pp', 505, 'backward'), ('align', 505)]
          and not any(l.startswith('[Reseat] tag') for l in LOG), str(seq(calls)))
    check('5e ... base on the zone C pivot position, tag 505 162 mm ahead of the lens',
          at(p, 505) and abs(fore_of(c, 505) - 0.162) < 0.004,
          f'{where(p, 505)}; fore {fore_of(c, 505) * 1000:+.1f} mm')
    calls.clear(); LOG.clear()
    ok = c.move_to_tag(501)
    settle()
    check('5f GOTO 501: align(505) -> pivot (505 already on its column) -> align(501)',
          ok and seq(calls) == [('align', 505), ('pivot', 'turn_ccw_90'), ('align', 501)]
          and any('pivot tag 505' in l and 'on the column, pivoting' in l for l in LOG), str(seq(calls)))
    check('5g ... base on the zone C entry pose, tag 501 30 mm ahead of the lens',
          at(p, 501) and abs(fore_of(c, 501) - 0.030) < 0.005,
          f'{where(p, 501)}; fore {fore_of(c, 501) * 1000:+.1f} mm')
    # the same exit tag WITHOUT its entry in the table: the old rules park the base 162 mm off
    c, p = make(STOP[110], cfg=cfg_new({k: v for k, v in BY_TAG.items() if k != 505}))
    settle(5)
    ok = c.move_to_tag(505)
    settle()
    d, _a = off(p, 505)
    check('5h control: without 505 in the table the same command ends ~162 mm from the pivot position',
          ok and 150 < d < 175, f'{d:.0f} mm')

    # ================= 6. corridor (0.67 - 0.94 m hops) and zone D (1.29 m hop) =================
    c, p = make(STOP[500])
    settle(5)
    calls = []; spy(c, p, calls)
    ok = c.move_to_tag(501)
    settle()
    check('6a GOTO 501 from 500 along the corridor (400, 401, 402 on the way): base on the zone C entry pose',
          ok and at(p, 501) and abs(fore_of(c, 501) - 0.030) < 0.004,
          f'{where(p, 501)}; fore {fore_of(c, 501) * 1000:+.1f} mm; hops '
          f'{[x[3] for x in calls if x[0] == "pp"]}')
    calls.clear()
    ok = c.move_to_tag(500)
    settle()
    check('6b GOTO 500 back in reverse: base on the zone B entry pose, tag 500 on its own column',
          ok and at(p, 500) and abs(fore_of(c, 500) - ENTRY_FORE) < 0.004 and c.get_current_tag_id() == 500,
          f'{where(p, 500)}; fore {fore_of(c, 500) * 1000:+.1f} mm')
    c, p = make(STOP[502])
    settle(5)
    calls = []; spy(c, p, calls)
    ok = c.move_to_tag(128)
    settle()
    hop = [x for x in calls if x[0] == 'pp']
    check('6c zone D: 502 -> pivot -> 506 -> reverse 1.43 m (1.27 + the REV column) to 128, re-seated at the end',
          ok and hop and hop[0][1:3] == (128, 'backward') and abs(hop[0][3] - (1.27 + 400 / PXM)) < 0.03
          and hop[-1][1:3] == (128, 'forward') and at(p, 128), f'{[x[1:] for x in hop]}; {where(p, 128)}')

    # ================= 7. forward FINAL arrival at 109, and zone E =================
    c, p = make(STOP[107])
    settle(5)
    calls = []; spy(c, p, calls)
    ok = c.move_to_tag(109)
    settle()
    check('7a GOTO 109 from 107 (forward, 109 is the last tag): stops on its own column, base on its stop pose',
          ok and seq(calls) == [('align', 107), ('pp', 108, 'forward'), ('pp', 109, 'forward'), ('align', 109)]
          and at(p, 109) and abs(fore_of(c, 109) - 0.100) < 0.005,
          f'{where(p, 109)}; fore {fore_of(c, 109) * 1000:+.1f} mm')
    c, p = make(STOP[503])
    settle(5)
    calls = []; spy(c, p, calls)
    ok = c.move_to_tag(129)
    settle()
    check('7b zone E: 503 -> pivot -> 507 (its own column) -> 129 forward, no re-seat',
          ok and seq(calls) == [('align', 503), ('pivot', 'turn_cw_90'), ('align', 507), ('pp', 129, 'forward'),
                                ('align', 129)] and at(p, 129), where(p, 129))
    ok = c.move_to_tag(503)
    settle()
    check('7c ... and back: reverse onto 507, pivot, base on the zone E entry pose with 503 30 mm ahead of the lens',
          ok and at(p, 503) and abs(fore_of(c, 503) - 0.030) < 0.005,
          f'{where(p, 503)}; fore {fore_of(c, 503) * 1000:+.1f} mm')

    n = sum(1 for x in checks if not x)
    print(f'\n{len(checks) - n}/{len(checks)} checks passed')
    return 1 if n else 0


if __name__ == '__main__':
    sys.exit(main())

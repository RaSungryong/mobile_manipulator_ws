#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Tag layout revision: the DECIDED layout (D-10 ... D-12, wheel clearance D-18, renumbering D-19) as data and
as three figures.  53 tags: no dock tag, no tag at the north end of zone D, numbers without gaps.

Writes next to this file:
  07_new_layout_tags.csv        every tag of the new layout (position, stop pose, arm base, seam clearance)
  07_map_new_layout_draft.yaml  tags + edges in map.yaml's format (a DRAFT - nothing reads it)
  08_layout_current.png         the layout in map.yaml today
  08_layout_new.png             the decided layout
  08_layout_compare.png         both on one plan

Needs only PyYAML, numpy and Pillow (no ROS).  Run:  python3 make_layout_figures.py
World frame: origin = centre of plate 1, +x east, +y north, metres.
The floor constants are the ones of make_layout_candidates.py (05_reference_facts_kr.md).
"""
import csv, math, os
import yaml
from PIL import Image, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.path.abspath(os.path.join(HERE, '..', '..', '..'))
# the OLD layout ("current" in the figures): map.yaml itself is the new layout since 2026-12-29
MAP = os.path.join(WS, 'src', 'apriltag_nav', 'config', 'map_layout_before_20261229.yaml')

# ---- floor (drawing sheet 001; y seams measured in front_cam photos, x seams PREDICTED) ----
MODULE_L = 1.4875
SEAM_TOP = 2.497
SEAMS_Y = [SEAM_TOP - MODULE_L * k for k in range(4)]            # 2.497, 1.0095, -0.478, -1.9655
STRIP_END_Y = SEAM_TOP - 4 * MODULE_L                             # -3.453
TOP_STRIP_Y = (SEAM_TOP, SEAM_TOP + 1.250)
# side strips, x extent. User, 2026-12-24: the west and east strips touch their plate; the middle strip stands off
# 30 mm in all (plate centres 3.900 m apart), split 15 + 15 until measured (O-27).  The drawing had 10 mm everywhere.
STRIPS = {'B': (-2.500, -1.250), 'M': (1.265, 2.635), 'E': (5.150, 6.400)}
# MEASURED by the user 2026-12-29 (D-29): the west edge of the top strip's first plate is 195 mm west of the B strip's
# west edge, and that plate's east edge about 165 mm east of the B strip's east edge (195 + 1250 + 165 = 1610, the
# drawing's plate length). So the strip lies 15 mm east of the drawing's -2.71 ... 6.40, not the 30 mm of D-22.
# The first seam (-1.085) is measured; the other four are that plus the drawing's 1500 mm pitch.
TOP_X = (-2.695, 6.415)
SEAMS_X_TOP = [TOP_X[0] + 1.610 + 1.500 * k for k in range(5)]   # -1.085, 0.415, 1.915, 3.415, 4.915
# which y seams were SEEN in a photo, per strip (05): the rest are the drawing's pitch
SEEN = {'B': (True, True, True, False), 'M': (False, True, False, True), 'E': (False, False, False, False)}
CLEAR = 0.150
TAG_PLATE = 0.160                 # physical tag plate, square (D-16)
MM_PER_PX = 0.405                 # front_cam, tag plane

CAM = 0.55
REV_COLUMN_M = 0.162              # +400 px: the tag rests this far ahead of the lens (D-11: 506, 508)
# D-21: lanes D / E 10 mm east of the current map (2.18 / 5.60) - plate 2's centre is 3.900 (measured), not the
# design 3.89, and each lane is now 1.71 m from its plate's centre, as B / C are.  Their pivot positions move too.
LANE = {'B': -1.71, 'C': 1.71, 'D': 2.19, 'E': 5.61}
HEAD = {'B': +1, 'D': +1, 'C': -1, 'E': -1}                      # +1 faces north
LANE_A_Y = 3.02
PLATES = {1: 0.0, 2: 3.90}
ARM_SIDE = 0.100                  # design mount: arm base 0.10 m to the robot's right (toward the plate)

# ---- the decided layout (D-10) -------------------------------------------------------------
STOPS = [-2.25, -1.75, -1.25, -0.75, -0.25, 0.25, 0.75, 1.25, 1.75, 2.25]
# D-18: no stop at the north end of zone D (no plate position there is clear of the zone C pivot's casters).
ZONE_STOPS = {'B': STOPS, 'C': STOPS[::-1], 'D': STOPS[:-1], 'E': STOPS[::-1]}     # in id order
FIRST = {'B': 100, 'C': 110, 'D': 120, 'E': 129}                                 # D-19: no gaps
# D-18 (wheel clearance): tags that sit further ahead of the lens than 0.55 m at their stop pose, so that the
# stop pose stays where it was.  'fore' = extra distance (m) = the per-tag stop column.
NORTH_END_B_FORE = 0.100          # B north end tag: under the body at the zone B pivot
PIVOT_FORE = 0.030                # entry tags and the B / D exit tags: 30 mm further from their pivot centre
DOCK_POSE = (-1.9137, 3.02)        # reached by reversing 0.202 m from tag 500's entry stop pose
# D-20: tag 500 is BOTH the zone B entry tag and the dock tag, so it must be whole in front_cam's view at the dock
# (lens at x -1.362; a 90 mm tag is whole up to about 214 mm ahead).  5 mm instead of 30: 207 mm ahead at the dock.
TAG500_FORE = PIVOT_FORE             # 2026-12-29 (D-30, user): tag 500 stops and pivots on the same +30 mm line as the
#                                      other entry tags (0.005 by D-20, 0.010 by D-28 / D-29).  Its plate lies with its
#                                      east edge ON the measured seam (x -1.085), i.e. the tag at -1.165; the charger is
#                                      where the tag reads 198.7 mm.
CROSS = {'B': (0, 1, 2), 'D': (0, 1, 2), 'C': (5, 4, 3), 'E': (5, 4, 3)}      # cross tag at y -1.2 / 0 / +1.2
EXIT = {'B': 504, 'C': 505, 'D': 506, 'E': 507}
OLD_ID = {500: 501, 501: 502, 502: 503, 503: 504, 504: 505, 505: 506, 506: 507, 507: 508}   # new -> id before D-19
# entry tag -> its stop x (pivot position). 500: -1.745 since 2026-12-29 (D-30) = tag -1.165 - 0.55 - 30 mm: the
# zone B pivot is 35 mm WEST of the lane line (-1.71).  The seam stops tag 500's plate going further east, a caster
# runs over the plate when the pivot is on the lane line (12.7 mm from its centre line), and the user chose to move
# the pivot - so the B exit tag 504 sits on the pivot's x too (EXIT_X), 35 mm west of the lane tags.
ENTRY = {500: -1.745, 501: 1.71, 502: 2.22, 503: 5.61}
EXIT_X = {504: ENTRY[500]}                                       # exit tags that are NOT on their lane's x
EXIT_STOP_Y = {504: 3.03, 506: 3.04}                             # B / D exit tags: stop y as in map.yaml today
PENDING = {500: 'V-01'}                                          # status 'pending' kept for the table; its seam is MEASURED now (D-29)
# zone A corridor (D-12, 'W3'): three tags per span, numbered from 400.  PROVISIONAL x: the top-strip
# seams are predicted, the final x is fixed after they are measured (V-01).
CORRIDOR = {400: -0.22, 401: 0.67, 402: 1.59, 403: 3.67, 404: 4.59, 405: 5.50}   # D-18: 402 / 405 under the body at a pivot
CHAIN_A = [500, 400, 401, 402, 501, 502, 403, 404, 405, 503]   # west -> east = forward


def strip_of(x):
    for k, (a, b) in STRIPS.items():
        if a <= x <= b:
            return k
    return None


def seam_clear(x, y):
    """Distance (m) from a tag centre to the nearest top-plate seam, and whether that seam is predicted."""
    if y >= SEAM_TOP:                                   # on the top strip
        d = [(abs(x - s), True) for s in SEAMS_X_TOP] + [(abs(y - SEAM_TOP), False)]
    else:
        d = [(abs(y - s), False) for s in SEAMS_Y]
    return min(d)


def stop_of(tag):
    z = tag['zone']
    if z in HEAD:
        return tag['x'], tag['y'] - HEAD[z] * (CAM + tag.get('fore', 0.0)), 90.0 * HEAD[z]
    return tag['x'] - CAM - tag.get('fore', 0.0), tag['y'], 0.0


def arm_base_of(tag):
    sx, sy, h = stop_of(tag)
    r = math.radians(h - 90.0)                           # robot's right
    return sx + ARM_SIDE * math.cos(r), sy + ARM_SIDE * math.sin(r)


def load_current():
    with open(MAP, encoding='utf-8') as f:
        m = yaml.safe_load(f)
    tags = {int(k): dict(v, id=int(k)) for k, v in m['tags'].items()}
    return tags, m['edges']


def role_of(t):
    """Where the label goes: 'exitN' (B / D exit, north of the corridor), 'exitS' (C / E exit), 'dock' or None."""
    if 'role' in t:
        return t['role']
    return {505: 'exitN', 507: 'exitN', 506: 'exitS', 508: 'exitS', 500: 'dock'}.get(t['id'])


def new_layout(cur):
    tags = {}
    for z in 'BCDE':
        for k, s in enumerate(ZONE_STOPS[z]):
            i = FIRST[z] + k
            g = min((-1.2, 0.0, 1.2), key=lambda v: abs(v - s))
            fore = NORTH_END_B_FORE if (z == 'B' and s == STOPS[-1]) else 0.0
            tags[i] = dict(id=i, x=LANE[z], y=round(s + HEAD[z] * (CAM + fore), 4), type='WORK', zone=z, fore=fore,
                           cross=CROSS[z][(-1.2, 0.0, 1.2).index(g)], status='new', role=None)
    for i, x in CORRIDOR.items():
        tags[i] = dict(id=i, x=x, y=LANE_A_Y, type='MOVE', zone='A', status='new', role=None)
    for i, old in OLD_ID.items():
        t = cur[old]
        n = dict(t, id=i, old_id=old, status='moved', role=None)
        if i in ENTRY:                                   # D-18: 30 mm further east, stop pose kept
            f = TAG500_FORE if i == 500 else PIVOT_FORE
            n.update(x=round(ENTRY[i] + CAM + f, 4), y=LANE_A_Y, fore=f)
            if i == 500:
                n['role'] = 'dock'
        elif i in EXIT_STOP_Y:                           # B / D exit: 30 mm further north, stop pose kept
            n.update(x=EXIT_X.get(i, LANE[t['zone']]), y=round(EXIT_STOP_Y[i] + CAM + PIVOT_FORE, 4), fore=PIVOT_FORE,
                     role='exitN')
        else:                                            # C / E exit (D-11): +400 px column both ways
            n.update(x=LANE[t['zone']], y=round(LANE_A_Y - CAM - REV_COLUMN_M, 4), fore=REV_COLUMN_M, role='exitS')
        if i in PENDING:
            n['status'] = 'pending'
        tags[i] = n
    return tags


def new_edges(cur_edges, tags):
    new_id = {v: k for k, v in OLD_ID.items()}
    edges = [dict(e, **{'from': new_id[e['from']], 'to': new_id[e['to']]})
             for e in cur_edges if e['type'] == 'pivot']             # the eight pivots, renumbered
    def pair(a, b, a_to_b):
        other = 'backward' if a_to_b == 'forward' else 'forward'
        edges.append({'from': a, 'to': b, 'direction': a_to_b, 'type': 'move'})
        edges.append({'from': b, 'to': a, 'direction': other, 'type': 'move'})
    for a, b in zip(CHAIN_A, CHAIN_A[1:]):
        pair(a, b, 'forward')
    for z in 'BCDE':
        ids = [FIRST[z] + k for k in range(len(ZONE_STOPS[z]))]
        for a, b in zip(ids, ids[1:]):
            pair(a, b, 'forward')                        # ids ascend along the heading in every zone
        if HEAD[z] > 0:
            pair(EXIT[z], ids[-1], 'backward')           # B / D: the exit tag is north of the lane
        else:
            pair(EXIT[z], ids[0], 'forward')             # C / E: the lane starts south of the exit tag
    return edges


def write_csv(tags):
    cols = ['id', 'zone', 'type', 'status', 'tag_x_m', 'tag_y_m', 'stop_x_m', 'stop_y_m', 'heading_deg',
            'arm_base_x_m', 'arm_base_y_m', 'stop_offset_px', 'seam_clear_mm', 'seam_predicted', 'cross_tag', 'old_id', 'note']
    note = {'new': 'new position (design value; x / y / yaw to be measured after laying)',
            'pending': 'D-20 / D-29 / D-30: entry tag of zone B AND dock tag; plate east edge ON the measured seam x -1.085; '
                       'entry column 30 mm like the other entry tags (stop and pivot 35 mm west of the lane line); at the '
                       'dock pose (-1.914, 3.02) it is 198.7 mm ahead of the lens (measured)'}
    def why(t):
        if t['type'] == 'MOVE':
            return 'D-12 / D-18: PROVISIONAL x (top-strip seams are predicted; final x after V-01)'
        if t['status'] in note:
            return note[t['status']] if (t.get('fore', 0) == 0 or t['status'] == 'pending') else \
                'D-18: tag 100 mm further north (under the body at the zone B pivot), stop pose kept (per-tag stop column)'
        if t['role'] == 'exitS':
            return 'D-11: tag 162 mm south, stops on the +400 px column both ways; pivot position unchanged'
        return 'D-18: tag 30 mm further from its pivot centre, stop pose kept (per-tag stop column)'
    with open(os.path.join(HERE, '07_new_layout_tags.csv'), 'w', newline='', encoding='utf-8') as f:
        w = csv.writer(f); w.writerow(cols)
        for i in sorted(tags):
            t = tags[i]; sx, sy, h = stop_of(t); c, pred = seam_clear(t['x'], t['y'])
            ab = arm_base_of(t) if t['type'] == 'WORK' else ('', '')
            w.writerow([i, t['zone'], t['type'], t['status'], '%.4f' % t['x'], '%.4f' % t['y'], '%.4f' % sx,
                        '%.4f' % sy, '%.0f' % h, ab[0] if ab[0] == '' else '%.4f' % ab[0],
                        ab[1] if ab[1] == '' else '%.4f' % ab[1], '%.0f' % (t.get('fore', 0.0) * 1000 / MM_PER_PX),
                        '%.0f' % (c * 1000), int(pred), t.get('cross', ''), t.get('old_id', ''), why(t)])


def write_map_draft(tags, edges):
    L = ['# DRAFT of map.yaml for the tag layout decided 2026-12-15 ... 12-22 (docs/discussions/tag_layout_revision,',
         '# D-10 ... D-12, D-18, D-19). Generated by make_layout_figures.py. NOTHING READS THIS FILE.',
         '# - 53 tags, numbers without gaps: scan B 100-109, C 110-119, D 120-128, E 129-138; corridor 400-405;',
         '#   entry tags 500-503 (501-504 before D-19); exit tags 504 (B) 505 (C) 506 (D) 507 (E) (505-508 before).',
         '# - WORK tags are DESIGN positions; no calibrated x / y / yaw yet.',
         '# - stop_fore_m: the tag rests this far AHEAD of the 0.55 m lens position at its stop pose - it needs the',
         '#   per-tag stop column in mobile_controller before this map can be driven (07_apply_plan_kr.md step 2).',
         '# - tag 500 is the zone B entry tag AND the dock tag (D-20): the dock pose is (%.3f, %.2f), where the tag' % DOCK_POSE,
         '#   rests 198.7 mm ahead of the lens (497 px, measured). One tag, two stop poses (node 590).',
         '# - the zone B pivot (tags 500 / 504) is 35 mm WEST of the lane line (D-30): tag 504 x %.3f, lane tags -1.710.' % ENTRY[500],
         '# - corridor tags 400-405 and tag 500: PROVISIONAL x until the top-strip seams are measured (V-01).',
         '# Frame: origin = centre of plate 1, +x east, +y north, metres. Tag positions, not stop poses.',
         'tags:']
    for i in sorted(tags):
        t = tags[i]
        L.append('  %d:' % i)
        L.append('    x: %s' % ('%.4f' % t['x']).rstrip('0').rstrip('.'))
        L.append('    y: %s' % ('%.4f' % t['y']).rstrip('0').rstrip('.'))
        L.append('    type: %s' % t['type'])
        L.append('    zone: %s' % t['zone'])
        if t.get('fore'):
            L.append('    stop_fore_m: %.3f' % t['fore'])
    L.append('edges:')
    for e in edges:
        L.append('  - {from: %d, to: %d, direction: %s, type: %s}' % (e['from'], e['to'], e['direction'], e['type']))
    with open(os.path.join(HERE, '07_map_new_layout_draft.yaml'), 'w', encoding='utf-8') as f:
        f.write('\n'.join(L) + '\n')


# ---- drawing ---------------------------------------------------------------------------------
SS = 2                                    # supersampling
PPM = 300 * SS                            # px per metre
X0, X1, Y0, Y1 = -2.95, 6.85, -3.80, 4.00
ML, MT, MR, MB = 120 * SS, 330 * SS, 40 * SS, 110 * SS
W = ML + int((X1 - X0) * PPM) + MR
H = MT + int((Y1 - Y0) * PPM) + MB

INK, INK2 = (25, 25, 25), (102, 102, 102)
SURF, FLOOR, PLATE = (255, 255, 255), (239, 239, 239), (249, 249, 249)
HAIR, AXIS = (214, 214, 214), (150, 150, 150)
C_CUR, C_NEW, C_SAME = (244, 114, 48), (37, 125, 224), (110, 110, 110)     # palette slots 2, 1; neutral
C_CRIT, C_WARN = (220, 60, 61), (251, 179, 21)
BAND = (247, 222, 220)                    # seam +-150 mm
FONT = '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
FONTB = '/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc'


def font(px, bold=False):
    return ImageFont.truetype(FONTB if bold else FONT, int(px * SS), index=1)


def P(x, y):
    return ML + (x - X0) * PPM, MT + (Y1 - y) * PPM


def dashed(d, a, b, fill, width, dash=14 * SS, gap=10 * SS):
    (x0, y0), (x1, y1) = a, b
    n = math.hypot(x1 - x0, y1 - y0)
    if n < 1:
        return
    ux, uy = (x1 - x0) / n, (y1 - y0) / n
    s = 0.0
    while s < n:
        e = min(s + dash, n)
        d.line([(x0 + ux * s, y0 + uy * s), (x0 + ux * e, y0 + uy * e)], fill=fill, width=width)
        s = e + gap


def rect(d, x0, y0, x1, y1, **kw):
    a, b = P(min(x0, x1), max(y0, y1)), P(max(x0, x1), min(y0, y1))
    d.rectangle([a, b], **kw)


def text(d, xy, s, f, fill=INK, anchor='lm'):
    if hasattr(d, 'textsize'):
        w, h = d.textsize(s, font=f)
    else:                                                # Pillow >= 10
        b = d.textbbox((0, 0), s, font=f); w, h = b[2] - b[0], b[3]
    x, y = xy
    if anchor[0] == 'm': x -= w / 2
    if anchor[0] == 'r': x -= w
    if anchor[1] == 'm': y -= h / 2 + 2 * SS
    if anchor[1] == 'b': y -= h
    d.text((x, y), s, font=f, fill=fill)
    return w


def floor(d):
    rect(d, TOP_X[0], TOP_STRIP_Y[0], TOP_X[1], TOP_STRIP_Y[1], fill=FLOOR)
    for a, b in STRIPS.values():
        rect(d, a, STRIP_END_Y, b, SEAM_TOP, fill=FLOOR)
    # seam bands, then seam lines
    for k, (a, b) in STRIPS.items():
        for s in SEAMS_Y:
            rect(d, a, s - CLEAR, b, s + CLEAR, fill=BAND)
    for s in SEAMS_X_TOP:
        rect(d, s - CLEAR, TOP_STRIP_Y[0] + CLEAR, s + CLEAR, TOP_STRIP_Y[1], fill=BAND)
    rect(d, TOP_X[0], SEAM_TOP, TOP_X[1], SEAM_TOP + CLEAR, fill=BAND)
    for k, (a, b) in STRIPS.items():
        for s, seen in zip(SEAMS_Y, SEEN[k]):
            if seen:
                d.line([P(a, s), P(b, s)], fill=INK, width=2 * SS)
            else:
                dashed(d, P(a, s), P(b, s), INK, 2 * SS)
    for (a, b) in ((TOP_X[0], STRIPS['B'][0]), (STRIPS['B'][1], STRIPS['M'][0]), (STRIPS['M'][1], STRIPS['E'][0])):
        d.line([P(a, SEAM_TOP), P(b, SEAM_TOP)], fill=AXIS, width=1 * SS)          # strip edge over a plate opening
    for s in SEAMS_X_TOP:
        dashed(d, P(s, TOP_STRIP_Y[0]), P(s, TOP_STRIP_Y[1]), INK, 2 * SS)
    # plates
    f = font(26)
    for n, cx in PLATES.items():
        rect(d, cx - 1.25, -2.5, cx + 1.25, 2.5, fill=PLATE, outline=AXIS, width=2 * SS)
        for gx in (-0.6, -0.3, 0.0, 0.3, 0.6):
            d.line([P(cx + gx, 2.5), P(cx + gx, -2.5)], fill=HAIR, width=1 * SS)
        for gy in (-1.2, 0.0, 1.2):
            d.line([P(cx - 1.25, gy), P(cx + 1.25, gy)], fill=HAIR, width=1 * SS)
        text(d, P(cx, -2.25), '정반 %d' % n, f, INK2, 'mm')
    # lanes
    for z, x in LANE.items():
        d.line([P(x, -3.15), P(x, 3.02 if HEAD[z] < 0 else 3.6)], fill=AXIS, width=1 * SS)
        text(d, P(x, -3.42), 'zone %s' % z, font(24, True), INK, 'mm')
        text(d, P(x, -3.62), '로봇이 %s쪽을 봄' % ('북' if HEAD[z] > 0 else '남'), font(18), INK2, 'mm')
    d.line([P(-1.95, LANE_A_Y), P(6.2, LANE_A_Y)], fill=AXIS, width=1 * SS)
    text(d, P(-2.62, LANE_A_Y + 0.52), 'zone A (통로)', font(24, True), INK, 'lm')
    for x in LANE.values():                                # pivot positions (base centre)
        (px, py), r = P(x, LANE_A_Y), 9 * SS
        d.line([(px - r, py), (px + r, py)], fill=INK, width=2 * SS)
        d.line([(px, py - r), (px, py + r)], fill=INK, width=2 * SS)
    # frame ticks
    f = font(18)
    xa, ya = P(X0, Y0)
    for i in range(int(math.ceil(X0)), int(X1) + 1):
        x, y = P(i, Y0)
        d.line([(x, y), (x, y + 8 * SS)], fill=AXIS, width=1 * SS); text(d, (x, y + 24 * SS), '%d' % i, f, INK2, 'mm')
    for i in range(int(math.ceil(Y0)), int(Y1) + 1):
        x, y = P(X0, i)
        d.line([(x - 8 * SS, y), (x, y)], fill=AXIS, width=1 * SS); text(d, (x - 14 * SS, y), '%d' % i, f, INK2, 'rm')
    text(d, (P(X1, Y0)[0], ya + 58 * SS), 'x [m] →  동', f, INK2, 'rm')
    text(d, (ML - 96 * SS, MT - 18 * SS), 'y [m] ↑ 북', f, INK2, 'lm')


def tag_mark(d, t, colour, filled, ring=None):
    (px, py), h = P(t['x'], t['y']), TAG_PLATE * PPM / 2
    box = [px - h, py - h, px + h, py + h]
    if filled:
        d.rectangle([box[0] - 2 * SS, box[1] - 2 * SS, box[2] + 2 * SS, box[3] + 2 * SS], fill=SURF)   # surface ring
        d.rectangle(box, fill=colour)
    else:
        d.rectangle(box, fill=SURF, outline=colour, width=4 * SS)
    if ring:
        r = h * 1.9
        d.ellipse([px - r, py - r, px + r, py + r], outline=ring, width=4 * SS)


def tag_label(d, t, f, fill, plate_side=False, ring=False, both=False):
    (px, py), g = P(t['x'], t['y']), TAG_PLATE * PPM / 2 + 9 * SS
    if ring:
        g = TAG_PLATE * PPM / 2 * 1.9 + 7 * SS
    z = t['zone']
    if z in HEAD and t['type'] == 'WORK':
        west = (z in 'BD') != plate_side                 # B / D: the plate is to the east
        text(d, (px - g, py) if west else (px + g, py), str(t['id']), f, fill, 'rm' if west else 'lm')
    elif role_of(t) == 'exitN':
        text(d, (px - g, py), str(t['id']), f, fill, 'rm')
    elif role_of(t) == 'exitS' and not both:
        text(d, (px, py - g - 12 * SS), str(t['id']), f, fill, 'mm')
    elif role_of(t) == 'exitS':
        east = not plate_side
        text(d, (px + g, py) if east else (px - g, py), str(t['id']), f, fill, 'lm' if east else 'rm')
    elif both and t['type'] == 'MOVE' and not plate_side:
        text(d, (px, py + g + 12 * SS), str(t['id']), f, fill, 'mm')      # current corridor tag: label below
    else:
        text(d, (px, py - g - 12 * SS), str(t['id']), f, fill, 'mm')
        if role_of(t) == 'dock':
            text(d, (px, py + g + 14 * SS), '도크', font(17), INK2, 'mm')


def tint(c, k=0.55):
    return tuple(int(v + (255 - v) * k) for v in c)


def base_leader(d, t, colour):
    """Thin line from a tag to the arm base position of the stop at that tag."""
    x, y = arm_base_of(t)
    d.line([P(t['x'], t['y']), P(x, y)], fill=tint(colour), width=2 * SS)


def base_mark(d, t, colour, filled):
    x, y = arm_base_of(t)
    (px, py), r = P(x, y), 8 * SS
    if filled:
        d.ellipse([px - r, py - r, px + r, py + r], fill=colour)
    else:
        d.ellipse([px - r, py - r, px + r, py + r], fill=SURF, outline=colour, width=3 * SS)
    east = t['zone'] in 'BD'
    text(d, (px + 14 * SS, py) if east else (px - 14 * SS, py), str(t['id']), font(15), INK2, 'lm' if east else 'rm')


def legend(d, title, sub, items, notes):
    text(d, (40 * SS, 44 * SS), title, font(40, True), INK, 'lm')
    text(d, (40 * SS, 98 * SS), sub, font(22), INK2, 'lm')
    x, y, f = 40 * SS, 158 * SS, font(21)
    for kind, colour, label in items:
        if x > W - 900 * SS:
            x, y = 40 * SS, y + 44 * SS
        s = 13 * SS
        if kind == 'sq':
            d.rectangle([x, y - s, x + 2 * s, y + s], fill=colour)
        elif kind == 'sqo':
            d.rectangle([x, y - s, x + 2 * s, y + s], fill=SURF, outline=colour, width=4 * SS)
        elif kind == 'dot':
            d.ellipse([x + s - 8 * SS, y - 8 * SS, x + s + 8 * SS, y + 8 * SS], fill=colour)
        elif kind == 'doto':
            d.ellipse([x + s - 8 * SS, y - 8 * SS, x + s + 8 * SS, y + 8 * SS], fill=SURF, outline=colour, width=3 * SS)
        elif kind == 'ring':
            d.ellipse([x, y - s, x + 2 * s, y + s], outline=colour, width=4 * SS)
        elif kind == 'band':
            d.rectangle([x, y - s, x + 2 * s, y + s], fill=BAND); d.line([(x, y), (x + 2 * s, y)], fill=INK, width=2 * SS)
        elif kind == 'dash':
            dashed(d, (x, y), (x + 2 * s, y), INK, 2 * SS, 7 * SS, 5 * SS)
        elif kind == 'plus':
            d.line([(x + 4 * SS, y), (x + 2 * s - 4 * SS, y)], fill=INK, width=2 * SS)
            d.line([(x + s, y - 9 * SS), (x + s, y + 9 * SS)], fill=INK, width=2 * SS)
        x += 2 * s + 10 * SS
        x += text(d, (x, y), label, f, INK, 'lm') + 34 * SS
    y += 50 * SS
    for n in notes:
        text(d, (40 * SS, y), n, font(18), INK2, 'lm'); y += 30 * SS


def ring_for(t):
    c, pred = seam_clear(t['x'], t['y'])
    if c >= CLEAR:
        return None
    return C_WARN if pred else C_CRIT


def figure(name, title, sub, cur=None, new=None):
    img = Image.new('RGB', (W, H), SURF)
    d = ImageDraw.Draw(img)
    floor(d)
    both = cur is not None and new is not None
    f_id, f_small = font(21, True), font(17)
    n_ring = 0
    if not both:
        lay, col = (cur, C_CUR) if cur is not None else (new, C_NEW)
        for t in lay.values():
            if t['type'] == 'WORK':
                base_leader(d, t, col)
    if cur is not None:
        for i in sorted(cur):
            t = cur[i]
            changes = both or t['type'] in ('WORK', 'MOVE') or i in (506, 508)
            if both and not changes:
                continue
            ring = None if both else ring_for(t)
            n_ring += ring is not None
            if changes:
                tag_mark(d, t, C_CUR, False, ring)
                tag_label(d, t, f_small if both else f_id, INK2 if both else INK, ring=bool(ring), both=both)
            else:
                tag_mark(d, t, C_SAME, True, ring)
                tag_label(d, t, f_id, INK, ring=bool(ring), both=both)
            if not both and t['type'] == 'WORK':
                base_mark(d, t, C_CUR, False)
    if new is not None:
        for i in sorted(new):
            t = new[i]
            ring = ring_for(t)
            if t['status'] in ('new', 'moved', 'pending'):
                tag_mark(d, t, C_NEW, True, ring)
                tag_label(d, t, f_id, INK, plate_side=both, ring=bool(ring), both=both)
            else:
                tag_mark(d, t, C_SAME, True, ring)
                tag_label(d, t, f_id, INK, ring=bool(ring), both=both)
            if not both and t['type'] == 'WORK':
                base_mark(d, t, C_NEW, True)
    items = []
    if cur is not None:
        items.append(('sqo', C_CUR, '현재 배치의 태그 (스캔 51개, 통로 12개, 출구 506 / 508)' if not both else '현재 배치의 태그'))
    if new is not None:
        items.append(('sq', C_NEW, '새 배치의 태그 (스캔 39개, 통로 6개, 입구 500 ~ 503, 출구 504 ~ 507)' if not both else '새 배치의 태그'))
    if new is None:
        items.append(('sq', C_SAME, '새 배치에서도 거의 같은 자리 (입구 501 ~ 504, B / D 출구 505 / 507: 30 mm 이동, 번호 변경)'))
    if not both:
        items.append(('doto' if new is None else 'dot', C_CUR if new is None else C_NEW,
                      '그 태그에 섰을 때 매니퓰레이터 베이스 (설계값, 가는 선으로 태그와 이음)'))
    items += [('band', None, '상판 이음선과 ±150 mm (태그 중심을 두지 않는 띠)'),
              ('dash', None, '확인 전 이음선 (도면에서 계산)'),
              ('plus', None, '회전하는 자리 (베이스 중심)')]
    if not both:
        if new is None:
            items.append(('ring', C_CRIT, '이음선에서 150 mm 안에 있는 태그'))
        items.append(('ring', C_WARN, '예측 이음선에서 150 mm 안, 실측 필요 (%s)' % ('501, 402, 405' if new is None else '500')))
    notes = ['원점 = 정반 1 중심. 태그 판은 실제 크기(160 mm 각)로 그렸다. 태그 번호는 레인 바깥쪽, 베이스 번호는 정반 쪽.'
             if not both else '원점 = 정반 1 중심. 태그 판은 실제 크기(160 mm 각). 현재 번호(회색 글씨)는 레인 바깥쪽 / 통로에서는 아래, 새 번호(검은 글씨)는 정반 쪽 / 통로에서는 위.',
             '실선 이음선은 front_cam 사진에서 확인한 것, 점선은 도면 치수로 계산한 것 (05_reference_facts_kr.md).']
    legend(d, title, sub, items, notes)
    img = img.resize((W // SS, H // SS), Image.LANCZOS)
    img.save(os.path.join(HERE, name), optimize=True)
    return n_ring


def main():
    cur, cur_edges = load_current()
    new = new_layout(cur)
    edges = new_edges(cur_edges, new)
    write_csv(new)
    write_map_draft(new, edges)
    # checks that the figures rely on
    work = [t for t in new.values() if t['type'] == 'WORK']
    worst = min((seam_clear(t['x'], t['y'])[0], t['id']) for t in new.values() if t['status'] in ('new', 'moved'))
    assert len(work) == 39 and len(new) == 53 and worst[0] >= CLEAR, worst
    assert sorted(new) == list(range(100, 139)) + list(range(400, 406)) + list(range(500, 508))
    xs = [new[i]['x'] for i in CHAIN_A]
    print('zone A hops: ' + ', '.join('%d-%d %.2f' % (a, b, x1 - x0) for a, b, x0, x1 in zip(CHAIN_A, CHAIN_A[1:], xs, xs[1:])))
    ids = set(new)
    assert all(e['from'] in ids and e['to'] in ids for e in edges)
    print('new layout: %d tags (%d WORK), %d edges; smallest seam clearance of a new / moved tag %.0f mm (tag %d)'
          % (len(new), len(work), len(edges), worst[0] * 1000, worst[1]))
    n = figure('08_layout_current.png', '현재 태그 배치 (map.yaml, 2026-12-15)',
               '스캔 태그 간격 400 mm (100 ~ 150), 통로 태그 간격 500 mm (400 ~ 411). 공인시험이 끝날 때까지 이 배치를 쓴다.', cur=cur)
    print('current layout: %d tags ringed (within 150 mm of a seam)' % n)
    figure('08_layout_new.png', '새 태그 배치 (확정 D-10 ~ D-12, D-18, D-19 — 아직 적용 전)',
           '태그 53개: 스캔 100 ~ 138 (정지 간격 500 mm, D 구역은 북쪽 끝 없음), 통로 400 ~ 405 (x 는 이음선 실측 뒤 확정), 입구 500 ~ 503, 출구 504 ~ 507. 500 은 도크 태그를 겸함 (도킹 위치에서 화면 오른쪽 끝).',
           new=new)
    figure('08_layout_compare.png', '현재 배치와 새 배치 겹쳐 보기',
           '주황 테두리 = 현재, 파랑 = 새 배치. 스캔 태그 51개 → 39개 (같은 자리 없음), 통로 태그 12개 → 6개, 도크 태그는 입구 태그 500 이 겸함. 번호는 새 배치에서 다시 매김.',
           cur=cur, new=new)


if __name__ == '__main__':
    main()

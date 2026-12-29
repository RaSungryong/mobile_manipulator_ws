#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Tap holes for fixing the floor tags vs the frame under the drive-area top plate.

Question (user, 2026-12-17): the tags are to be fixed with screws into tapped
holes in the 8 mm top plate, two holes per tag in the white border, at the
top-left and the bottom-right corner. Does a hole land on a frame member
(60 x 60 x 3.2 square pipe) under the plate?

Inputs
  docs/drive_area_drawing/drive_area_entities.json.gz   sheet 2 (THI-20251210-002, frame modules)
  07_new_layout_tags.csv                                the decided layout (D-10 ... D-12, D-18, D-19), 53 tags

World frame = plate 1 top centre, +x east, +y north, mm here.
  x: the 2520 mm plate slot of the drawing is assumed centred on the plate (NOT measured, V-01)
  y: the top end of the side strips = the seam measured in front_cam photos, +2.497 m (05)

Hole positions: tag centre +- HOLE_MM in x and in y (the middle of the white
border corner: black square 90 mm, plate 160 mm, D-16; holes 6.6 mm, tap M6, centre +-67.5 mm, D-17). In zones B / C / D / E
the tag picture's top-left / bottom-right are the NW / SE corners (map yaw 0 or
180 deg); the other diagonal (NE / SW) is reported beside it. For the corridor,
dock and pivot tags the laying direction is not recorded, so both diagonals
are given without a choice.

Output: 10_tap_hole_vs_frame.csv, 10_tap_hole_vs_frame.png  (ASCII labels)
Run:    python3 make_tap_hole_check.py [--hole-mm 67.5]
"""
import argparse
import csv
import gzip
import json
import os

HERE = os.path.dirname(os.path.abspath(__file__))
ENT = os.path.join(HERE, '..', '..', 'drive_area_drawing', 'drive_area_entities.json.gz')
TAGS = os.path.join(HERE, '07_new_layout_tags.csv')

# drawing -> world (mm)
SHEET2_X = (158977.0, 179148.0)       # sheet 2 border in model space
PLAN_X_MAX = 170800.0                 # right of this is the side view
DRAW_X0 = 164324.7                    # centre of the plate-1 slot (163064.7 ... 165584.7)
DRAW_Y_STRIP_TOP = -25668.05          # top end of the side strips
WORLD_Y_STRIP_TOP = 2497.0            # measured seam (05_reference_facts)
PIPE = 60.0

# The drawing has each plate centred in a 2520 mm slot (10 mm of gap on every side).  On site (user, 2026-12-24)
# the west and east strips TOUCH their plate and only the middle strip stands off, by 30 mm in all (plate centres
# 3.900 m apart, measured; strip 1370 wide) - split 15 + 15 until the two gaps are measured (O-27).
STRIPS_DRAWN = {'B': (-2510.0, -1260.0), 'CD': (1260.0, 2630.0), 'E': (5150.0, 6400.0)}     # as drawn
STRIP_SHIFT = {'B': 10.0, 'CD': 5.0, 'E': 0.0}                                               # drawn -> on site, mm
STRIPS = {k: (a + STRIP_SHIFT[k], b + STRIP_SHIFT[k]) for k, (a, b) in STRIPS_DRAWN.items()}
SIDE_Y = (-3453.0, 2497.0)
# D-22 (user, 2026-12-24): the top strip - plates AND the frame under them - is moved 30 mm east on site.
TOP_X_DRAWN = (-2710.0, 6400.0)
TOP_SHIFT = 15.0            # measured 2026-12-29 (D-29): the top strip lies 15 mm east of the drawing, not the 30 mm of D-22
TOP_X = (TOP_X_DRAWN[0] + TOP_SHIFT, TOP_X_DRAWN[1] + TOP_SHIFT)
TOP_Y = (2497.0, 3747.0)

TAG_PLATE = 160.0
TAG_BLACK = 90.0
NEAR_MM = 15.0                        # closer than this to a member edge = "near"
# hole pairs in order of preference: the asked diagonal, the other diagonal, opposite edge mid-points, one side
# Tags the robot aligns to in the corridor heading are laid a quarter turn from the lane tags, so with one
# plate design (holes at the print's top-left + bottom-right) their holes are NE + SW on the steel (O-28).
NE_SW_TAGS = frozenset(list(range(400, 406)) + [500, 501, 502, 503])


def hole_corners(tag_id):
    """((name, sx, sy), (name, sx, sy)): the north hole first, then the south one."""
    if int(tag_id) in NE_SW_TAGS:
        return (('NE', 1, 1), ('SW', -1, -1))
    return (('NW', -1, 1), ('SE', 1, -1))


PAIRS = (('NW', 'SE'), ('NE', 'SW'), ('W', 'E'), ('N', 'S'),
         ('NW', 'NE'), ('SW', 'SE'), ('NW', 'SW'), ('NE', 'SE'))


def wx(X):
    return X - DRAW_X0


def wy(Y):
    return WORLD_Y_STRIP_TOP + (Y - DRAW_Y_STRIP_TOP)


def bands(values):
    """Sorted line coordinates -> [lo, hi] bands; lines one pipe width apart belong together."""
    vals = sorted(set(round(v, 1) for v in values))
    out, i = [], 0
    while i < len(vals):
        lo = hi = vals[i]
        while i + 1 < len(vals) and abs(vals[i + 1] - hi - PIPE) < 0.6:
            hi = vals[i + 1]
            i += 1
        i += 1
        if hi > lo:
            out.append((lo, hi))
    return out


def load_members():
    """Frame members of sheet 2 as world rectangles (x0, x1, y0, y1, kind)."""
    with gzip.open(ENT) as f:
        ents = json.load(f)['entities']
    green = [e for e in ents if e.get('t') == 'LINE' and 'owner' not in e and e.get('color') == 3]
    lines = []
    for e in green:
        (xa, ya), (xb, yb) = e['p']
        if not (SHEET2_X[0] <= xa <= PLAN_X_MAX and -31700 < min(ya, yb) and max(ya, yb) < -24400):
            continue
        lines.append((wx(xa), wy(ya), wx(xb), wy(yb)))
    horiz = [l for l in lines if abs(l[1] - l[3]) < 0.01]
    vert = [l for l in lines if abs(l[0] - l[2]) < 0.01]
    rects = []
    cross_y = {}
    for name, (x0, x1) in STRIPS_DRAWN.items():
        ys = [l[1] for l in horiz
              if x0 - 1 <= min(l[0], l[2]) and max(l[0], l[2]) <= x1 + 1 and SIDE_Y[0] - 1 <= l[1] <= SIDE_Y[1] + 1]
        cross_y[name] = bands(ys + [SIDE_Y[1]])     # the top end member's upper line is the top strip's rail line
        x0, x1 = STRIPS[name]                       # the strip and its frame where they are on site
        for lo, hi in cross_y[name]:
            rects.append((x0, x1, lo, hi, 'cross'))
        rects.append((x0, x0 + PIPE, SIDE_Y[0], SIDE_Y[1], 'rail'))
        rects.append((x1 - PIPE, x1, SIDE_Y[0], SIDE_Y[1], 'rail'))
    xs = [l[0] for l in vert
          if TOP_X_DRAWN[0] - 1 <= l[0] <= TOP_X_DRAWN[1] + 1 and TOP_Y[0] - 1 <= min(l[1], l[3]) and max(l[1], l[3]) <= TOP_Y[1] + 1]
    cross_x = bands(xs + [TOP_X_DRAWN[1]])          # the east end member's outer line runs on down the E strip
    cross_x = [(lo + TOP_SHIFT, hi + TOP_SHIFT) for lo, hi in cross_x]      # the frame moves with its plates
    for lo, hi in cross_x:
        rects.append((lo, hi, TOP_Y[0], TOP_Y[1], 'cross'))
    rects.append((TOP_X[0], TOP_X[1], TOP_Y[0], TOP_Y[0] + PIPE, 'rail'))
    rects.append((TOP_X[0], TOP_X[1], TOP_Y[1] - PIPE, TOP_Y[1], 'rail'))
    return rects, cross_y, cross_x


def on_plate(x, y):
    if TOP_X[0] <= x <= TOP_X[1] and TOP_Y[0] <= y <= TOP_Y[1]:
        return 'top'
    for name, (x0, x1) in STRIPS.items():
        if x0 <= x <= x1 and SIDE_Y[0] <= y <= SIDE_Y[1]:
            return name
    return None


def clearance(x, y, rects):
    """Distance (mm) from a point to the nearest frame member; negative = over the member by that much."""
    best = None
    for x0, x1, y0, y1, _ in rects:
        dx = max(x0 - x, 0.0, x - x1)
        dy = max(y0 - y, 0.0, y - y1)
        if dx == 0.0 and dy == 0.0:
            d = -min(x - x0, x1 - x, y - y0, y1 - y)
        else:
            d = (dx * dx + dy * dy) ** 0.5
        if best is None or d < best:
            best = d
    return best


def verdict(c):
    if c < 0:
        return 'HIT'
    return 'near' if c < NEAR_MM else 'ok'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--hole-mm', type=float, default=67.5, help='hole offset from the tag centre in x and in y')
    ap.add_argument('--no-figure', action='store_true')
    args = ap.parse_args()
    h = args.hole_mm

    rects, cross_y, cross_x = load_members()
    assert all(len(v) == 17 for v in cross_y.values()), cross_y
    assert all(abs(p - q) < 0.2 for n in ('CD', 'E') for bp, bq in zip(cross_y['B'], cross_y[n]) for p, q in zip(bp, bq))
    assert len(cross_x) == 25, len(cross_x)

    tags = list(csv.DictReader(open(TAGS, encoding='utf-8')))
    corners = (('NW', -1, +1), ('SE', +1, -1), ('NE', +1, +1), ('SW', -1, -1))
    rows = []
    for t in tags:
        x, y = float(t['tag_x_m']) * 1000.0, float(t['tag_y_m']) * 1000.0
        r = {'id': int(t['id']), 'zone': t['zone'], 'type': t['type'], 'tag_x_mm': x, 'tag_y_mm': y,
             'plate': on_plate(x, y), 'centre_clear_mm': round(clearance(x, y, rects), 1)}
        for name, sx, sy in corners:
            c = clearance(x + sx * h, y + sy * h, rects)
            r['%s_clear_mm' % name] = round(c, 1)
            r['%s' % name] = verdict(c)
        r['NW_SE'] = min((r['NW'], r['SE']), key=('HIT', 'near', 'ok').index)
        r['NE_SW'] = min((r['NE'], r['SW']), key=('HIT', 'near', 'ok').index)
        r['picture_diagonal'] = 'NE_SW' if int(t['id']) in NE_SW_TAGS else 'NW_SE'
        # the four edge mid-points too, then the first pair of the preference list whose two holes are both clear
        for name, sx, sy in (('N', 0, 1), ('S', 0, -1), ('W', -1, 0), ('E', 1, 0)):
            c = clearance(x + sx * h, y + sy * h, rects)
            r['%s_clear_mm' % name] = round(c, 1)
            r[name] = verdict(c)
        r['clear_positions'] = ' '.join(n for n in ('NW', 'N', 'NE', 'E', 'SE', 'S', 'SW', 'W') if r[n] == 'ok')
        r['suggested_pair'] = next(('%s+%s' % pq for pq in PAIRS if r[pq[0]] == 'ok' and r[pq[1]] == 'ok'), 'none')
        r['suggested_min_clear_mm'] = (min(r[n + '_clear_mm'] for n in r['suggested_pair'].split('+'))
                                       if r['suggested_pair'] != 'none' else '')
        rows.append(r)

    cols = ['id', 'zone', 'type', 'plate', 'tag_x_mm', 'tag_y_mm', 'centre_clear_mm',
            'NW', 'NW_clear_mm', 'SE', 'SE_clear_mm', 'NE', 'NE_clear_mm', 'SW', 'SW_clear_mm',
            'NW_SE', 'NE_SW', 'picture_diagonal', 'N_clear_mm', 'S_clear_mm', 'W_clear_mm', 'E_clear_mm',
            'clear_positions', 'suggested_pair', 'suggested_min_clear_mm']
    out = os.path.join(HERE, '10_tap_hole_vs_frame.csv')
    with open(out, 'w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=cols)
        w.writeheader()
        for r in rows:
            w.writerow({k: r[k] for k in cols})

    print('hole offset +-%.0f mm; "clear" = distance from the hole centre to the nearest pipe edge (negative: over the pipe)' % h)
    print('side strips: cross members (y, mm):', ' '.join('%.0f..%.0f' % b for b in reversed(cross_y['B'])))
    print('top strip:   cross members (x, mm):', ' '.join('%.0f..%.0f' % b for b in cross_x))
    print('%4s %-5s %-5s %8s %8s | %-12s %-12s %-12s %-12s | %-6s %-6s' % (
        'id', 'zone', 'plate', 'x', 'y', 'NW', 'SE', 'NE', 'SW', 'NW+SE', 'NE+SW'))
    for r in rows:
        print('%4d %-5s %-5s %8.0f %8.0f | %-12s %-12s %-12s %-12s | %-6s %-6s' % (
            r['id'], r['zone'], r['plate'], r['tag_x_mm'], r['tag_y_mm'],
            *['%s %+.0f' % (r[n], r[n + '_clear_mm']) for n in ('NW', 'SE', 'NE', 'SW')], r['NW_SE'], r['NE_SW']))
    print()
    print('tags whose asked diagonal (NW + SE) is not clear, and the first clear pair instead (>= %.0f mm from a pipe):' % NEAR_MM)
    for r in rows:
        if r['NW_SE'] != 'ok':
            print('  %4d %-4s NW+SE %-4s -> %-6s (min %s mm)   clear: %s' % (
                r['id'], r['zone'], r['NW_SE'], r['suggested_pair'], r['suggested_min_clear_mm'], r['clear_positions']))
    n_ok = sum(1 for r in rows if r['NW_SE'] == 'ok')
    print('NW + SE clear at %d of %d tags' % (n_ok, len(rows)))
    print('wrote', out)
    if not args.no_figure:
        figure(rows, rects, h)


def figure(rows, rects, h):
    from PIL import Image, ImageDraw
    cell, pad, span = 230, 26, 300.0             # each panel shows +-150 mm around the tag
    ncol = 10
    nrow = (len(rows) + ncol - 1) // ncol
    img = Image.new('RGB', (ncol * cell, nrow * cell + 40), 'white')
    d = ImageDraw.Draw(img)
    s = (cell - pad) / span
    col = {'ok': (0, 150, 0), 'near': (230, 140, 0), 'HIT': (220, 0, 0)}
    for k, r in enumerate(rows):
        ox, oy = (k % ncol) * cell, (k // ncol) * cell + 40
        cx, cy = ox + cell / 2, oy + cell / 2 + 6
        x, y = r['tag_x_mm'], r['tag_y_mm']

        def P(px, py):
            return cx + (px - x) * s, cy - (py - y) * s
        lo, hi = -span / 2, span / 2
        for x0, x1, y0, y1, _ in rects:
            a0, a1 = max(x0, x + lo), min(x1, x + hi)
            b0, b1 = max(y0, y + lo), min(y1, y + hi)
            if a0 < a1 and b0 < b1:
                (u0, v1), (u1, v0) = P(a0, b0), P(a1, b1)
                d.rectangle([u0, v0, u1, v1], fill=(200, 205, 215))
        for size, outline, width in ((TAG_PLATE, (90, 90, 90), 1), (TAG_BLACK, (0, 0, 0), 2)):
            (u0, v1), (u1, v0) = P(x - size / 2, y - size / 2), P(x + size / 2, y + size / 2)
            d.rectangle([u0, v0, u1, v1], outline=outline, width=width)
        for name, sx, sy in (('NW', -1, 1), ('SE', 1, -1), ('NE', 1, 1), ('SW', -1, -1)):
            u, v = P(x + sx * h, y + sy * h)
            rad = 5 if name in ('NW', 'SE') else 3
            c = col[r[name]]
            if name in ('NW', 'SE'):
                d.ellipse([u - rad, v - rad, u + rad, v + rad], fill=c)
            else:
                d.ellipse([u - rad, v - rad, u + rad, v + rad], outline=c, width=2)
        for name, sx, sy in (('N', 0, 1), ('S', 0, -1), ('W', -1, 0), ('E', 1, 0)):
            u, v = P(x + sx * h, y + sy * h)
            d.rectangle([u - 2, v - 2, u + 2, v + 2], fill=col[r[name]])
        d.text((ox + 6, oy + cell - 16), 'use: %s' % r['suggested_pair'], fill=(0, 0, 160))
        d.rectangle([ox + 2, oy + 2, ox + cell - 3, oy + cell - 3], outline=(170, 170, 170))
        d.text((ox + 6, oy + 5), '%d  %s   NW+SE: %s   NE+SW: %s' % (r['id'], r['zone'], r['NW_SE'], r['NE_SW']), fill=(0, 0, 0))
    d.text((6, 6), 'Tap holes vs frame (60 mm pipe, grey). North is up, each panel 300 x 300 mm. '
                   'Dot = NW / SE hole, ring = NE / SW, small square = edge mid-point. green ok, orange < %d mm, red on a pipe. '
                   'Hole offset +-%.1f mm.' % (NEAR_MM, h), fill=(0, 0, 0))
    out = os.path.join(HERE, '10_tap_hole_vs_frame.png')
    img.save(out)
    print('wrote', out)


if __name__ == '__main__':
    main()

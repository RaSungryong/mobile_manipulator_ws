#!/usr/bin/env python3
"""Wheel tracks on the DECIDED new layout (07, 53 tags, D-18 / D-19): which tag plates and which screw holes a wheel
runs over.  (The run on the 55-tag layout before D-18 is recorded in 14_wheel_clearance_kr.md.)

Reads the same inputs and uses the same path model as make_wheel_clearance.py (drive wheels +-325 mm on the axle
through the rotation centre, four casters at (+-368, +-263) mm; a move = the straight line between two stop poses,
a pivot = a turn about the start tag's stop pose), the dock leg included.

  tag plate   160 x 160 mm (D-16)
  holes       +-67.5 mm from the tag centre: NW + SE at lane tags, NE + SW at corridor / entry tags (D-17, D-24)
  contact     plate: wheel centre line closer than the wheel's half width (20 mm; drive <= 40 mm wide by the user's
              estimate, caster width unknown and assumed the same)
              hole:  centre line closer than half width + screw head radius (20 + 6 mm, M6 head assumed 12 mm)
  at rest     a wheel standing inside a plate while the base is stopped at a stop pose of the map

Writes 15_wheel_tracks.csv (one row per tag) and 15_wheel_tracks.png (whole layout + the top strip enlarged).
Run:  python3 make_wheel_tracks.py
"""
import csv
import math
import os

import numpy as np

import make_wheel_clearance as wc

HERE = os.path.dirname(os.path.abspath(__file__))
HALF_W = 20.0
HEAD_R = 6.0
HOLE = 0.0675
NE_SW_TAGS = frozenset(list(range(400, 406)) + [500, 501, 502, 503])
KO = {'drive': '구동', 'caster': '캐스터'}


def holes(t, tag_id):
    # north hole / south hole; corridor and entry tags are laid a quarter turn round, holes NE + SW (O-28)
    s = 1 if tag_id in NE_SW_TAGS else -1
    return {'N': (t['x'] + s * HOLE, t['y'] + HOLE), 'S': (t['x'] - s * HOLE, t['y'] - HOLE)}


def analyse(tags, edges):
    pth = wc.all_paths(tags, edges)
    out = {}
    for i, t in tags.items():
        r = {'plate': {}, 'holes': {}, 'rest': []}
        for name, kind, k, P in pth:
            dx = np.abs(P[:, 0] - t['x']) - wc.PLATE_HALF
            dy = np.abs(P[:, 1] - t['y']) - wc.PLATE_HALF
            d = np.hypot(np.maximum(dx, 0), np.maximum(dy, 0)) * 1000
            m = float(d.min())
            if m < HALF_W:
                r['plate'].setdefault(kind, []).append((m, name))
                for end, label in ((0, 'start'), (-1, 'end')):
                    if d[end] < HALF_W:
                        r['rest'].append('%s %s (%s)' % (name, label, kind))
            for h, (hx, hy) in holes(t, i).items():
                dh = float(np.hypot(P[:, 0] - hx, P[:, 1] - hy).min()) * 1000
                if dh < HALF_W + HEAD_R:
                    r['holes'].setdefault(h, []).append((dh, kind, name))
        out[i] = r
    return out, pth


def figure(tags, edges, res, pth, fn):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle, Circle
    fig = plt.figure(figsize=(22, 17))
    axes = [fig.add_axes([0.04, 0.37, 0.92, 0.60]), fig.add_axes([0.04, 0.03, 0.92, 0.30])]
    views = [((-2.8, 6.6), (-2.75, 3.85)), ((-2.8, 6.6), (2.15, 3.85))]
    for ax, (xl, yl) in zip(axes, views):
        for cx in (0.0, 3.9):
            ax.add_patch(Rectangle((cx - 1.25, -2.5), 2.5, 5.0, fc='#f1f1f1', ec='#999', lw=1, zorder=0))
        for _, kind, _, P in pth:
            ax.plot(P[:, 0], P[:, 1], '-', lw=0.8, color='#d9534f' if kind == 'drive' else '#f0ad4e', zorder=1)
        for i, t in tags.items():
            r = res[i]
            hit_hole, hit_plate = bool(r['holes']), bool(r['plate'])
            fc = '#f2b8b5' if hit_plate else '#dff0d8'
            ax.add_patch(Rectangle((t['x'] - .08, t['y'] - .08), .16, .16, fc=fc, zorder=3,
                                   ec='#b71c1c' if hit_plate else '#2e7d32', lw=1.0))
            ax.add_patch(Rectangle((t['x'] - .045, t['y'] - .045), .09, .09, fc='#333', zorder=4))
            for h, (hx, hy) in holes(t, i).items():
                ax.add_patch(Circle((hx, hy), .012, zorder=5, fc='#d500f9' if h in r['holes'] else '#1565c0', ec='none'))
            ax.text(t['x'] + .10, t['y'] + .06, str(i), fontsize=8 if ax is axes[1] else 6.5, zorder=6,
                    color='#b71c1c' if hit_plate else '#222', weight='bold' if hit_hole else 'normal', clip_on=True)
        ax.set_xlim(*xl); ax.set_ylim(*yl); ax.set_aspect('equal')
        ax.set_xlabel('world x [m]'); ax.set_ylabel('world y [m]')
    axes[0].set_title('New layout (53 tags): wheel centre lines  -  red: drive wheels, orange: casters  |  red plate: a wheel '
                      'runs over it  |  magenta dot: a wheel runs over that screw hole, blue dot: hole clear', fontsize=11)
    axes[1].set_title('Top strip enlarged', fontsize=11)
    fig.savefig(fn, dpi=110)


def main():
    tags, edges = wc.load()
    res, pth = analyse(tags, edges)
    rows = []
    for i in sorted(tags):
        t, r = tags[i], res[i]
        def best(kind):
            v = sorted(r['plate'].get(kind, []))
            return ('%.0f' % v[0][0], '; '.join(sorted({n for _, n in v}))) if v else ('', '')
        d, de = best('drive'); c, ce = best('caster')
        row = {'id': i, 'zone': t['zone'], 'x_m': '%.3f' % t['x'], 'y_m': '%.3f' % t['y'],
               'plate_run_over': int(bool(r['plate'])), 'drive_min_mm': d, 'drive_edges': de,
               'caster_min_mm': c, 'caster_edges': ce, 'wheel_at_rest_on_plate': '; '.join(sorted(set(r['rest'])))}
        for h in ('N', 'S'):
            v = sorted(r['holes'].get(h, []))
            row['hole_%s_run_over' % h] = int(bool(v))
            row['hole_%s_min_mm' % h] = '%.0f' % v[0][0] if v else ''
            row['hole_%s_by' % h] = '; '.join(sorted({'%s %s' % (k, n) for _, k, n in v}))
        rows.append(row)
    with open(os.path.join(HERE, '15_wheel_tracks.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, list(rows[0]))
        w.writeheader(); w.writerows(rows)
    figure(tags, edges, res, pth, os.path.join(HERE, '15_wheel_tracks.png'))
    hit = [r for r in rows if r['plate_run_over']]
    print('%d tags, plate run over at %d, a hole run over at %d' % (
        len(rows), len(hit), sum(1 for r in rows if r['hole_N_run_over'] or r['hole_S_run_over'])))
    for r in hit:
        print(' tag %s  drive %s [%s]  caster %s [%s]' % (r['id'], r['drive_min_mm'] or '-', r['drive_edges'],
                                                       r['caster_min_mm'] or '-', r['caster_edges']))
        print('      rest: %s' % (r['wheel_at_rest_on_plate'] or '-'))
        for h in ('N', 'S'):
            print('      hole %s: %s' % (h, ('%s mm  %s' % (r['hole_%s_min_mm' % h], r['hole_%s_by' % h]))
                                         if r['hole_%s_run_over' % h] else 'clear'))
    # nearest misses
    c = wc.clearance(tags, pth)
    near = sorted((min(v[0] for v in c[i].values()), i) for i in c if not res[i]['plate'])[:8]
    assert not [i for i in res if res[i]['plate'] or res[i]['holes']]
    print('closest tags NOT run over (centre line to plate, mm):', ', '.join('%d %.0f' % (i, d) for d, i in near))


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""Do the wheels run over a tag plate? Check of the DECIDED layout (07: D-18, D-19; 2026-12-22).

Until D-18 this file compared the draft with an adjustment proposal; the proposal is now IN the layout
(make_layout_figures.py) and this file only checks it, the dock leg included.

Reads  07_map_new_layout_draft.yaml (tags, edges) and 07_new_layout_tags.csv (stop poses).
Writes 14_wheel_clearance.csv   one row per tag: draft / proposed position, clearance of the drive
                                wheels and of the casters (wheel CENTRE LINE to the tag plate, mm),
                                the edge and wheel that come closest
       14_wheel_clearance.png   the top strip (where every conflict is), draft above, proposal below

Model (user's drawing, 2026-12-22; nothing here was measured on the robot):
  tag plate   160 x 160 mm (90 mm tag + 35 mm white border; user, 2026-12-22 - the first version of
              this file used 120 x 120), axis-aligned
  drive       two wheels on the axle through the rotation centre, +-325 mm (wheel_separation 0.65),
              width <= 40 mm (user's estimate)
  casters     four, (+-368, +-263) mm from the drive axle; width and swivel trail unknown (20 mm
              half width assumed). The trail lags ALONG the path, so it does not move the centre line
              sideways on a straight or on a steady pivot; at a direction change it does, by up to
              the trail, for a short distance - not modelled.
  paths       every edge of the map: a move is the straight line between the two stop poses, a pivot
              is a turn about the start tag's stop pose. Align turns (+-1 deg) are not modelled.
  rule        centre line to plate >= NEED mm (20 half width + 15 margin)

Run:  python3 make_wheel_clearance.py            (no ROS; numpy, yaml, matplotlib)
"""
import csv
import math
import os

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
HEAD = {'A': 0, 'DOCK': 0, 'B': 90, 'D': 90, 'C': -90, 'E': -90}
CAM = 0.55
PLATE_HALF = 0.080
NEED = 35.0                                  # mm, wheel centre line to plate
WHEELS = {'drive': [(0, .325), (0, -.325)],
          'caster': [(.368, .263), (.368, -.263), (-.368, .263), (-.368, -.263)]}
MM_PER_PX = 162.0 / 400.0                    # the +400 px column is 162 mm ahead of the crosshair

DOCK_POSE = (-1.912, 3.02)                   # reverse 0.202 m from tag 500's entry stop pose (500 = dock tag too, D-20)


def load():
    m = yaml.safe_load(open(os.path.join(HERE, '07_map_new_layout_draft.yaml')))
    tags = {int(k): dict(v) for k, v in m['tags'].items()}
    for r in csv.DictReader(open(os.path.join(HERE, '07_new_layout_tags.csv'))):
        tags[int(r['id'])]['stop'] = (float(r['stop_x_m']), float(r['stop_y_m']))
    return tags, m['edges']


def all_paths(tags, edges):
    """paths() of every map edge plus the dock leg (tag 500's stop pose <-> the dock pose, heading 0)."""
    t = dict(tags)
    t[0] = {'stop': DOCK_POSE, 'zone': 'A'}
    out = paths(t, list(edges) + [{'from': 500, 'to': 0, 'type': 'move'}])
    return [(n.replace('500->0 move', '500<->dock move'), k, i, P) for n, k, i, P in out]


def paths(tags, edges):
    """[(edge name, wheel kind, wheel index, Nx2 centre-line points)]"""
    out = []
    for e in edges:
        a, b = e['from'], e['to']
        if e['type'] == 'pivot':
            c = np.array(tags[a]['stop'])
            h0 = HEAD[tags[a]['zone']]
            d = (HEAD[tags[b]['zone']] - h0 + 180) % 360 - 180
            hs = np.radians(np.linspace(h0, h0 + d, 901))
            C = np.repeat(c[None], len(hs), 0)
        else:
            p0, p1 = np.array(tags[a]['stop']), np.array(tags[b]['stop'])
            n = max(2, int(np.linalg.norm(p1 - p0) / 0.001))
            C = p0 + np.linspace(0, 1, n)[:, None] * (p1 - p0)
            hs = np.full(n, math.radians(HEAD[tags[b]['zone']]))
        for kind, pts in WHEELS.items():
            for k, (bx, by) in enumerate(pts):
                P = np.c_[C[:, 0] + bx * np.cos(hs) - by * np.sin(hs),
                          C[:, 1] + bx * np.sin(hs) + by * np.cos(hs)]
                out.append(('%d->%d %s' % (a, b, e['type']), kind, k, P))
    return out


def clearance(tags, pth):
    """{tag: {kind: (mm, edge)}}"""
    res = {}
    for i, t in tags.items():
        r = {}
        for name, kind, _, P in pth:
            dx = np.abs(P[:, 0] - t['x']) - PLATE_HALF
            dy = np.abs(P[:, 1] - t['y']) - PLATE_HALF
            d = float(np.hypot(np.maximum(dx, 0), np.maximum(dy, 0)).min()) * 1000
            if kind not in r or d < r[kind][0]:
                r[kind] = (d, name)
        res[i] = r
    return res


def overlaps(tags):
    ids = sorted(tags)
    return [(a, b) for k, a in enumerate(ids) for b in ids[k + 1:]
            if abs(tags[a]['x'] - tags[b]['x']) < 2 * PLATE_HALF and abs(tags[a]['y'] - tags[b]['y']) < 2 * PLATE_HALF]


def report(label, tags, edges):
    c = clearance(tags, all_paths(tags, edges))
    for a, b in overlaps(tags):
        print('   !! plates of tags %d and %d OVERLAP (%s)' % (a, b, label))
    bad = sorted(i for i in c if min(v[0] for v in c[i].values()) < NEED)
    print('== %s: %d tags, %d under %.0f mm' % (label, len(tags), len(bad), NEED))
    for i in bad:
        print('   tag %d  drive %5.1f mm (%s)  caster %5.1f mm (%s)' % (
            i, c[i]['drive'][0], c[i]['drive'][1], c[i]['caster'][0], c[i]['caster'][1]))
    return c


def figure(sets, fn):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle
    fig, axes = plt.subplots(len(sets), 1, figsize=(22, 4.6 * len(sets)))
    for ax, (title, tags, edges, clr) in zip(np.atleast_1d(axes), sets):
        for _, kind, _, P in all_paths(tags, edges):
            m = (P[:, 1] > 2.1) & (P[:, 1] < 3.9)
            ax.plot(P[m, 0], P[m, 1], '.', ms=1.2,
                    color='#d9534f' if kind == 'drive' else '#f0ad4e', zorder=1)
        for i, t in tags.items():
            if not 2.1 < t['y'] < 3.9:
                continue
            ok = min(v[0] for v in clr[i].values()) >= NEED
            ax.add_patch(Rectangle((t['x'] - PLATE_HALF, t['y'] - PLATE_HALF), 2 * PLATE_HALF, 2 * PLATE_HALF, zorder=3,
                                   fc='#dff0d8' if ok else '#f2b8b5',
                                   ec='#2e7d32' if ok else '#b71c1c', lw=1.2))
            ax.add_patch(Rectangle((t['x'] - .045, t['y'] - .045), .09, .09, zorder=4, fc='#333'))
            ax.text(t['x'], t['y'] + .105, str(i), ha='center', fontsize=8, zorder=5)
        ax.set_xlim(-2.8, 6.5)
        ax.set_ylim(2.15, 3.8)
        ax.set_aspect('equal')
        ax.set_title(title + '   (red: drive wheel centre lines, orange: caster centre lines; '
                     'red plate = centre line closer than %.0f mm)' % NEED, fontsize=10)
        ax.set_xlabel('world x [m]')
        ax.set_ylabel('world y [m]')
    fig.tight_layout()
    fig.savefig(fn, dpi=110)


def main():
    tags, edges = load()
    c = report('decided layout (07: D-18, D-19)', tags, edges)
    assert not overlaps(tags)
    bad = [i for i in c if min(v[0] for v in c[i].values()) < NEED]
    # D-20: tag 500 doubles as the dock tag and must be in view at the dock, so it cannot go 30 mm further out.
    # Its plate is clear of the caster's assumed 20 mm half width, without the 15 mm margin.
    assert bad == [500] and min(v[0] for v in c[500].values()) > 20.0, bad
    rows = []
    for i in sorted(tags):
        t = tags[i]
        h = math.radians(HEAD[t['zone']])
        col = (t['x'] - t['stop'][0]) * math.cos(h) + (t['y'] - t['stop'][1]) * math.sin(h) - CAM
        rows.append({'id': i, 'zone': t['zone'], 'x_m': '%.3f' % t['x'], 'y_m': '%.3f' % t['y'],
                     'stop_x_m': '%.3f' % t['stop'][0], 'stop_y_m': '%.3f' % t['stop'][1],
                     'stop_column_px': '%.0f' % (col / MM_PER_PX * 1000),
                     'drive_mm': '%.0f' % c[i]['drive'][0], 'drive_closest': c[i]['drive'][1],
                     'caster_mm': '%.0f' % c[i]['caster'][0], 'caster_closest': c[i]['caster'][1]})
    with open(os.path.join(HERE, '14_wheel_clearance.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    figure([('Decided layout (53 tags; tag 500 = zone B entry tag and dock tag)', tags, edges, c)], os.path.join(HERE, '14_wheel_clearance.png'))
    low = sorted((min(v[0] for v in c[i].values()), i) for i in c)[:10]
    print('smallest clearances [mm]:', ', '.join('%d: %.0f' % (i, d) for d, i in low))
    # the tag the dock is driven on must stay in view: lens at the dock is 0.55 m ahead of the dock pose
    fore = tags[500]['x'] - (DOCK_POSE[0] + CAM)
    print('tag 500 at the dock: %.0f mm ahead of the lens (fully in view up to about 214 mm)' % (fore * 1000))
    assert fore < 0.214


if __name__ == '__main__':
    main()

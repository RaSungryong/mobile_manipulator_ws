#!/usr/bin/env python3
"""Per-tag installation dimensions for laying the decided tag layout by hand.

Reads 07_new_layout_tags.csv and writes 16_tag_install_table.csv: every tag's
position expressed against things a person can put a rule on -- the machined
side / end faces of the plate it belongs to and the plate's grooves -- instead
of world coordinates.  Guide: 16_tag_install_guide_kr.md.

Plate geometry (docs/plate_cad/README.md): top face 2500 (x) x 5000 (y) mm,
E-W grooves at y = 0, +-1200 and N-S grooves at x = 0, +-300, +-600 (plate
frame), all open at the plate's faces; plate 2 = same shape, centre at world
x = +3.900 m.  The four corners have a lifting-lug notch (about 185 x 235 mm),
so the long faces exist for |y| < 2265 only.

All values are DESIGN values (mm).  Nothing here was measured on site.
"""
import csv
import os

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, '07_new_layout_tags.csv')
OUT = os.path.join(HERE, '16_tag_install_table.csv')

PLATE_HALF = 80.0            # tag plate 160 x 160 mm
HALF_X, HALF_Y = 1250.0, 2500.0
NOTCH_Y = 235.0              # long face missing within this of the plate ends
PLATE_CX = {1: 0.0, 2: 3900.0}
EW_GROOVES = (-1200.0, 0.0, 1200.0)
NS_GROOVES = (-600.0, -300.0, 0.0, 300.0, 600.0)
LANE_FACE = {'B': (1, 'W'), 'C': (1, 'E'), 'D': (2, 'W'), 'E': (2, 'E')}
A_TYPE = set(range(400, 406)) | {500, 501, 502, 503}     # aligned to in the corridor heading
LANE_OF_EXIT = {504: 'B', 505: 'C', 506: 'D', 507: 'E'}


def lane_of(tag_id, zone):
    if tag_id in LANE_OF_EXIT:
        return LANE_OF_EXIT[tag_id]
    return zone if zone in LANE_FACE else None


def nearest(value, candidates):
    best = min(candidates, key=lambda c: abs(value - c[1]))
    return best[0], value - best[1]


def main():
    rows = []
    for r in csv.DictReader(open(SRC)):
        tid = int(r['id'])
        x, y = float(r['tag_x_m']) * 1000.0, float(r['tag_y_m']) * 1000.0
        heading = int(float(r['heading_deg']))
        out = {'id': tid, 'zone': r['zone'], 'world_x_mm': '%.0f' % x, 'world_y_mm': '%.0f' % y}
        if tid in A_TYPE:
            # corridor / entry tag: on the top strip, read in the corridor heading (east)
            x_refs = []
            for p, cx in PLATE_CX.items():
                x_refs.append(('plate %d west face' % p, cx - HALF_X))
                x_refs.append(('plate %d east face' % p, cx + HALF_X))
                x_refs += [('plate %d N-S groove x%+d' % (p, g), cx + g) for g in NS_GROOVES]
            name, off = nearest(x, x_refs)
            out.update(
                kind='corridor', print_top='east', holes='NE + SW (see guide 2.3)',
                across_ref='plate north end face (y +2500)',
                across_to_centre_mm='%.0f' % (y - HALF_Y),
                across_to_near_edge_mm='%.0f' % (y - HALF_Y - PLATE_HALF),
                along_ref=name, along_to_centre_mm='%+.0f' % off,
                along_to_first_edge_mm='%+.0f' % (off - PLATE_HALF), note='')
        else:
            lane = lane_of(tid, r['zone'])
            plate, side = LANE_FACE[lane]
            face = PLATE_CX[plate] + (-HALF_X if side == 'W' else HALF_X)
            across = abs(x - face)
            gname, goff = nearest(y, [('E-W groove y%+d' % g, g) for g in EW_GROOVES])
            notes = []
            if abs(y) > HALF_Y:
                notes.append('beyond the plate end by %.0f mm: extend the face line with a straightedge' % (abs(y) - HALF_Y))
            elif abs(y) + PLATE_HALF > HALF_Y - NOTCH_Y:
                notes.append('beside the corner notch: no face here, bridge it with the straightedge')
            if y - HALF_Y > 0:
                notes.append('on the top strip')
            out.update(
                kind='lane', print_top='north' if heading > 0 else 'south', holes='NW + SE',
                across_ref='plate %d %s face' % (plate, 'west' if side == 'W' else 'east'),
                across_to_centre_mm='%.0f' % across,
                across_to_near_edge_mm='%.0f' % (across - PLATE_HALF),
                along_ref='plate %d E-W groove y 0 (station 0)' % plate,
                along_to_centre_mm='%+.0f' % y,
                along_to_first_edge_mm='%+.0f' % (y - PLATE_HALF),
                note='; '.join(notes + ['nearest %s %+.0f' % (gname, goff)]))
        out.update(stop_column_px=r['stop_offset_px'],
                   measured_across_south_mm='', measured_across_north_mm='', measured_along_mm='')
        rows.append(out)

    cols = ['id', 'zone', 'kind', 'print_top', 'holes', 'world_x_mm', 'world_y_mm',
            'across_ref', 'across_to_centre_mm', 'across_to_near_edge_mm',
            'along_ref', 'along_to_centre_mm', 'along_to_first_edge_mm', 'stop_column_px', 'note',
            'measured_across_south_mm', 'measured_across_north_mm', 'measured_along_mm']
    with open(OUT, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=cols)
        w.writeheader()
        w.writerows(rows)

    lane_rows = [r for r in rows if r['kind'] == 'lane']
    assert len(rows) == 53 and len(lane_rows) == 43, (len(rows), len(lane_rows))
    # every lane tag sits the same distance from its own plate's face
    # every lane-oriented tag is 460 mm from its plate's side face, except the B exit tag 504 (D-30: on the
    # zone B pivot's x, 35 mm west of the lane line)
    assert {r['across_to_centre_mm'] for r in lane_rows if int(r['id']) != 504} == {'460'}
    assert {r['across_to_centre_mm'] for r in lane_rows if int(r['id']) == 504} == {'495'}
    assert {r['across_to_centre_mm'] for r in rows if r['kind'] == 'corridor'} == {'520'}
    print('wrote %s: %d tags (%d lane-oriented at 460 mm from a plate face, %d corridor-oriented at 520 mm)'
          % (os.path.basename(OUT), len(rows), len(lane_rows), len(rows) - len(lane_rows)))


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""Build config/map_new_layout.yaml — the map of the tag layout decided in
docs/discussions/tag_layout_revision (D-10 ... D-24) in the form the stack
reads — from that folder's generated draft and tag table. No ROS.

    python3 src/apriltag_nav/tools/make_new_layout_map.py            # write
    python3 src/apriltag_nav/tools/make_new_layout_map.py --check    # compare only

NOTHING READS THE OUTPUT until it is copied over config/map.yaml on the day
the tags are re-laid (07_apply_plan_kr.md step C). What this adds to the
draft:

* the draft's `stop_fore_m` keys are dropped (the stop columns live in
  robot.yaml `stop_offset_by_tag`); the table to paste there is printed and
  written into the output's header. It is computed from `stop_fore_m` (the
  metres the tag rests ahead of the lens at its stop pose — the physical
  fact) with the camera's REAL scale on the NEW tag plates, fx / (lens
  above the tag top) = 750.24 / 0.300 = 2501 px/m, and cross-checked
  against the tag table's `stop_offset_px`. The new plates are 3 mm thick
  (user, 2026-12-28; today's are 1 mm), so the plane the corners lie on is
  2 mm nearer the lens: 0.303 above the floor - 0.003. The layout documents
  quote 247 / 74 / 400 / 511 px from the rounder "400 px = 162 mm"
  (2469 px/m); at the real scale those would stop the base 0.4 - 2.6 mm
  short of the design stop poses;
* the DOCK as a stop-pose node (D-20): node 590 with `view_tag: 500` at tag
  500's position, edges 500 <-> 590, and its column (+511 px: the tag rests
  207 mm ahead of the lens at the dock pose). 590 cannot be a printed
  tag36h11 id (0 ... 586).
"""
import argparse
import csv
import os
import sys

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)
WS = os.path.dirname(os.path.dirname(PKG))
DOC = os.path.join(WS, 'docs', 'discussions', 'tag_layout_revision')
DRAFT = os.path.join(DOC, '07_map_new_layout_draft.yaml')
TABLE = os.path.join(DOC, '07_new_layout_tags.csv')
OUT = os.path.join(PKG, 'config', 'map_new_layout.yaml')

CAMERA_OFFSET = 0.55                 # robot.yaml camera_offset
FRONT_CAM_FX = 750.24                # driver CameraInfo K[0] (results/ktl_test/20261221_134905_localization/camera.yaml)
LENS_ABOVE_FLOOR_M = 0.303           # T_mb2fc tz = height_m 0.302 + tag_thickness 0.001 as calibrated 2026-09-15
TAG_THICKNESS_M = 0.003              # the NEW tag plates (user, 2026-12-28); robot.yaml robot.tag_thickness on the re-lay day
LENS_HEIGHT_M = round(LENS_ABOVE_FLOOR_M - TAG_THICKNESS_M, 6)   # lens above the new tags' top = ground_plane height_m then
PX_PER_M = FRONT_CAM_FX / LENS_HEIGHT_M
DOC_PX_PER_M = 400.0 / 0.162         # the scale the layout documents' px numbers were written with
DOCK_NODE = 590
DOCK_TAG = 500
DOCK_POSE_X = -1.9137                # base centre at the dock (make_layout_figures.DOCK_POSE) = tag 500 (x -1.165, its plate's
#                                      east edge on the MEASURED seam, D-29) - 0.55 - 0.1987: the tag reads 198.7 mm ahead of
#                                      the lens at the charger as re-placed on 2026-12-29 (D-28)


def build():
    with open(DRAFT) as f:
        draft = yaml.safe_load(f)
    tags, edges = draft['tags'], draft['edges']
    with open(TABLE, newline='') as f:
        rows = {int(r['id']): r for r in csv.DictReader(f)}
    if set(rows) != set(tags):
        raise SystemExit('tag table and draft map list different tags')

    by_tag, problems = {}, []
    for tid in sorted(tags):
        doc_px = int(float(rows[tid]['stop_offset_px'] or 0))
        fore = float(tags[tid].pop('stop_fore_m', 0.0) or 0.0)
        if abs(doc_px / DOC_PX_PER_M - fore) > 0.0006:
            problems.append('tag %d: stop_offset_px %d (%.1f mm) vs stop_fore_m %.1f mm'
                            % (tid, doc_px, doc_px / DOC_PX_PER_M * 1000, fore * 1000))
        if fore:
            by_tag[tid] = int(round(fore * PX_PER_M))
        if abs(float(rows[tid]['tag_x_m']) - tags[tid]['x']) > 1e-4 or \
                abs(float(rows[tid]['tag_y_m']) - tags[tid]['y']) > 1e-4:
            problems.append('tag %d: table and draft positions differ' % tid)
    if problems:
        raise SystemExit('\n'.join(problems))

    dock_fore = tags[DOCK_TAG]['x'] - (DOCK_POSE_X + CAMERA_OFFSET)
    by_tag[DOCK_NODE] = int(round(dock_fore * PX_PER_M))
    tags[DOCK_NODE] = {'x': tags[DOCK_TAG]['x'], 'y': tags[DOCK_TAG]['y'], 'type': 'DOCK',
                       'zone': 'A', 'view_tag': DOCK_TAG}
    edges = list(edges) + [
        {'from': DOCK_NODE, 'to': DOCK_TAG, 'direction': 'forward', 'type': 'move'},
        {'from': DOCK_TAG, 'to': DOCK_NODE, 'direction': 'backward', 'type': 'move'}]
    return tags, edges, by_tag, dock_fore


def table_text(by_tag):
    return '{' + ', '.join('%d: %d' % kv for kv in sorted(by_tag.items())) + '}'


def render(tags, edges, by_tag, dock_fore):
    L = ['# map.yaml of the NEW tag layout (docs/discussions/tag_layout_revision, D-10 ... D-24).',
         '# GENERATED by tools/make_new_layout_map.py from that folder\'s draft + tag table — do not edit by hand.',
         '# NOTHING READS THIS FILE. On the day the tags are re-laid (07_apply_plan_kr.md step C):',
         '#   1. cp config/map.yaml config/map_layout_before_<date>.yaml ; cp config/map_new_layout.yaml config/map.yaml',
         '#   2. robot.yaml  robot.stop_offset_by_tag:',
         '#        ' + table_text(by_tag),
         '#   3. robot.yaml  navifra.charging.dock_tag: %d   and   task_flow.home_tag: %d' % (DOCK_NODE, DOCK_NODE),
         '#   4. robot.yaml  robot.tag_thickness: %.3f   and   robot_camera.ground_plane.front_cam.height_m: %.3f'
         % (TAG_THICKNESS_M, LENS_HEIGHT_M),
         '#      (the new plates are %.0f mm thick; lens %.3f m above the floor, unchanged, so T_mb2fc does not move:'
         % (TAG_THICKNESS_M * 1000, LENS_ABOVE_FLOOR_M),
         '#      tools/tf_chain_tool.py check must still pass). The px values in step 2 assume this height.',
         '#   5. move the old-number data out (07_apply_plan_kr.md section 2), restart the stack.',
         '# %d printed tags + 1 stop-pose node, %d edges. Frame: origin = centre of plate 1, +x east, +y north, m.'
         % (len(tags) - 1, len(edges)),
         '# Positions are TAG positions (design values, not calibrated; no yaw yet), not stop poses: a tag listed in',
         '# stop_offset_by_tag rests that many px ahead of the lens at its stop pose.',
         '# Node %d is the DOCK: not a printed tag but a second stop pose on tag %d (view_tag) — the tag rests'
         % (DOCK_NODE, DOCK_TAG),
         '# %.0f mm ahead of the lens (+%d px) with the base at x %.3f, %.0f mm behind the zone B entry pose.'
         % (dock_fore * 1000, by_tag[DOCK_NODE], DOCK_POSE_X,
            (tags[DOCK_TAG]['x'] - by_tag[DOCK_TAG] / PX_PER_M - CAMERA_OFFSET - DOCK_POSE_X) * 1000),
         '# Corridor tags 400-405 and tag 500: PROVISIONAL x until the top-strip seams are measured (V-01).',
         'tags:']
    for tid in sorted(tags):
        t = tags[tid]
        L.append('  %d:' % tid)
        for k in ('x', 'y', 'type', 'zone', 'view_tag'):
            if k in t:
                L.append('    %s: %s' % (k, t[k]))
    L.append('edges:')
    for e in edges:
        L.append('  - {from: %d, to: %d, direction: %s, type: %s}'
                 % (e['from'], e['to'], e['direction'], e['type']))
    return '\n'.join(L) + '\n'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--check', action='store_true', help='compare with the file on disk, write nothing')
    ap.add_argument('--out', default=OUT)
    a = ap.parse_args()
    tags, edges, by_tag, dock_fore = build()
    text = render(tags, edges, by_tag, dock_fore)
    print('stop_offset_by_tag: ' + table_text(by_tag))
    if a.check:
        same = os.path.exists(a.out) and open(a.out).read() == text
        print('%s is %s' % (a.out, 'up to date' if same else 'OUT OF DATE (or missing)'))
        sys.exit(0 if same else 1)
    with open(a.out, 'w') as f:
        f.write(text)
    print('wrote %s (%d tags + node %d, %d edges)' % (a.out, len(tags) - 1, DOCK_NODE, len(edges)))


if __name__ == '__main__':
    main()

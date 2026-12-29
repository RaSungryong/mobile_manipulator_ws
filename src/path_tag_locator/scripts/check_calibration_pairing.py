#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Offline check of generate_calibration_artifacts.py's cross-tag pairing
and of the plans it writes for the NEW tag layout (tag layout plan A3,
2026-12-29). No ROS, nothing under config/ or docs/ is written.

    python3 src/path_tag_locator/scripts/check_calibration_pairing.py

  A. the map on the floor + the stack's robot.yaml: the computed pairing is
     exactly the user's id-range table of 2026-09-08, for every WORK tag;
  B. the new layout (apriltag_nav/config/map_new_layout.yaml + its stop
     column table + the 3 mm plates' lens height): the pairing is the
     `cross_tag` column of 07_new_layout_tags.csv, the generator runs to the
     end into a temp dir, every entry's flange reach is inside the limit;
  C. a stop midway between two cross tags is refused.
"""
import copy
import csv
import os
import subprocess
import sys
import tempfile

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)
WS = os.path.dirname(os.path.dirname(PKG))
NAV = os.path.join(WS, 'src', 'apriltag_nav')
sys.path.insert(0, os.path.join(PKG, 'src'))
sys.path.insert(0, os.path.join(NAV, 'src'))
sys.path.insert(0, os.path.join(NAV, 'tools'))
sys.path.insert(0, HERE)

import generate_calibration_artifacts as GA      # noqa: E402
import make_new_layout_map as NL                 # noqa: E402

N = [0, 0]


def check(name, ok, detail=''):
    N[0 if ok else 1] += 1
    print('%s %s%s' % ('PASS' if ok else 'FAIL', name, ('  [%s]' % detail) if detail else ''))


def load(p):
    with open(p) as f:
        return yaml.safe_load(f)


def pairing(tags, robot_yaml):
    GA._ROBOT_YAML = robot_yaml
    out = {}
    for tid, info in tags.items():
        if info.get('type') == 'WORK':
            out[int(tid)] = GA.ref_for_stop(info['zone'], GA.stop_pose(info, tid)[1])
    GA._ROBOT_YAML = None
    return out


def main():
    robot = load(os.path.join(NAV, 'config', 'robot.yaml'))
    # "the map on the floor" of 2026-12-29 morning = the OLD layout, kept as
    # map_layout_before_20261229.yaml, with a robot.yaml without per-tag columns
    old = load(os.path.join(NAV, 'config', 'map_layout_before_20261229.yaml'))['tags']
    old_robot = copy.deepcopy(robot)
    old_robot['robot']['stop_offset_by_tag'] = {}
    got = pairing(old, old_robot)
    bad = {t: (r, GA.LEGACY_REF_OF_TAG.get(t)) for t, r in got.items() if GA.LEGACY_REF_OF_TAG.get(t) != r}
    check('A the old layout: nearest-to-the-stop pairing = the 2026-09-08 id-range table for all %d WORK tags'
          % len(got), len(got) >= 26 and not bad, str(bad))

    new_map = os.path.join(NAV, 'config', 'map_new_layout.yaml')
    new = load(new_map)['tags']
    newr = copy.deepcopy(robot)
    newr['robot']['stop_offset_by_tag'] = dict(NL.build()[2])
    newr['robot']['tag_thickness'] = NL.TAG_THICKNESS_M
    newr['robot_camera']['ground_plane']['front_cam']['height_m'] = NL.LENS_HEIGHT_M
    want = {}
    with open(os.path.join(NL.DOC, '07_new_layout_tags.csv'), newline='') as f:
        for r in csv.DictReader(f):
            if r['type'] == 'WORK':
                want[int(r['id'])] = int(r['cross_tag'])
    got = pairing(new, newr)
    bad = {t: (got.get(t), w) for t, w in want.items() if got.get(t) != w}
    check('B1 new layout: pairing = the cross_tag column of 07_new_layout_tags.csv for all %d WORK tags' % len(want),
          len(want) == 39 and set(got) == set(want) and not bad, str(bad))
    check('B2 ... tag 109 (its own stop column, stop y +2.25) pairs with cross tag 2 like 106-108',
          got.get(109) == 2 and got.get(106) == 2 and got.get(105) == 1)

    def _tracked_state():
        return subprocess.run(['git', '-C', WS, 'status', '--porcelain', 'src/path_tag_locator/config',
                               'docs/all_tags_position.csv'], capture_output=True, text=True).stdout.strip() + '|' + \
            subprocess.run(['git', '-C', WS, 'diff', '--stat', '--', 'src/path_tag_locator/config',
                            'docs/all_tags_position.csv'], capture_output=True, text=True).stdout.strip()
    state_before = _tracked_state()
    d = tempfile.mkdtemp(prefix='calib_plan_new_')
    rp = os.path.join(d, 'robot.yaml')
    with open(rp, 'w') as f:
        yaml.safe_dump(newr, f)
    env = dict(os.environ, PYTHONPATH=os.pathsep.join(
        [os.path.join(PKG, 'src'), os.path.join(NAV, 'src'), os.environ.get('PYTHONPATH', '')]))
    r = subprocess.run([sys.executable, os.path.join(HERE, 'generate_calibration_artifacts.py'),
                        '--map', new_map, '--robot', rp, '--out-dir', d], capture_output=True, text=True, env=env)
    print('    ' + (r.stdout.strip().replace('\n', '\n    ') or r.stderr.strip()[-600:]))
    check('B3 the generator runs on the new layout into a temp dir', r.returncode == 0, r.stderr[-300:])
    if r.returncode == 0:
        p1 = load(os.path.join(d, 'calibration_plan_plate1.yaml'))['plan']
        p2 = load(os.path.join(d, 'calibration_plan_plate2.yaml'))['plan']
        check('B4 ... plate 1: 20 entries (100-119), plate 2: 19 (120-138), each with its pairing and a seed pose',
              [e['path_tag_id'] for e in p1] == list(range(100, 120))
              and [e['path_tag_id'] for e in p2] == list(range(120, 139))
              and all(e['ref_tag_id'] == want[e['path_tag_id']] and len(e['arm_view_tcp_mm_deg']) == 6 for e in p1 + p2))
        with open(os.path.join(d, 'all_tags_position.csv'), newline='') as f:
            rows = {int(x['tag_id']): x for x in csv.DictReader(f) if x['reach_flange_m']}
        reach = {t: float(x['reach_flange_m']) for t, x in rows.items() if t >= 100}
        worst = max(reach, key=reach.get)
        lim = GA.FLANGE_REACH_M - GA.REACH_MARGIN_M
        check('B5 ... every entry\'s flange reach is inside %.2f m (limit %.2f - margin)' % (lim, GA.FLANGE_REACH_M),
              len(reach) == 39 and reach[worst] <= lim,
              '%.3f .. %.3f m, longest at tag %d' % (min(reach.values()), reach[worst], worst))
        ends = {t: reach[t] for t in (100, 109, 110, 119, 120, 129, 138)}
        check('B6 ... the end stops (+-2.25, cross tag 1.05 m along the lane) included',
              all(v <= lim for v in ends.values()), ', '.join('%d: %.3f' % kv for kv in sorted(ends.items())))
        s109 = rows[109]
        check('B7 ... tag 109\'s seed is computed from its real stop pose (stop y +2250, not +2350)',
              abs(float(s109['stop_y_mm']) - 2250.0) < 0.5, s109['stop_y_mm'])
    check('B8 nothing under path_tag_locator/config or docs/all_tags_position.csv was written by that run',
          _tracked_state() == state_before)

    try:
        GA.ref_for_stop('B', 0.6)
        check('C a stop midway between two cross tags is refused', False)
    except SystemExit as e:
        check('C a stop midway between two cross tags is refused', 'midway' in str(e))

    print('\n%d/%d checks passed' % (N[0], N[0] + N[1]))
    sys.exit(1 if N[1] else 0)


if __name__ == '__main__':
    main()

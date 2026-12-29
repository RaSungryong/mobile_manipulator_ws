#!/usr/bin/env python3
"""Offline check: the tools that compute a base stop pose WITHOUT driving
follow the per-tag stop columns (tag layout O-32, 2026-12-29).

    python3 src/apriltag_nav/tools/check_stop_pose_tools.py

Five places used "base = tag - 0.55 m along the heading": map_stop_poses.py,
retarget_joint_paths.stop_poses_from_map, plate_calib.plan.stop_for_tag,
path_tag_locator's generate_calibration_artifacts.stop_pose and
robot_ui.tip_check.design_stop_pose. They now add
stop_columns.rest_fore_m(robot.yaml, tag). Checked here:

  A. shipped robot.yaml (empty table) on the map on the floor: every tool
     gives exactly the old arithmetic for every tag;
  B. the new layout (config/map_new_layout.yaml + its table + the 3 mm
     plate's lens height): every WORK tag, 109 included, lands on the design
     stop pose of 07_new_layout_tags.csv, and the dock node on the dock pose;
  C. control: the new map WITHOUT the table puts 109 100 mm off.

No ROS (missing ROS modules are stubbed). Tools whose imports are missing on this machine are reported as
SKIPPED, not passed.
"""
import copy
import csv
import math
import os
import subprocess
import sys
import tempfile

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)
WS = os.path.dirname(os.path.dirname(PKG))
sys.path.insert(0, os.path.join(PKG, 'src'))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(WS, 'src', 'path_tag_locator', 'src'))
sys.path.insert(0, os.path.join(WS, 'src', 'path_tag_locator', 'scripts'))
sys.path.insert(0, os.path.join(WS, 'src', 'robot_ui', 'src'))



class _Stub(object):
    """Stand-in for a ROS / message module this machine does not have: the
    two tools below import them at module level but the functions checked
    here never touch them."""
    def __getattr__(self, name):
        return _Stub()

    def __call__(self, *a, **k):
        return _Stub()


def _stub_missing(*names):
    import importlib
    for n in names:
        try:
            importlib.import_module(n)
        except Exception:
            parts = n.split('.')
            for i in range(1, len(parts) + 1):
                sys.modules.setdefault('.'.join(parts[:i]), _Stub())


_stub_missing('rospy', 'std_msgs.msg', 'std_srvs.srv', 'geometry_msgs.msg', 'sensor_msgs.msg', 'nav_msgs.msg',
              'robot_msgs.msg', 'robot_msgs.srv', 'cv_bridge', 'pandas')

from apriltag_nav import paths                               # noqa: E402
from apriltag_nav.stop_columns import rest_fore_m, px_per_m  # noqa: E402
import make_new_layout_map as G                              # noqa: E402

N_OK = N_FAIL = 0
SKIPPED = []


def check(name, ok, detail=''):
    global N_OK, N_FAIL
    N_OK += bool(ok)
    N_FAIL += (not ok)
    print('%s %s%s' % ('PASS' if ok else 'FAIL', name, ('  [%s]' % detail) if detail else ''))


def load(p):
    with open(p) as f:
        return yaml.safe_load(f)


# ROBOT / OLD_MAP = the OLD tag layout's pair: its map (kept as
# map_layout_before_20261229.yaml) and a robot.yaml without per-tag stop
# columns on 1 mm tags. SHIPPED = the files in use (the new layout since
# 2026-12-29).
SHIPPED = load(paths.CONFIG_PATH)
ROBOT = copy.deepcopy(SHIPPED)
ROBOT['robot']['stop_offset_by_tag'] = {}
ROBOT['robot']['tag_thickness'] = 0.001
ROBOT['robot_camera']['ground_plane']['front_cam']['height_m'] = 0.302
OLD_MAP_PATH = os.path.join(PKG, 'config', 'map_layout_before_20261229.yaml')
OLD_MAP = load(OLD_MAP_PATH)['tags']
NEW_MAP_PATH = os.path.join(PKG, 'config', 'map_new_layout.yaml')
NEW_MAP = load(NEW_MAP_PATH)['tags']
HEAD = {'A': 0.0, 'DOCK': 0.0, 'B': 90.0, 'D': 90.0, 'C': -90.0, 'E': -90.0}


def new_robot_yaml(with_table=True):
    """robot.yaml as it will be on the re-lay day."""
    r = copy.deepcopy(ROBOT)
    _, _, by_tag, _ = G.build()
    r['robot']['stop_offset_by_tag'] = dict(by_tag) if with_table else {}
    r['robot']['tag_thickness'] = G.TAG_THICKNESS_M
    r['robot_camera']['ground_plane']['front_cam']['height_m'] = G.LENS_HEIGHT_M
    r['robot']['robot_pose_use_tag_yaw'] = False
    return r


def design():
    out = {}
    with open(os.path.join(G.DOC, '07_new_layout_tags.csv'), newline='') as f:
        for r in csv.DictReader(f):
            out[int(r['id'])] = (float(r['stop_x_m']), float(r['stop_y_m']), float(r['heading_deg']))
    return out


def old_rule(tag):
    h = math.radians(HEAD[str(tag.get('zone', 'A'))])
    return float(tag['x']) - 0.55 * math.cos(h), float(tag['y']) - 0.55 * math.sin(h)


def run_map_stop_poses(map_path, robot_yaml, ids):
    d = tempfile.mkdtemp()
    rp, out = os.path.join(d, 'robot.yaml'), os.path.join(d, 'out.csv')
    with open(rp, 'w') as f:
        yaml.safe_dump(robot_yaml, f)
    r = subprocess.run([sys.executable, os.path.join(HERE, 'map_stop_poses.py'), '--map', map_path,
                        '--robot', rp, '--out', out, '--ids', ids], capture_output=True, text=True)
    if r.returncode != 0:
        raise RuntimeError(r.stderr[-400:] or r.stdout[-400:])
    with open(out, newline='') as f:
        return {int(x['tag_id']): (float(x['base_x_m']), float(x['base_y_m'])) for x in csv.DictReader(f)}


def worst(got, want, ids):
    w = max(ids, key=lambda t: math.hypot(got[t][0] - want[t][0], got[t][1] - want[t][1]))
    return math.hypot(got[w][0] - want[w][0], got[w][1] - want[w][1]) * 1000.0, w


def main():
    D = design()
    newr = new_robot_yaml()
    work_new = sorted(t for t, i in NEW_MAP.items() if i.get('type') == 'WORK')
    work_old = sorted(t for t, i in OLD_MAP.items() if i.get('zone') in ('B', 'C', 'D', 'E')
                      and 100 <= int(t) <= 199)

    # ---------------- 0. the helper ----------------
    check('0a robot.yaml without the table: no tag rests away from the lens (rest_fore_m 0 for every tag)',
          all(rest_fore_m(ROBOT, t) == 0.0 for t in list(OLD_MAP) + list(NEW_MAP)))
    check('0a2 robot.yaml as shipped (new layout applied 2026-12-29) = the re-lay-day config: same table, '
          'same px per metre', SHIPPED['robot']['stop_offset_by_tag'] == newr['robot']['stop_offset_by_tag']
          and abs(px_per_m(SHIPPED) - px_per_m(newr)) < 1e-9 and abs(rest_fore_m(SHIPPED, 109) - 0.100) < 3e-4,
          str(SHIPPED['robot']['stop_offset_by_tag']))
    check('0b re-lay day config: 109 rests 100 mm ahead, the dock node where the generator puts it, an ordinary work tag 0',
          abs(rest_fore_m(newr, 109) - 0.100) < 3e-4 and abs(rest_fore_m(newr, 590) - G.build()[3]) < 3e-4
          and rest_fore_m(newr, 105) == 0.0,
          '109 %.4f  590 %.4f  (%.1f px/m)' % (rest_fore_m(newr, 109), rest_fore_m(newr, 590), px_per_m(newr)))

    # ---------------- 1. map_stop_poses.py ----------------
    noyaw = copy.deepcopy(ROBOT)
    noyaw['robot']['robot_pose_use_tag_yaw'] = False
    got = run_map_stop_poses(OLD_MAP_PATH, noyaw, '100-599')
    want = {t: old_rule(OLD_MAP[t]) for t in got}
    mm, t = worst(got, want, list(got))
    check('1a map_stop_poses.py, old-layout config and map: = tag - 0.55 m for all %d tags' % len(got),
          mm < 0.06, 'worst %.3f mm (tag %d)' % (mm, t))
    got = run_map_stop_poses(NEW_MAP_PATH, newr, '100-599')
    mm, t = worst(got, D, work_new)
    check('1b ... new layout + table: every WORK tag on its design stop pose (109 included)',
          mm < 0.3 and 109 in got, 'worst %.2f mm (tag %d); 109 -> (%.4f, %.4f)' % ((mm, t) + got[109]))
    ent = [x for x in got if 500 <= x <= 507]
    mm, t = worst(got, D, ent)
    check('1c ... entry / exit tags 500-507 on their design stop poses', mm < 0.3, 'worst %.2f mm (tag %d)' % (mm, t))
    check('1d ... dock node 590 on the dock pose x %.3f' % G.DOCK_POSE_X,
          abs(got[590][0] - G.DOCK_POSE_X) < 3e-4 and abs(got[590][1] - NEW_MAP[500]['y']) < 1e-6, str(got[590]))
    ctl = run_map_stop_poses(NEW_MAP_PATH, new_robot_yaml(False), '100-199')
    off = math.hypot(ctl[109][0] - D[109][0], ctl[109][1] - D[109][1]) * 1000
    check('1e control: the same map WITHOUT the table puts 109 100 mm off its design stop pose',
          abs(off - 100.0) < 0.5, '%.1f mm' % off)

    # ---------------- 2. retarget_joint_paths.stop_poses_from_map ----------------
    try:
        import retarget_joint_paths as RJ
    except Exception as e:                       # pandas / task_manager not importable here
        RJ = None
        SKIPPED.append('retarget_joint_paths (%s: %s)' % (type(e).__name__, e))
    if RJ is not None:
        got = RJ.stop_poses_from_map(OLD_MAP_PATH, noyaw)
        mm, t = worst(got, {k: old_rule(OLD_MAP[k]) for k in got}, list(got))
        check('2a retarget_joint_paths.stop_poses_from_map, old-layout config: = tag - 0.55 m', mm < 1e-6,
              'worst %.4f mm' % mm)
        got = RJ.stop_poses_from_map(NEW_MAP_PATH, newr)
        mm, t = worst(got, D, work_new)
        check('2b ... new layout + table: WORK tags on their design stop poses', mm < 0.3,
              'worst %.2f mm (tag %d)' % (mm, t))

    # ---------------- 3. plate_calib.plan.stop_for_tag ----------------
    from apriltag_nav.plate_calib import plan as PL
    bad = []
    for t in work_old:
        i = OLD_MAP[t]
        h = 1.0 if i['zone'] in ('B', 'D') else -1.0
        old = round((float(i['y']) * 1000 - h * 550.0) / 100.0) * 100.0
        if PL.stop_for_tag(t, OLD_MAP, ROBOT).stop_y != old:
            bad.append((t, PL.stop_for_tag(t, OLD_MAP, ROBOT).stop_y, old))
    check('3a plate_calib stop_for_tag, old-layout config and map: stop y of all %d work tags as before '
          '(50 mm grid instead of 100)' % len(work_old), not bad, str(bad[:4]))
    bad = [(t, PL.stop_for_tag(t, NEW_MAP, newr).stop_y, D[t][1] * 1000) for t in work_new
           if abs(PL.stop_for_tag(t, NEW_MAP, newr).stop_y - D[t][1] * 1000) > 1e-6]
    check('3b ... new layout + table: stop y = the design stop y for all %d work tags (x50 stops, 109 at +2250)'
          % len(work_new), not bad and PL.stop_for_tag(109, NEW_MAP, newr).stop_y == 2250.0, str(bad[:4]))
    check('3c control: without the table 109 comes out at +2350',
          PL.stop_for_tag(109, NEW_MAP, new_robot_yaml(False)).stop_y == 2350.0,
          str(PL.stop_for_tag(109, NEW_MAP, new_robot_yaml(False)).stop_y))

    # ---------------- 4. generate_calibration_artifacts.stop_pose ----------------
    try:
        import generate_calibration_artifacts as GA
    except Exception as e:
        GA = None
        SKIPPED.append('generate_calibration_artifacts (%s: %s)' % (type(e).__name__, e))
    if GA is not None:
        GA._ROBOT_YAML = ROBOT
        bad = [t for t in work_old
               if math.hypot(*(a - b for a, b in zip(GA.stop_pose(OLD_MAP[t], t)[:2], old_rule(OLD_MAP[t])))) > 1e-9]
        check('4a generate_calibration_artifacts.stop_pose, old-layout config: = tag - 0.55 m', not bad, str(bad[:5]))
        GA._ROBOT_YAML = newr
        got = {t: GA.stop_pose(NEW_MAP[t], t)[:2] for t in work_new}
        mm, t = worst(got, D, work_new)
        check('4b ... new layout + table: WORK tags on their design stop poses', mm < 0.3,
              'worst %.2f mm (tag %d)' % (mm, t))
        GA._ROBOT_YAML = None

    # ---------------- 5. robot_ui.tip_check.design_stop_pose ----------------
    try:
        from robot_ui import tip_check as TC
    except Exception as e:
        TC = None
        SKIPPED.append('robot_ui.tip_check (%s: %s)' % (type(e).__name__, e))
    if TC is not None:
        def tc_pose(tag, map_path, robot_yaml):
            d = tempfile.mkdtemp()
            rp = os.path.join(d, 'robot.yaml')
            with open(rp, 'w') as f:
                yaml.safe_dump(robot_yaml, f)
            keep = (TC.paths.MAP_PATH, TC.paths.CONFIG_PATH)
            TC.paths.MAP_PATH, TC.paths.CONFIG_PATH = map_path, rp
            try:
                p = TC.design_stop_pose(tag)
            finally:
                TC.paths.MAP_PATH, TC.paths.CONFIG_PATH = keep
            return -p.y, -p.x          # the message's (x, y) = (-world y, -world x)
        some = [t for t in work_old if t in (102, 106, 115, 122)] or work_old[:3]
        bad = [t for t in some
               if math.hypot(*(a - b for a, b in zip(tc_pose(t, OLD_MAP_PATH, ROBOT), old_rule(OLD_MAP[t])))) > 1e-9]
        check('5a tip_check.design_stop_pose, old-layout config: = tag - 0.55 m', not bad, str(bad))
        got = {t: tc_pose(t, NEW_MAP_PATH, newr) for t in (105, 109, 112, 125, 133)}
        mm, t = worst(got, D, list(got))
        check('5b ... new layout + table: zone B / C / D / E tags and 109 on their design stop poses', mm < 0.3,
              'worst %.2f mm (tag %d)' % (mm, t))

    # ---------------- 6. the tip tour plugin's pairing and stop list ----------------
    try:
        import importlib.util
        spec = importlib.util.spec_from_file_location(
            'tip_touch_cross_tags', os.path.join(WS, 'src', 'robot_ui', 'plugins', 'tip_touch_cross_tags.py'))
        TP = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(TP)
    except Exception as e:
        TP = None
        SKIPPED.append('tip_touch_cross_tags plugin (%s: %s)' % (type(e).__name__, e))
    if TP is not None:
        def with_cfg(map_path, robot_yaml, fn):
            d = tempfile.mkdtemp()
            rp = os.path.join(d, 'robot.yaml')
            with open(rp, 'w') as f:
                yaml.safe_dump(robot_yaml, f)
            keep = (paths.MAP_PATH, paths.CONFIG_PATH)
            paths.MAP_PATH, paths.CONFIG_PATH = map_path, rp
            try:
                return fn()
            finally:
                paths.MAP_PATH, paths.CONFIG_PATH = keep
        legacy = {t: r for lo, hi, r in TP.LEGACY_PAIRING for t in range(lo, hi + 1)}
        tags_old = with_cfg(OLD_MAP_PATH, ROBOT, TP.stop_tags)
        pair_old = with_cfg(OLD_MAP_PATH, ROBOT, lambda: {t: TP.ref_for(t) for t in legacy})
        check('6a tip tour plugin, map on the floor: the same 22 stops (101-111, 114-124) and the same pairing as its '
              'old tables', tags_old == list(range(101, 112)) + list(range(114, 125)) and pair_old == legacy,
              str(tags_old))
        want = {}
        with open(os.path.join(G.DOC, '07_new_layout_tags.csv'), newline='') as f:
            for r in csv.DictReader(f):
                if r['zone'] in ('B', 'C') and r['type'] == 'WORK':
                    want[int(r['id'])] = int(r['cross_tag'])
        tags_new = with_cfg(NEW_MAP_PATH, newr, TP.stop_tags)
        pair_new = with_cfg(NEW_MAP_PATH, newr, lambda: {t: TP.ref_for(t) for t in want})
        check('6b ... new layout: 16 stops, 101-108 and 111-118 (the +-2.25 m end stops 100 / 109 / 110 / 119 left '
              'out, no zone D tag), pairing = the cross_tag column of the tag table',
              tags_new == list(range(101, 109)) + list(range(111, 119)) and pair_new == want, str(tags_new))
        try:
            with_cfg(NEW_MAP_PATH, newr, lambda: TP.ref_for(122))
            check('6c ... a plate-2 tag (122 is zone D in the new layout) is refused', False)
        except ValueError:
            check('6c ... a plate-2 tag (122 is zone D in the new layout) is refused', True)

    for s in SKIPPED:
        print('SKIPPED (cannot import on this machine): ' + s)
    print('\n%d/%d checks passed%s' % (N_OK, N_OK + N_FAIL, ', %d tool(s) skipped' % len(SKIPPED) if SKIPPED else ''))
    sys.exit(1 if N_FAIL else 0)


if __name__ == '__main__':
    main()

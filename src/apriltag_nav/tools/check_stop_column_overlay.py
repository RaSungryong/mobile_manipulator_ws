#!/usr/bin/env python3
"""Offline check of the per-tag stop lines on front_cam's overlay
(robot_camera_node.draw_overlay, 2026-12-24). No ROS, no camera.

    python3 src/apriltag_nav/tools/check_stop_column_overlay.py [out.png]

Renders the overlay for tags of the new layout and looks at the pixels: a
short solid line in the tag's own colour on the tag's own column, at the
tag's row; nothing new for a tag without an entry; the dock node's line in
a second colour on tag 500. With `out.png` the last picture is saved.
"""
import os
import sys
import types

import numpy as np

_TOOLS = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(_TOOLS, '..', 'src'))
sys.path.insert(0, os.path.join(_TOOLS, '..', 'scripts'))

rospy = types.ModuleType('rospy')
for lv in ('loginfo', 'logwarn', 'logerr', 'logdebug', 'logwarn_throttle', 'logerr_throttle'):
    setattr(rospy, lv, lambda *a, **k: None)
sys.modules['rospy'] = rospy
for name, attrs in (('sensor_msgs.msg', ('Image', 'CameraInfo')), ('std_srvs.srv', ('SetBool', 'SetBoolResponse')),
                    ('cv_bridge', ('CvBridge',)), ('dt_apriltags', ('Detector',)),
                    ('robot_msgs.msg', ('AprilTagDetection', 'AprilTagDetectionArray'))):
    parent = name.split('.')[0]
    sys.modules.setdefault(parent, types.ModuleType(parent))
    m = types.ModuleType(name)
    for a in attrs:
        setattr(m, a, type(a, (), {}))
    sys.modules[name] = m

import cv2                                   # noqa: E402
import yaml                                  # noqa: E402
import robot_camera_node as R                # noqa: E402
from apriltag_nav.stop_columns import StopColumns, load_view_nodes, overlay_lines, guide_lines  # noqa: E402
import make_new_layout_map as G              # noqa: E402

CFG = yaml.safe_load(open(os.path.join(_TOOLS, '..', 'config', 'robot.yaml')))['robot']
_t, _e, BY_TAG, _f = G.build()
FX, CX, CY, H = G.FRONT_CAM_FX, 638.2, 353.0, G.LENS_HEIGHT_M
PARAMS = (FX, FX, CX, CY)
NEW_MAP = os.path.join(_TOOLS, '..', 'config', 'map_new_layout.yaml')
OLD_MAP = os.path.join(_TOOLS, '..', 'config', 'map_layout_before_20261229.yaml')

checks = []


def check(name, cond, detail=''):
    checks.append(bool(cond))
    print(('PASS ' if cond else 'FAIL ') + name + (f'  [{detail}]' if detail else ''))


def det(tag_id, fore_m, right_m=0.0):
    cx, cy = CX + fore_m * FX / H, CY + right_m * FX / H
    s = 0.045 * FX / H
    c = [cx - s, cy - s, cx - s, cy + s, cx + s, cy + s, cx + s, cy - s]
    return types.SimpleNamespace(id=tag_id, center_x=cx, center_y=cy, corners=c, pose_x=fore_m, pose_y=right_m,
                                 pose_z=H)


def count(img, colour, col, row, half_w=1, half_h=20):
    x0, x1 = int(col) - half_w, int(col) + half_w + 1
    y0, y1 = int(row) - half_h, int(row) + half_h + 1
    patch = img[max(0, y0):y1, max(0, x0):x1]
    return int(np.sum(np.all(patch == np.array(colour, dtype=np.uint8), axis=2)))


def has_colour(img, colour):
    return int(np.sum(np.all(img == np.array(colour, dtype=np.uint8), axis=2)))


def main():
    frame = np.full((720, 1280, 3), 60, np.uint8)
    cols = {'FWD': 0.0, 'REV': 400.0, 'REV_skip': '500-599'}
    cfg = dict(CFG); cfg['stop_offset_by_tag'] = dict(BY_TAG)
    new = StopColumns(cfg)
    _n2t, t2n, prob = load_view_nodes(NEW_MAP)
    lines_new = lambda tid: overlay_lines(new, t2n, tid)             # noqa: E731
    shipped = StopColumns(dict(CFG, stop_offset_by_tag={}))      # the table off (the old layout's config)
    _o, t2n_old, _p = load_view_nodes(OLD_MAP)
    lines_shipped = lambda tid: overlay_lines(shipped, t2n_old, tid)  # noqa: E731

    check('a new map: the dock node 590 is read as a stop-pose node on tag 500, no problems',
          t2n == {500: [590]} and not prob, f'{t2n} {prob}')
    check('b empty table, the old map: no tag has a line of its own',
          all(lines_shipped(t) == [] for t in (100, 109, 400, 500, 501, 505, 508)) and t2n_old == {})

    # as shipped the picture is the one from before, pixel for pixel
    d = [det(109, 0.10), det(505, 0.162, 0.05)]
    a = R.draw_overlay(frame, d, 'front_cam', PARAMS, cols, ground_height=H)
    b = R.draw_overlay(frame, d, 'front_cam', PARAMS, cols, ground_height=H, tag_lines=lines_shipped)
    check('c with the table empty the overlay is the one from before, pixel for pixel', np.array_equal(a, b)
          and has_colour(a, R._STOP_TAG) == 0 and has_colour(a, R._STOP_NODE) == 0)

    # tag 109 a little short of its column: a short orange-red line at the tag's row
    d = [det(109, 0.13, -0.02)]
    img = R.draw_overlay(frame, d, 'front_cam', PARAMS, cols, ground_height=H, tag_lines=lines_new)
    col, row = CX + BY_TAG[109], d[0].center_y
    on = count(img, R._STOP_TAG, col, row)
    far = count(img, R._STOP_TAG, col, row + 250) + count(img, R._STOP_TAG, col, max(30, row - 250))
    check('d tag 109 in view: a solid line in the per-tag colour on ITS column at the tag\'s row',
          on >= 100, f'{on} px of the colour around the tag row')
    check('e ... and it is SHORT: nothing of that colour on the column 250 px above / below the tag', far == 0, str(far))
    check('f ... the general FWD / REV dashed columns are still drawn', has_colour(img, R._STOP_FWD) > 100
          and has_colour(img, R._STOP_REV) > 100)
    check('g ... no dock-colour line for a tag without a stop-pose node', has_colour(img, R._STOP_NODE) == 0)

    # an ordinary tag: nothing in either new colour
    img = R.draw_overlay(frame, [det(105, 0.05)], 'front_cam', PARAMS, cols, ground_height=H, tag_lines=lines_new)
    check('h tag 105 (no entry): no per-tag line', has_colour(img, R._STOP_TAG) == 0 and has_colour(img, R._STOP_NODE) == 0)

    # tag 500 half way between its two stop poses: both lines, two colours
    d = [det(500, 0.10)]
    img = R.draw_overlay(frame, d, 'front_cam', PARAMS, cols, ground_height=H, tag_lines=lines_new)
    row = d[0].center_y
    own = count(img, R._STOP_TAG, CX + BY_TAG[500], row)
    dock = count(img, R._STOP_NODE, CX + BY_TAG[590], row)
    cross = count(img, R._STOP_NODE, CX + BY_TAG[500], row) + count(img, R._STOP_TAG, CX + BY_TAG[590], row)
    check('i tag 500: its own line on its column AND the dock line on the dock column in the second colour',
          own >= 100 and dock >= 100 and cross == 0, f'own {own}, dock {dock}, crossed {cross}')

    # exit tag 505 on its column, the tag marker sits on the line
    d = [det(505, BY_TAG[505] * H / FX)]
    img = R.draw_overlay(frame, d, 'front_cam', PARAMS, cols, ground_height=H, tag_lines=lines_new)
    check('j tag 505 resting on its column: the line passes through the tag centre column',
          abs((CX + BY_TAG[505]) - d[0].center_x) < 0.5 and count(img, R._STOP_TAG, d[0].center_x, d[0].center_y - 60) >= 20)

    # ---- standing guides (2026-12-29): one dashed full-height line per distinct column, tag in view or not
    guides = guide_lines(new, _n2t)
    # 2026-12-29 (D-30): tag 500 shares the +30 mm line of the other entry tags
    want = [('500-504, 506', float(BY_TAG[501]), 'tag'),
            ('109', float(BY_TAG[109]), 'tag'), ('505, 507', float(BY_TAG[505]), 'tag'),
            ('590 dock (on 500)', float(BY_TAG[590]), 'node')]
    assert BY_TAG[500] == BY_TAG[501], BY_TAG
    check('k guide_lines: one guide per distinct column, tags sharing a column share it, the dock node its own',
          guides == want, str(guides))
    check('l empty table: no guides', guide_lines(shipped, {}) == [])
    img = R.draw_overlay(frame, [], 'front_cam', PARAMS, cols, ground_height=H, tag_lines=lines_new, tag_guides=guides)
    full = all(count(img, (R._STOP_NODE if kind == 'node' else R._STOP_TAG), CX + px, row, half_w=1, half_h=40) >= 20
               for _lab, px, kind in guides for row in (60, 360, 660))
    check('m NO tag in view: every guide is drawn top to bottom on its column in its colour (dock = second colour)',
          full and has_colour(img, R._STOP_NODE) > 200)
    plain = R.draw_overlay(frame, [], 'front_cam', PARAMS, cols, ground_height=H)
    check('n ... and without guides (overlay_stop_guides false / empty table) the empty-view picture is the old one',
          np.array_equal(plain, R.draw_overlay(frame, [], 'front_cam', PARAMS, cols, ground_height=H,
                                               tag_lines=lines_new, tag_guides=[]))
          and has_colour(plain, R._STOP_TAG) == 0)
    d = [det(109, 0.13, -0.02)]
    img = R.draw_overlay(frame, d, 'front_cam', PARAMS, cols, ground_height=H, tag_lines=lines_new, tag_guides=guides)
    col = CX + BY_TAG[109]
    at_tag = count(img, R._STOP_TAG, col, d[0].center_y, half_w=2, half_h=20)
    away = count(img, R._STOP_TAG, col, d[0].center_y + 250, half_w=2, half_h=20)
    check('o tag in view + guides: the short SOLID line still stands out on the thin dashed guide',
          at_tag >= 100 and 0 < away < at_tag / 2, f'{at_tag} px at the tag row, {away} px 250 px below')
    check('p the FWD / REV columns are still drawn with the guides', has_colour(img, R._STOP_FWD) > 100
          and has_colour(img, R._STOP_REV) > 100)

    if len(sys.argv) > 1:
        d = [det(500, 0.10, 0.03), det(109, 0.13, -0.12)]
        d[1].center_y -= 0  # same frame, two tags for the picture only
        cv2.imwrite(sys.argv[1], R.draw_overlay(frame, d, 'front_cam', PARAMS, cols, ground_height=H,
                                                tag_lines=lines_new, tag_guides=guides))
        print('saved', sys.argv[1])

    n = sum(1 for x in checks if not x)
    print(f'\n{len(checks) - n}/{len(checks)} checks passed')
    return 1 if n else 0


if __name__ == '__main__':
    sys.exit(main())

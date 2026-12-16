#!/usr/bin/env python3
"""Arrival deviation at the work tags, from the navigation records (2026-12-16, O-27).

Reads every log/apriltag_nav/nav_log/<day>/*.yaml, keeps the 'aligned' record that follows an
'arrival' record of the same tag (= the at-rest view after a real arrival, not a first-hop re-align)
at tags 100-125 on the FWD column, and turns front_cam's view (fore-aft, lateral, edge angle) into
the arm base position in the tag frame with calculate_robot_pose's arithmetic (lens 0.55 m ahead of
the base centre, arm base 0.099 m to the robot's right) and a tip point R m to the right of the arm
base. Prints the deviation from the mean of the same tag (and of the same tag and day).

    python3 docs/discussions/plate_manual_calibration/nav_arrival_deviation.py [YYYYMMDD]

Run from the workspace root. The argument is the first day to use (default 20260929: the day after
the heading-projected /robot_pose and the at-rest median align went in).
"""
import collections
import glob
import math
import os
import sys

import numpy as np
import yaml

ROOT = 'log/apriltag_nav/nav_log'
CAMERA_OFFSET = 0.55            # lens ahead of the base centre (robot.yaml camera_offset)
ARM_FWD, ARM_RIGHT = 0.0078, 0.0992   # arm base in the body frame (tf_chain.yaml T_ab2mb)
Loader = getattr(yaml, 'CSafeLoader', yaml.SafeLoader)


def load(root=ROOT):
    rows = []
    for f in sorted(glob.glob(root + '/*/*.yaml')):
        day = os.path.basename(os.path.dirname(f))
        try:
            d = yaml.load(open(f), Loader=Loader)
        except Exception as e:      # a record cut off by a kill
            print('unreadable', f, e)
            continue
        prev = None
        for r in (d or {}).get('records') or []:
            if r.get('stage') == 'aligned':
                p = prev if (prev and prev.get('stage') == 'arrival'
                             and prev.get('tag_id') == r.get('tag_id')) else None
                rows.append(dict(day=day, tag=r.get('tag_id'),
                                 fore=r['tag_pose_m'][0], lat=r['tag_pose_m'][1],
                                 yaw=r.get('tag_edge_yaw_error_deg'), passes=r.get('align_passes'),
                                 accepted=r.get('align_residual_accepted'), arrived=p is not None,
                                 direction=(p or {}).get('direction'), via=(p or {}).get('via')))
            prev = r
    return rows


def geom(r, reach):
    """Arm base and tip in the tag frame: X along the lane (forward), -Y toward the plate."""
    a = math.radians(r['yaw'])
    u = np.array([math.cos(a), math.sin(a)])        # body forward
    rt = np.array([math.sin(a), -math.cos(a)])      # body right
    cam = -r['fore'] * u - r['lat'] * rt
    arm = cam - CAMERA_OFFSET * u + ARM_FWD * u + ARM_RIGHT * rt
    return arm, arm + reach * rt


NAMES = ['lens fore-aft mm', 'lens lateral mm', 'yaw deg', 'ARM BASE across(x) mm',
         'ARM BASE along(y) mm', 'tip R0.7 across mm', 'tip R0.7 along mm', 'tip R1.0 across mm',
         'tip R1.0 along mm']


def cols(r):
    arm, t7 = geom(r, 0.7)
    _, t10 = geom(r, 1.0)
    return [r['fore'] * 1e3, r['lat'] * 1e3, r['yaw'], -arm[1] * 1e3, arm[0] * 1e3,
            -t7[1] * 1e3, t7[0] * 1e3, -t10[1] * 1e3, t10[0] * 1e3]


def demean(rows, key, minn=3):
    g = collections.defaultdict(list)
    for r in rows:
        g[key(r)].append(cols(r))
    out = [np.array(v) - np.array(v).mean(0) for v in g.values() if len(v) >= minn]
    return np.vstack(out), len(out)


def main():
    since = sys.argv[1] if len(sys.argv) > 1 else '20260929'
    rows = [r for r in load() if 100 <= r['tag'] <= 125 and r['arrived'] and r['day'] >= since
            and abs(r['fore']) < 0.03 and not r['via']]
    print('since %s: %d arrivals on the FWD column at work tags, %d tags, %d days' % (
        since, len(rows), len({r['tag'] for r in rows}), len({r['day'] for r in rows})))
    for label, key in (('tag (all days pooled)', lambda r: r['tag']),
                       ('tag and day', lambda r: (r['tag'], r['day']))):
        D, ng = demean(rows, key)
        print('\n== deviation from the mean of the same %s: n=%d in %d groups' % (label, len(D), ng))
        print('%-24s %6s %6s %6s   %s' % ('', 'sd', 'p95|.|', 'max|.|', 'within'))
        for i, n in enumerate(NAMES):
            x = D[:, i]
            th = (0.05, 0.1, 0.2) if 'deg' in n else (1, 2, 3)
            print('%-24s %6.2f %6.2f %6.2f   ' % (n, x.std(ddof=1), np.percentile(abs(x), 95),
                                                 abs(x).max())
                  + '  '.join('<=%g: %3.0f%%' % (t, 100 * np.mean(abs(x) <= t)) for t in th))
        for reach, i in ((0.7, 5), (1.0, 7)):
            nrm = np.hypot(D[:, i], D[:, i + 1])
            print('tip R%.1f |xy| mm          rms %.2f  p95 %.2f  max %.2f   <=1: %.0f%%  <=2: %.0f%%'
                  '  <=3: %.0f%%' % (reach, math.sqrt((nrm ** 2).mean()), np.percentile(nrm, 95),
                                     nrm.max(), 100 * np.mean(nrm <= 1), 100 * np.mean(nrm <= 2),
                                     100 * np.mean(nrm <= 3)))
        print('corr(lens lateral, yaw) = %.2f' % np.corrcoef(D[:, 1], D[:, 2])[0, 1])
    A = np.array([cols(r) for r in rows])
    print('\n== raw values (no mean removed)')
    for i in (0, 1, 2):
        x = A[:, i]
        print('%-24s mean %+.2f sd %.2f  p95|.| %.2f max %.2f' % (
            NAMES[i], x.mean(), x.std(ddof=1), np.percentile(abs(x), 95), abs(x).max()))
    y = abs(A[:, 2])
    print('|yaw| <=0.05: %.0f%%  <=0.1: %.0f%%  <=0.2: %.0f%%  >0.2: %.0f%%' % tuple(
        100 * np.mean(c) for c in (y <= .05, y <= .1, y <= .2, y > .2)))
    print('align passes:', dict(collections.Counter(r['passes'] for r in rows)),
          ' residual accepted:', sum(1 for r in rows if r['accepted']))


if __name__ == '__main__':
    main()

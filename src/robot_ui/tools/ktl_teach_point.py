#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Store the arm's CURRENT pose as a taught point of KTL item 1 (P1 / P2).

    source devel/setup.bash
    python3 src/robot_ui/tools/ktl_teach_point.py P1            # teach
    python3 src/robot_ui/tools/ktl_teach_point.py --show        # list what is stored

Before running it: the base stands at rest on one of the item's stop tags
(105 / 106) after a GOTO, front_cam sees that tag, and the arm has been
jogged to the pose hand_cam should measure from (the fixed tag for this
point in its view). The tool only LISTENS (/arm/state, /robot_pose,
/lifter/state, /front_cam + /hand_cam tag detections) and writes
config/ktl_tcp_points.yaml through robot_ui.ktl_test.teach_point — the
pose is stored as a WORLD pose of the flange, so the run can reproduce it
from the other stop too.

The base pose is the median of mobile_node's live /robot_pose over ~2 s
(the arrival message is not latched; at rest the live value is the same
computation on the same view).
"""
import argparse
import json
import math
import sys
import time

import rospy
from std_msgs.msg import String

from robot_msgs.msg import AprilTagDetectionArray, ArmState, Pose2DWithFlag

from robot_ui import ktl_test as K
from robot_ui.tip_check import HOME_JOINT_TOL_DEG, home_joints_deg

MARKERS = {'P1': 25, 'P2': 26}
STOPS = (105, 106)


def _median(v):
    s = sorted(v)
    n = len(s)
    return s[n // 2] if n % 2 else 0.5 * (s[n // 2 - 1] + s[n // 2])


def show():
    pts = K.load_tcp_points()
    if not pts:
        print(f'no taught points ({K.TCP_POINTS_PATH})')
        return 0
    print(K.TCP_POINTS_PATH)
    for name, e in sorted(pts.items()):
        m = e.get('marker') or {}
        print(f"  {name}: taught {e.get('taught')} at stop {e.get('stop_tag')}, lift "
              f"{e.get('lift_mm')} mm, flange reading {e.get('tcp_reading_arm')}, "
              f"joint offsets {'applied' if e.get('joint_offsets_applied') else 'NOT applied'}"
              + (f", tag {m.get('id')} at ({m.get('x_mm')}, {m.get('y_mm')}) mm, range "
                 f"{m.get('range_mm')} mm" if m else ', no tag seen at teaching'))
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('name', nargs='?', help='P1 or P2')
    ap.add_argument('--show', action='store_true', help='list the stored points and exit')
    ap.add_argument('--marker', type=int, default=None, help='tag id fixed under this point '
                    '(default P1: 25, P2: 26)')
    ap.add_argument('--tag-size', type=float, default=0.060, help='side of that tag [m]')
    ap.add_argument('--any-stop', action='store_true', help='accept a stop tag other than 105 / 106')
    ap.add_argument('--no-marker', action='store_true', help='store the pose although hand_cam '
                    'does not see the tag')
    ap.add_argument('--seconds', type=float, default=2.0, help='listening time')
    a = ap.parse_args()
    if a.show or not a.name:
        return show()
    name = a.name.upper()
    marker_id = a.marker if a.marker is not None else MARKERS.get(name)

    rospy.init_node('ktl_teach_point', anonymous=True, disable_signals=True)
    arm, poses, lift, front, hand = [], [], [], [], []
    subs = [
        rospy.Subscriber('/arm/state', ArmState, lambda m: arm.append(m), queue_size=5),
        rospy.Subscriber('/robot_pose', Pose2DWithFlag, lambda m: poses.append(m), queue_size=20),
        rospy.Subscriber('/lifter/state', String, lambda m: lift.append(m.data), queue_size=2),
        rospy.Subscriber('/front_cam/tag_detections', AprilTagDetectionArray,
                         lambda m: front.append(m), queue_size=5),
        rospy.Subscriber('/hand_cam/tag_detections', AprilTagDetectionArray,
                         lambda m: hand.append(m), queue_size=20),
    ]
    time.sleep(max(1.0, a.seconds) + 0.5)
    for s in subs:
        s.unregister()

    def fail(why):
        print(f'NOT stored: {why}')
        return 1

    valid = [m for m in arm if m.pose_valid]
    if len(valid) < 3:
        return fail(f'/arm/state gave {len(valid)} valid message(s) — is arm_node running?')
    j0, j1 = list(valid[0].joints[:6]), list(valid[-1].joints[:6])
    if max(abs(x - y) for x, y in zip(j0, j1)) > 0.02:
        return fail('the arm is moving')
    st = valid[-1]
    tcp, joints = list(st.tcp_pose[:6]), list(st.joints[:6])
    if max(abs(x - y) for x, y in zip(joints, home_joints_deg())) <= HOME_JOINT_TOL_DEG:
        return fail('the arm is at the home pose — jog it to the measuring pose first')

    if len(poses) < 5:
        return fail(f'/robot_pose gave {len(poses)} message(s) — mobile_node sends it only once '
                    'it has seen a map tag; GOTO the stop tag first')
    ids = sorted(set(int(p.id) for p in poses))
    if len(ids) != 1:
        return fail(f'/robot_pose changed its tag during the listen ({ids}) — is the base moving?')
    tag = ids[0]
    if tag not in STOPS and not a.any_stop:
        return fail(f'the base is on tag {tag}, not one of {STOPS} (--any-stop to accept)')
    xs, ys, ths = [p.x for p in poses], [p.y for p in poses], [p.theta for p in poses]
    if max(xs) - min(xs) > 0.002 or max(ys) - min(ys) > 0.002 or max(ths) - min(ths) > 0.2:
        return fail('/robot_pose is not steady '
                    f'(x {1000 * (max(xs) - min(xs)):.1f} mm, y {1000 * (max(ys) - min(ys)):.1f} mm, '
                    f'theta {max(ths) - min(ths):.2f} deg over the listen) — is the base at rest?')
    seen_front = set(int(d.id) for m in front for d in m.detections)
    if tag not in seen_front:
        return fail(f'front_cam does not see tag {tag} (sees {sorted(seen_front)}) — the pose '
                    'would be an odometry estimate; GOTO the tag again')
    pose = {'x': _median(xs), 'y': _median(ys), 'theta': _median(ths), 'id': tag}

    height = None
    for raw in reversed(lift):
        try:
            height = json.loads(raw).get('height_mm')
        except Exception:
            height = None
        if height is not None:
            break
    if height is None:
        return fail('lift height unknown (/lifter/state has no height_mm)')

    marker = None
    if marker_id is not None:
        scale, cfg = K.hand_cam_scale(a.tag_size)
        hits = [d for m in hand for d in m.detections if int(d.id) == int(marker_id)]
        if hits:
            marker = {'id': int(marker_id), 'tag_size_m': a.tag_size,
                      'x_mm': round(1000 * scale * _median([d.pose_x for d in hits]), 2),
                      'y_mm': round(1000 * scale * _median([d.pose_y for d in hits]), 2),
                      'range_mm': round(1000 * scale * _median([d.pose_z for d in hits]), 1),
                      'frames': len(hits)}
        else:
            others = sorted(set(int(d.id) for m in hand for d in m.detections))
            if not a.no_marker:
                return fail(f'hand_cam does not see tag {marker_id} (sees {others}; '
                            f'{len(hand)} detection frames) — place the tag in view, or '
                            '--no-marker to store the pose anyway')

    e = K.teach_point(name, tcp, joints, pose, float(height) / 1000.0, marker,
                      pose_source='live /robot_pose, median of %d' % len(poses))
    print(f'{name} stored in {K.TCP_POINTS_PATH}')
    print(f"  stop tag {tag}: robot pose x {pose['x']:.4f} y {pose['y']:.4f} theta "
          f"{pose['theta']:.3f} deg, lift {float(height):.1f} mm")
    print(f'  flange reading (arm frame) {[round(v, 2) for v in tcp]}')
    print(f'  joints {[round(v, 3) for v in joints]}')
    reach = math.hypot(tcp[0], tcp[1])
    print(f'  flange reach {reach:.0f} mm, z {tcp[2]:.0f} mm; joint offsets '
          f"{'applied (physical pose stored)' if e['joint_offsets_applied'] else 'NOT loaded'}")
    if marker:
        print(f"  hand_cam: tag {marker['id']} at ({marker['x_mm']:+.1f}, {marker['y_mm']:+.1f}) mm, "
              f"range {marker['range_mm']:.0f} mm ({marker['frames']} frames)")
        if math.hypot(marker['x_mm'], marker['y_mm']) > 0.25 * marker['range_mm']:
            print('  ! the tag is far from the image centre — little room for the view to move')
    else:
        print('  hand_cam: tag not seen (stored without it)')
    return 0


if __name__ == '__main__':
    sys.exit(main())

#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""READ-ONLY live check of the plate calibration's inputs (stack running).

Publishes nothing and calls no service: it only listens to /arm/state,
/arm/standoff_state and /front_cam/tag_detections, through the same
BridgeRig code the calibration uses, and reports

    * the arm: where it is (home / ready / tool-down), joint noise at rest
    * the sensor: rate, a reading taken by BridgeRig.read() (median of fresh
      values with the joints checked before and after), what an out-of-range
      value looks like
    * front_cam: the at-rest view of the tag under the lens (D-27), twice,
      and how much two reads differ (the resume tolerance is 0.5 mm / 0.05 deg)

    python3 src/robot_ui/tools/plate_calib_live_check.py [--tag N] [--seconds 5]
"""
import argparse
import json
import os
import sys
import threading
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'src'))
# A shell that has not sourced <ws>/devel/setup.bash has ROS but not this
# workspace's packages (robot_msgs, apriltag_nav): add the devel space.
_DEVEL = os.path.abspath(os.path.join(HERE, '..', '..', '..', 'devel', 'lib', 'python3', 'dist-packages'))
if os.path.isdir(_DEVEL) and _DEVEL not in sys.path:
    sys.path.insert(1, _DEVEL)

import rospy                                             # noqa: E402
from robot_msgs.msg import ArmState                      # noqa: E402
from std_msgs.msg import String                          # noqa: E402

from apriltag_nav import tf_chain                        # noqa: E402
from apriltag_nav.plate_calib import plan as pl          # noqa: E402
from robot_ui import plate_calib_rig as rg               # noqa: E402
from robot_ui import tip_check as tc                     # noqa: E402
from robot_ui.plugin_runner import PluginContext         # noqa: E402
from robot_ui.signals import Signal                      # noqa: E402


class ListenOnly(object):
    """The two bridge signals BridgeRig listens to, and nothing that commands."""

    def __init__(self):
        self.arm_state, self.standoff_state = Signal('arm_state'), Signal('standoff_state')
        self.n_arm, self.n_sensor, self.raws = 0, 0, []
        self.joints = []
        rospy.Subscriber('/arm/state', ArmState, self._arm, queue_size=1)
        rospy.Subscriber('/arm/standoff_state', String, self._sensor, queue_size=20)

    def _arm(self, m):
        self.n_arm += 1
        if m.pose_valid:
            self.joints.append(list(m.joints))
        self.arm_state.emit(dict(joints=list(m.joints), tcp_pose=list(m.tcp_pose), pose_valid=m.pose_valid, busy=m.busy))

    def _sensor(self, m):
        try:
            s = json.loads(m.data)
        except Exception:
            return
        self.n_sensor += 1
        self.raws.append((s.get('raw_mm'), s.get('valid'), s.get('side')))
        self.standoff_state.emit(s)

    def cached_states(self):
        return {}

    def __getattr__(self, name):                     # anything that would command the robot
        raise AttributeError('ListenOnly has no %s: this tool commands nothing' % name)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--tag', type=int, default=None, help='drive tag to plan for (default: the tag front_cam sees, else 106)')
    ap.add_argument('--seconds', type=float, default=5.0)
    a = ap.parse_args()
    rospy.init_node('plate_calib_live_check', anonymous=True, disable_signals=True)
    bridge = ListenOnly()
    front = rg.FrontCamView()
    print('listening for %.0f s ...' % a.seconds)
    time.sleep(a.seconds)
    seen = sorted(set(int(d.id) for _, m in list(front._frames) for d in m.detections))
    tag = a.tag if a.tag is not None else next((t for t in seen if 100 <= t <= 150), 106)
    print('front_cam: %d frames, tags in view %s' % (len(front._frames), seen))

    print('\n/arm/state: %.1f Hz' % (bridge.n_arm / a.seconds))
    if bridge.joints:
        J = np.array(bridge.joints)
        print('  joints (deg) %s' % np.round(J[-1], 4).tolist())
        print('  spread at rest over %d states: %s deg (the reading rule allows %.3f)'
              % (len(J), np.round(np.ptp(J, axis=0), 5).tolist(), rg.RigOptions.joint_tol_deg))
    else:
        print('  NO valid pose received')

    print('\n/arm/standoff_state: %.1f Hz' % (bridge.n_sensor / a.seconds))
    valid = [r for r, v, _ in bridge.raws if v]
    other = sorted(set((round(r), s) for r, v, s in bridge.raws if not v and r is not None))
    if valid:
        print('  in range: %d values, median %+.4f mm, min %+.4f, max %+.4f' % (len(valid), np.median(valid), min(valid), max(valid)))
    if other:
        print('  out of range: %d values, as %s' % (len(bridge.raws) - len(valid), other))

    try:
        plan = pl.plan_for_tag(tag)
    except Exception as e:
        print('\ntag %s: %s' % (tag, e))
        return 1
    ctx = PluginContext(bridge, lambda s: print('  ' + s), threading.Event())
    rig = rg.BridgeRig(ctx, plan, tc.design_stop_pose(tag), 0.0, True, tf_chain.tip_offset_mm())
    time.sleep(0.5)
    print('\nBridgeRig (tag %d, design stop pose; nothing is commanded):' % tag)
    print('  sensor_alive(): %s' % rig.sensor_alive())
    kind, flange = rig.where()
    print('  where(): %s%s' % (kind, '' if flange is None else ', flange %s mm' % np.round(flange, 1).tolist()))
    try:
        t0 = time.time()
        joints, raw, side = rig.read()
        print('  read(): side %s, raw %s, %.2f s  [%s]' % (side, raw, time.time() - t0, rig.last_read_note))
    except Exception as e:
        print('  read() raised %s: %s' % (type(e).__name__, e))
    x, y = plan.surface[0]
    tip = rig.to_arm([x, y, 0.0])
    print('  first surface point plate (%+.0f, %+.0f) -> tip arm %s mm (nominal plan %s)'
          % (x, y, np.round(tip, 1).tolist(), np.round(plan.stop.to_arm([x, y, 0.0]), 1).tolist()))
    rig.close()

    vtag = tag if tag in seen or not seen else seen[0]      # the view itself can be checked on any tag in sight
    print('\nfront_cam at-rest view of tag %d (twice):' % vtag)
    v1 = front.view(vtag, 15, 4.0)
    v2 = front.view(vtag, 15, 4.0)
    print('  %s\n  %s' % (v1, v2))
    if v1 and v2:
        print('  difference: fore %+.3f mm, lateral %+.3f mm, angle %+.4f deg (resume tolerance 0.5 mm / 0.05 deg)'
              % (v2['fore_mm'] - v1['fore_mm'], v2['lateral_mm'] - v1['lateral_mm'], v2['angle_deg'] - v1['angle_deg']))
    front.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())

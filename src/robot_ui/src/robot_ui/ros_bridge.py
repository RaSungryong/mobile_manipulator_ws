#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
RosBridge — the ONLY place in robot_ui that talks to ROS.

This file is the architectural boundary, not a convenience wrapper. The UI this
package replaces held a pypylon camera, a pyrealsense2 pipeline, a Fairino RPC
connection and a pyserial handle in the GUI process, which made it a second
owner of four devices that already have owners here. Running both at once meant
fighting for the arm and the camera with nothing in either process aware of it.

So: no other module in robot_ui may import rospy, and this module may not
import a UI toolkit (neither PyQt nor tornado — it serves both the desktop
window and the web server, 2026-09-15). If a new capability needs a device,
it gets a topic or a service on the owner node — it does not get a direct
handle here.

Threading
---------
rospy callbacks arrive on rospy's own threads. Every inbound message is
re-emitted on a `robot_ui.signals.Signal`, SYNCHRONOUSLY on that thread; the
consumer marshals onto its own thread (MainWindow: one pyqtSignal; the web
server: tornado add_callback). Nothing in this file touches a widget or a
socket.

Outbound service calls BLOCK. Call them from a worker thread (see
main_window.CallWorker), never straight from a button handler, or the window
freezes for the duration — a Basler capture is seconds and a MoveCart longer.

Motion completion
-----------------
/arm/move_cart and /arm/jog_cmd are fire-and-forget topics; completion arrives
as ArmState.motion_seq advancing. `wait_for_motion()` implements that wait the
way MobileClient does: read the seq BEFORE publishing, then wait for something
strictly newer. A stale pre-command state cannot satisfy it.
"""

import json
import threading

import rospy
from cv_bridge import CvBridge
from robot_ui.signals import Signal

from sensor_msgs.msg import BatteryState, Image
from std_msgs.msg import Bool, Float32, String
from std_srvs.srv import Trigger, SetBool

from robot_msgs.msg import AprilTagDetectionArray, ArmState, Pose2DWithFlag
from robot_msgs.srv import CaptureImages, PredictRa


# Live-stream cameras. The Basler is deliberately NOT here — basler_camera_node
# keeps it Close()d between captures (heat, sensor lifetime, and the VISION lamp
# must only be lit while the shutter is open), so /basler/image_raw carries the
# last captured frame rather than a stream. See preview_* below.
STREAM_CAMERAS = {
    'front_cam': '/front_cam/color/image_raw',
    'side_cam': '/side_cam/color/image_raw',
    'hand_cam': '/hand_cam/color/image_raw',
}
# robot_camera_node's annotated frame per camera: amber crosshair on the
# optical axis, and per tag its ID, px + bearing offset from the crosshair,
# rpy / tilt / range. Rendered by the node ONLY while something subscribes,
# so showing it costs nothing when the box is unticked. The UI subscribes to
# either this or the raw stream per camera — never both (see
# set_stream_source), so a camera pane is one subscription either way.
OVERLAY_TOPICS = {name: f'/{name}/tag_overlay' for name in STREAM_CAMERAS}

ARM_AXES = ('x', 'y', 'z', 'rx', 'ry', 'rz')
# Joint names in the Fairino joint-vector order (j1 = base), as arm_node's
# /arm/jog_joint spells them and as both UI fronts label their columns.
ARM_JOINTS = ('j1', 'j2', 'j3', 'j4', 'j5', 'j6')


class RosBridge:
    """Consumer-facing view of the robot. Owns no device; calls the nodes
    that do. Toolkit-free since 2026-09-15: the outputs below are
    `robot_ui.signals.Signal`s, emitted synchronously on rospy's callback
    threads — the Qt window marshals them onto its GUI thread, the web
    server onto its IO loop. (They were pyqtSignals on a QObject before,
    which made a web UI impossible without a Qt event loop.)"""

    # Names of every output; each becomes a Signal attribute in __init__.
    #   image_received(name, bgr)      per frame, per camera
    #   tag_ids(camera, [ids])         per detection frame
    #   everything else(value)         a dict / bool / str
    SIGNALS = (
        'image_received',
        'arm_state',
        'task_state',
        'task_list',        # /task_list: registered tasks (latched)
        'lift_state',
        'mobile_state',
        'battery_state',
        'estop_state',
        'camera_state',
        'lamp_state',       # /camera/lamp_state: VISION lamp on (latched)
        'calib_progress',
        'handeye_progress',  # /handeye_calib/progress (sweep events)
        'scan_progress',    # /arm/scan_progress events (per point)
        'standoff_state',   # /arm/standoff_state: live Keyence standoff
        'collect_state',    # /arm/collect_state: Ra collection mode (latched)
        'step_state',       # /arm/step_state: step evaluation mode (latched)
        'ra_model_state',   # /arm/ra_model_state: auto | flat | curved (latched)
        'tag_ids',          # (camera, [tag ids in latest frame])
        'log',
    )
    # The subset that is STATE (latest value cached, replayed to a late
    # consumer). Event streams and images are deliberately not in it.
    STATE_SIGNALS = (
        'arm_state', 'task_state', 'task_list', 'lift_state',
        'mobile_state', 'battery_state', 'estop_state', 'camera_state',
        'lamp_state', 'standoff_state', 'collect_state', 'step_state',
        'ra_model_state',
    )

    def __init__(self, node_name='robot_ui', init_node=True):
        for name in self.SIGNALS:
            setattr(self, name, Signal(name))
        if init_node:
            # disable_signals: Qt owns SIGINT here, otherwise rospy's handler
            # and Qt's race on Ctrl-C and the window survives a "shutdown".
            rospy.init_node(node_name, anonymous=False, disable_signals=True)

        self._bridge = CvBridge()

        # Cleared first thing in shutdown(). rospy delivers callbacks on its own
        # threads and keeps doing so after the consumer has begun tearing
        # itself down (a Qt window being destroyed, a web server closing its
        # sockets); emitting into it then raises — once per frame, from three
        # cameras. Unregistering is not enough on its own: messages already
        # handed to a callback thread still arrive.
        self._alive = True

        # Every subscriber, so shutdown() can unregister all of them. Keeping
        # only the image ones (as an earlier version did) left the state and
        # battery subscriptions firing into the same destroyed object.
        self._subs = []

        # Last value emitted on each state signal, keyed by signal NAME, so
        # replay() / cached_states() can re-send it.
        #
        # ⚠️ THIS IS WHAT MAKES LATCHED TOPICS WORK. Subscriptions are created
        # here in __init__, but a consumer (MainWindow) connects its slots
        # afterwards — so a latched topic's retained message is emitted into
        # nothing and is gone: latched means "delivered once on connect", not
        # "redelivered later". /task_state and /camera/state are both latched
        # one-shots, and both were silently missing from the window until it
        # happened to change. A periodic topic like /lifter/state hides the
        # same bug by arriving again 500 ms later.
        self._cache = {}

        # Latest arm state, plus an Event so wait_for_motion() can block on a
        # change instead of polling.
        self._arm_lock = threading.Lock()
        self._arm_latest = None
        self._arm_event = threading.Event()
        # Latest /mobile/state dict, for wait_for_mobile().
        self._mobile_lock = threading.Lock()
        self._mobile_latest = None

        # ---------- publishers ----------
        self._pub_task_cmd = rospy.Publisher('/task_command', String,
                                             queue_size=10)
        self._pub_arm_move = rospy.Publisher('/arm/move_cart', String,
                                             queue_size=1)
        self._pub_arm_jog = rospy.Publisher('/arm/jog_cmd', String,
                                            queue_size=1)
        self._pub_arm_move_joint = rospy.Publisher('/arm/move_joint', String,
                                                   queue_size=1)
        self._pub_arm_jog_joint = rospy.Publisher('/arm/jog_joint', String,
                                                  queue_size=1)
        self._pub_arm_cancel = rospy.Publisher('/arm/cancel', Bool,
                                               queue_size=1)
        self._pub_arm_standoff = rospy.Publisher('/arm/standoff', String,
                                                 queue_size=1)
        # Ra data collection mode (2026-10-06): the per-point pause switch
        # and the release carrying the hand-measured Ra.
        self._pub_arm_collect_mode = rospy.Publisher('/arm/collect_mode', Bool,
                                                     queue_size=1)
        self._pub_arm_scan_continue = rospy.Publisher('/arm/scan_continue', String,
                                                      queue_size=4)
        self._pub_arm_collect_save = rospy.Publisher('/arm/collect_save', String,
                                                      queue_size=4)
        self._pub_arm_collect_config = rospy.Publisher('/arm/collect_config', String,
                                                       queue_size=1)
        # Step evaluation mode (2026-11-13): one work point per Next,
        # capture + Ra on Estimate.
        self._pub_arm_step_mode = rospy.Publisher('/arm/step_mode', Bool, queue_size=1)
        self._pub_arm_step_cmd = rospy.Publisher('/arm/step_cmd', String, queue_size=4)
        self._pub_arm_ra_model = rospy.Publisher('/arm/ra_model', String, queue_size=1)
        self._pub_cam_active = rospy.Publisher('/camera/set_active', Bool,
                                               queue_size=1)
        self._pub_cam_lamp = rospy.Publisher('/camera/set_lamp', Bool,
                                             queue_size=1)
        self._pub_lift_mm = rospy.Publisher('/lifter/height_cmd', Float32,
                                            queue_size=1)
        self._pub_mobile_move = rospy.Publisher('/mobile/move_cmd', String,
                                                queue_size=1)

        # ---------- subscribers ----------
        # queue_size=1 + a large buff_size on the image topics on purpose: for
        # a live view the newest frame is the only one that matters, and the
        # default 64 kB buffer fragments 720p frames badly enough to look like
        # packet loss.
        # One subscription per tag camera, raw OR overlay; the overlay is the
        # default because the operator is usually checking what the detector
        # sees. set_stream_source() swaps it live.
        self._stream_subs = {}
        self._stream_overlay = {}
        for name in STREAM_CAMERAS:
            self._subscribe_stream(name, overlay=True)
        self._sub('/basler/image_raw', Image, self._cb_image,
                  callback_args='basler', queue_size=1, buff_size=2 ** 24)

        self._sub('/arm/state', ArmState, self._cb_arm, queue_size=1)
        self._sub('/task_state', String, self._cb_json,
                  callback_args=self.task_state, queue_size=5)
        # The registered tasks (name, mode, tags, point counts), published by
        # task_executor from the path-data files in task/csv. Latched, cached
        # and replayed like /task_state, so the Task tab's list is never a
        # hard-coded copy of TASK_DEFS again.
        self._sub('/task_list', String, self._cb_json,
                  callback_args=self.task_list, queue_size=1)
        self._sub('/lifter/state', String, self._cb_json,
                  callback_args=self.lift_state, queue_size=1)
        self._sub('/mobile/state', String, self._cb_mobile, queue_size=1)
        self._sub('/camera/state', String, self._cb_camera_state, queue_size=1)
        self._sub('/camera/lamp_state', Bool, self._cb_lamp_state, queue_size=1)
        self._sub('/bms/state', BatteryState, self._cb_battery, queue_size=1)
        self._sub('/safety/estop', Bool, self._cb_estop, queue_size=1)
        # Per-tag status lines from a running calibration session. Larger
        # queue than the periodic states: entries can complete in bursts and
        # every one matters in the log. Deliberately NOT routed through
        # _cb_json/_emit: the cache+replay machinery exists for latched
        # STATE topics, and replaying the last per-tag event to a late
        # consumer would look like a live session.
        self._sub('/map_calibrator/progress', String,
                  self._cb_calib_progress, queue_size=64)
        self._sub('/handeye_calib/progress', String,
                  self._cb_handeye_progress, queue_size=64)
        # Per-point events from a running scan (arm_node / ArmController):
        # start, move, done, failed, finished. Same event-stream treatment
        # as the calibration progress — not cached, not replayed.
        self._sub('/arm/scan_progress', String,
                  self._cb_scan_progress, queue_size=64)
        # Live Keyence standoff as arm_node interprets it (raw reading,
        # perpendicular standoff, error vs the target, out-of-range side).
        # Periodic like /lifter/state, so cached + replayed.
        self._sub('/arm/standoff_state', String, self._cb_json,
                  callback_args=self.standoff_state, queue_size=1)
        # Collect mode state (latched by arm_node): enabled, waiting point,
        # its image names, counts. Cached + replayed like the others.
        self._sub('/arm/collect_state', String, self._cb_json,
                  callback_args=self.collect_state, queue_size=1)
        self._sub('/arm/step_state', String, self._cb_json,
                  callback_args=self.step_state, queue_size=1)
        self._sub('/arm/ra_model_state', String, self._cb_json,
                  callback_args=self.ra_model_state, queue_size=1)
        # Latest tag detections per camera, for scripts that need to ask
        # "what does the hand cam see right now" (e.g. the cross-tag
        # survey). Snapshot store only — no signal, poll via
        # latest_detections().
        self._det_lock = threading.Lock()
        self._det_latest = {}
        # Latest /robot_pose (mobile_node, once per tag arrival — after the
        # stop align, at rest), for scripts that put the arm at a WORLD
        # point through transform_world_to_arm the way a pose-mode scan
        # does (plugins/tip_over_ref_tag.py). Not latched upstream, so it is
        # kept here from the moment the bridge exists; snapshot only, no
        # signal — poll via robot_pose_snapshot() and check `id`/`stamp`.
        self._pose_lock = threading.Lock()
        self._pose_latest = None        # last flag-True (arrival) pose
        self._pose_live = None          # last flag-False (live stream) pose, 2026-09-28
        self._sub('/robot_pose', Pose2DWithFlag, self._cb_robot_pose,
                  queue_size=1)
        for cam in STREAM_CAMERAS:
            self._sub(f'/{cam}/tag_detections', AprilTagDetectionArray,
                      self._cb_detections, callback_args=cam, queue_size=1)

    def _sub(self, topic, msg_type, callback, **kwargs):
        sub = rospy.Subscriber(topic, msg_type, callback, **kwargs)
        self._subs.append(sub)
        return sub

    def _subscribe_stream(self, name, overlay):
        old = self._stream_subs.pop(name, None)
        if old is not None:
            try:
                old.unregister()
            except Exception:
                pass
            if old in self._subs:
                self._subs.remove(old)
        topic = OVERLAY_TOPICS[name] if overlay else STREAM_CAMERAS[name]
        # queue_size=1 + a large buff_size on purpose: for a live view the
        # newest frame is the only one that matters, and the default 64 kB
        # buffer fragments 720p frames badly enough to look like packet loss.
        self._stream_subs[name] = self._sub(
            topic, Image, self._cb_image, callback_args=name,
            queue_size=1, buff_size=2 ** 24)
        self._stream_overlay[name] = bool(overlay)
        return topic

    def set_stream_source(self, name, overlay):
        """Show one tag camera as the detector's annotated overlay (True) or
        the raw colour stream (False). (ok, message)."""
        if name not in STREAM_CAMERAS:
            return False, f'unknown camera {name}'
        if self._stream_overlay.get(name) == bool(overlay):
            return True, f'{name} already on {"overlay" if overlay else "raw"}'
        topic = self._subscribe_stream(name, overlay)
        return True, f'{name} <- {topic}'

    def replay(self):
        """Re-emit the latest value of every cached state signal.

        Call this once after connecting slots. It is what recovers the retained
        message of a latched topic, and it also means a window populates the
        moment it is built instead of waiting for the next periodic update.

        Images are deliberately not cached or replayed: they are large, and a
        live camera sends another one within ~33 ms anyway.
        """
        for name, value in list(self._cache.items()):
            try:
                getattr(self, name).emit(value)
            except Exception:
                pass

    def cached_states(self):
        """{signal name: latest value} for every state signal seen so far —
        what a NEW web client is sent on connect (the web server's
        replay())."""
        return dict(self._cache)

    def _emit(self, signal, value):
        """Emit and remember, so replay() can re-send it to a later consumer."""
        self._cache[signal.name] = value
        signal.emit(value)

    # ==========================================================
    # INBOUND
    # ==========================================================
    @staticmethod
    def _decode_hint(msg):
        """Keep mono frames mono; normalise everything else to bgr8.

        Asking cv_bridge for bgr8 unconditionally would widen the wrist
        camera's mono8 back to three identical channels in this process —
        undoing the 3x saving the node just made, 40 MB per frame, on the GUI
        thread's data path. 'passthrough' is only safe because it is applied
        exclusively to mono8; for colour topics it would hand back whatever
        channel order the publisher chose and the reds and blues would swap.
        """
        return 'passthrough' if msg.encoding == 'mono8' else 'bgr8'

    def _cb_image(self, msg, name):
        if not self._alive:
            return
        try:
            bgr = self._bridge.imgmsg_to_cv2(
                msg, desired_encoding=self._decode_hint(msg))
        except Exception as e:
            rospy.logwarn_throttle(10.0, f'[UI] {name} image convert failed: {e}')
            return
        # .copy() because cv_bridge can hand back a view onto the message
        # buffer, which rospy is free to reuse once this callback returns.
        self.image_received.emit(name, bgr.copy())

    def _cb_arm(self, msg):
        if not self._alive:
            return
        state = {
            'state': msg.state,
            'busy': msg.busy,
            'tcp_pose': list(msg.tcp_pose),
            'pose_valid': msg.pose_valid,
            'joints': list(msg.joints),
            'motion_seq': int(msg.motion_seq),
            'result_message': msg.result_message,
            'result_success': msg.result_success,
            # Link / RPC health (2026-10-06); getattr so a robot_msgs built
            # before the fields existed still works.
            'link_iface': getattr(msg, 'link_iface', ''),
            'link_up': bool(getattr(msg, 'link_up', True)),
            'link_down_count': int(getattr(msg, 'link_down_count', 0)),
            'rpc_stalled': bool(getattr(msg, 'rpc_stalled', False)),
            'rpc_stall_count': int(getattr(msg, 'rpc_stall_count', 0)),
            'rpc_last_stall': getattr(msg, 'rpc_last_stall', ''),
        }
        with self._arm_lock:
            self._arm_latest = state
        self._arm_event.set()
        self._emit(self.arm_state, state)

    def _cb_json(self, msg, signal):
        if not self._alive:
            return
        try:
            self._emit(signal, json.loads(msg.data))
        except Exception as e:
            rospy.logwarn_throttle(10.0, f'[UI] bad JSON state: {e}')

    def _cb_mobile(self, msg):
        if not self._alive:
            return
        try:
            state = json.loads(msg.data)
        except Exception as e:
            rospy.logwarn_throttle(10.0, f'[UI] bad /mobile/state JSON: {e}')
            return
        with self._mobile_lock:
            self._mobile_latest = state
        self._emit(self.mobile_state, state)

    def _cb_robot_pose(self, msg):
        if not self._alive:
            return
        d = {
            'x': float(msg.x), 'y': float(msg.y),
            'theta': float(msg.theta), 'id': int(msg.id),
            'flag': bool(msg.flag),
            'stamp': msg.header.stamp.to_sec(),
        }
        with self._pose_lock:
            # flag True = the at-rest arrival pose (what tip_check and the
            # arm use); flag False = mobile_node's live stream (2026-09-28),
            # kept separately so a live estimate never poses as a stop pose.
            if d['flag']:
                self._pose_latest = d
            else:
                self._pose_live = d

    def robot_pose_snapshot(self):
        """Latest ARRIVAL /robot_pose (flag True) as a dict (x, y [m]
        manipulator frame, theta [deg], id = the tag it was computed from,
        stamp), or None before the first arrival since this bridge started.
        The live stream is robot_pose_live()."""
        with self._pose_lock:
            return dict(self._pose_latest) if self._pose_latest else None

    def robot_pose_live(self):
        """Latest LIVE /robot_pose (flag False, ~10 Hz from mobile_node) as
        the same dict, or None before the first one."""
        with self._pose_lock:
            return dict(self._pose_live) if self._pose_live else None

    def _cb_camera_state(self, msg):
        if not self._alive:
            return
        self._emit(self.camera_state, msg.data)

    def _cb_lamp_state(self, msg):
        if not self._alive:
            return
        self._emit(self.lamp_state, bool(msg.data))

    def _cb_calib_progress(self, msg):
        """Event stream, not state: emit without caching (see subscriber)."""
        if not self._alive:
            return
        try:
            self.calib_progress.emit(json.loads(msg.data))
        except Exception as e:
            rospy.logwarn_throttle(10.0, f'[UI] bad calib progress: {e}')

    def _cb_handeye_progress(self, msg):
        """Event stream (see _cb_calib_progress)."""
        if not self._alive:
            return
        try:
            self.handeye_progress.emit(json.loads(msg.data))
        except Exception as e:
            rospy.logwarn_throttle(10.0, f'[UI] bad handeye progress: {e}')

    def _cb_scan_progress(self, msg):
        """Event stream (see _cb_calib_progress)."""
        if not self._alive:
            return
        try:
            self.scan_progress.emit(json.loads(msg.data))
        except Exception as e:
            rospy.logwarn_throttle(10.0, f'[UI] bad scan progress: {e}')

    def _cb_battery(self, msg):
        if not self._alive:
            return
        self._emit(self.battery_state, {
            'percentage': float(msg.percentage) * 100.0,
            'voltage': float(msg.voltage),
            'current': float(msg.current),
            'temperature': float(msg.temperature),
        })

    def _cb_estop(self, msg):
        if not self._alive:
            return
        self._emit(self.estop_state, bool(msg.data))

    # ==========================================================
    # ARM — manual teaching
    # ==========================================================
    def arm_seq(self):
        with self._arm_lock:
            return self._arm_latest['motion_seq'] if self._arm_latest else 0

    def arm_snapshot(self):
        with self._arm_lock:
            return dict(self._arm_latest) if self._arm_latest else None

    def wait_for_motion(self, since_seq, timeout=60.0):
        """Block until arm motion_seq passes `since_seq`. Returns (ok, message).

        Read `since_seq` with arm_seq() BEFORE publishing the command. Waiting
        for "seq != what I last saw" instead would be satisfied by a state
        message already in flight when the command went out.
        """
        deadline = rospy.get_time() + timeout
        while not rospy.is_shutdown():
            with self._arm_lock:
                latest = self._arm_latest
            if latest and latest['motion_seq'] > since_seq:
                return latest['result_success'], latest['result_message']
            if rospy.get_time() > deadline:
                return False, f'timed out after {timeout:.0f}s waiting for arm'
            self._arm_event.clear()
            # Wake on either a new state or the deadline, whichever is first.
            self._arm_event.wait(timeout=0.1)
        return False, 'shutting down'

    def arm_move_cart(self, pose, vel=30.0, acc=50.0, timeout=60.0,
                      linear=True, physical=False):
        """Absolute Cartesian move. Blocks until arm_node reports completion.

        ``linear=True`` (default, what the UI's MOVE button sends) = MoveL,
        a straight TCP path; ``linear=False`` = MoveCart, joint-interpolated
        to the same endpoint — for a big repositioning move (see
        ArmController.move_cart: MoveL crawls or times out when the path
        reorients the wrist). ``physical=True`` = an ABSOLUTE target, the
        joint zero offsets applied on the command side (2026-09-28); the
        UI's MOVE sends readings and leaves it False."""
        if len(pose) != 6:
            return False, 'pose needs 6 values [x y z rx ry rz]'
        seq = self.arm_seq()
        self._pub_arm_move.publish(String(json.dumps(
            {'pose': [float(v) for v in pose], 'vel': vel, 'acc': acc,
             'linear': bool(linear), 'physical': bool(physical)})))
        return self.wait_for_motion(seq, timeout)

    def arm_jog(self, axis, delta, vel=30.0, acc=50.0, timeout=30.0):
        """Incremental move on one Cartesian axis. Blocks until complete."""
        if axis not in ARM_AXES:
            return False, f'unknown axis {axis}'
        seq = self.arm_seq()
        self._pub_arm_jog.publish(String(json.dumps(
            {'axis': axis, 'delta': float(delta), 'vel': vel, 'acc': acc})))
        return self.wait_for_motion(seq, timeout)

    def arm_move_joint(self, joints, vel=30.0, acc=50.0, timeout=60.0):
        """Absolute joint move (MoveJ to [j1..j6] deg). Blocks until arm_node
        reports completion, motion_seq-based like arm_move_cart."""
        if len(joints) != 6:
            return False, 'joints needs 6 values [j1 .. j6]'
        seq = self.arm_seq()
        self._pub_arm_move_joint.publish(String(json.dumps(
            {'joints': [float(v) for v in joints], 'vel': vel, 'acc': acc})))
        return self.wait_for_motion(seq, timeout)

    def arm_jog_joint(self, joint, delta, vel=30.0, acc=50.0, timeout=30.0):
        """Incremental move of ONE joint by `delta` deg. Blocks until complete."""
        if joint not in ARM_JOINTS:
            return False, f'unknown joint {joint}'
        seq = self.arm_seq()
        self._pub_arm_jog_joint.publish(String(json.dumps(
            {'joint': joint, 'delta': float(delta), 'vel': vel, 'acc': acc})))
        return self.wait_for_motion(seq, timeout)

    def arm_home(self, timeout=60.0):
        return self._call_trigger('/arm/move_home', timeout)

    def arm_reset_error(self, timeout=15.0):
        """Clear the arm controller's latched error (joint limit, collision
        stop) without moving — /arm/reset_error. Recovery is then: jog the
        offending joint back inward, then arm home."""
        return self._call_trigger('/arm/reset_error', timeout)

    def arm_standoff(self, target_mm=None, timeout=120.0):
        """Keyence-closed standoff correction from the current pose: arm_node
        runs the scan's own loop (fresh median readings, capped approach
        steps, travel budget) toward target_mm (None = the configured
        target). Blocks until arm_node reports completion; cancel with
        arm_cancel(). Returns (converged, message)."""
        seq = self.arm_seq()
        req = {} if target_mm is None else {'target_mm': float(target_mm)}
        self._pub_arm_standoff.publish(String(json.dumps(req)))
        return self.wait_for_motion(seq, timeout)

    def arm_cancel(self):
        """Abort whatever the arm is doing. Deliberately not a service call.

        A stop must not queue behind the motion it is aborting, and must not
        block if arm_node is wedged — a rospy service call has no in-flight
        timeout and would hang the GUI thread forever.
        """
        self._pub_arm_cancel.publish(Bool(True))
        self.log.emit('[UI] arm cancel published')

    def set_collect_mode(self, on):
        """Ra data collection: pause after every scanned point of a TASK
        (tool retreated) until scan_continue(). Takes effect at the next
        scanned point; /arm/collect_state reports the truth back."""
        self._pub_arm_collect_mode.publish(Bool(bool(on)))
        self.log.emit(f'[UI] collect mode <- {"on" if on else "off"}')

    def set_collect_config(self, cfg):
        """mode ('pause' | 'mark'), batch_size, retreat_mm, mark_retreat_mm,
        mark_dwell_s — any subset; arm_node validates and reports the
        result on /arm/collect_state."""
        self._pub_arm_collect_config.publish(String(json.dumps(dict(cfg or {}))))
        self.log.emit(f'[UI] collect config <- {json.dumps(dict(cfg or {}))}')

    def scan_continue(self, ra=None, readings=None, note='', skip=False, points=None):
        """Release the stop the collect mode is waiting on. pause mode:
        `points` = [{group_id, point_id, readings | ra, note, skip}, ...]
        (one row per waiting point; a one-point batch also takes the flat
        ra / readings / skip); mark mode: anything releases it. Fire-and-
        forget like arm_cancel: arm_node logs a refusal when nothing is
        waiting, /arm/collect_state shows the result (n_recorded / last)."""
        req = {'note': str(note or ''), 'skip': bool(skip)}
        if points is not None:
            req['points'] = [dict(p) for p in points]
        if ra is not None:
            req['ra'] = float(ra)
        if readings:
            req['readings'] = [float(v) for v in readings]
        self._pub_arm_scan_continue.publish(String(json.dumps(req)))
        self.log.emit('[UI] scan_continue <- ' + ('skip' if skip else json.dumps(
            {k: v for k, v in req.items() if k in ('ra', 'readings', 'points')})))

    def set_step_mode(self, on):
        """Step evaluation: the next TASK scan moves one work point per
        step_cmd('next') and captures + scores only on step_cmd('estimate').
        /arm/step_state reports the truth back."""
        self._pub_arm_step_mode.publish(Bool(bool(on)))
        self.log.emit(f'[UI] step mode <- {"on" if on else "off"}')

    def set_ra_model(self, choice):
        """'auto' | 'flat' | 'curved' -> /arm/ra_model: which Ra model scores
        the frames (auto = the split scan model, flat = ra_flat_only, curved =
        ra_curved_only). arm_node loads it and reports the truth — or why it
        refused — on /arm/ra_model_state; inference_node follows that."""
        self._pub_arm_ra_model.publish(String(str(choice)))
        self.log.emit(f'[UI] Ra model <- {choice}')

    def step_cmd(self, cmd):
        """'next' | 'estimate' -> /arm/step_cmd. Fire-and-forget; arm_node
        logs a refusal when no step stop waits."""
        self._pub_arm_step_cmd.publish(String(json.dumps({'cmd': str(cmd)})))
        self.log.emit(f'[UI] step <- {cmd}')

    def collect_save(self, points, note=''):
        """Write the Ra typed so far at an entry stop into the run's measured
        CSV WITHOUT releasing it (/arm/collect_save, 2026-10-07 evening):
        `points` = [{group_id, point_id, readings | ra, note, skip}, ...], any
        subset of the waiting batch. Fire-and-forget; /arm/collect_state
        carries `saved` (per point) and `n_saved` back."""
        req = {'note': str(note or ''), 'points': [dict(p) for p in points or []]}
        self._pub_arm_collect_save.publish(String(json.dumps(req)))
        self.log.emit(f'[UI] collect_save <- {len(req["points"])} point(s)')

    # ==========================================================
    # CAMERA + INFERENCE
    # ==========================================================
    def set_vision_lamp(self, on):
        """Ask basler_camera_node to HOLD the VISION lamp on (or release it).

        Same ownership rule as set_camera_active: the node drives the relay,
        opens the device for the hold, and drops the hold the moment the
        device closes (idle, release, shutdown). /camera/lamp_state reports
        the truth back; the UI checkbox follows that, not its own click.
        """
        self._pub_cam_lamp.publish(Bool(bool(on)))
        self.log.emit(f'[UI] VISION lamp hold {"on" if on else "off"} requested')

    def set_camera_active(self, active):
        """Ask basler_camera_node to hold the device open (or release it).

        This is how the UI gets a Basler preview without becoming a second
        owner: the node still opens, closes and lamps the camera, it is merely
        told not to close between the frames the preview is grabbing.
        """
        self._pub_cam_active.publish(Bool(bool(active)))

    def capture(self, num_samples=1, delay_between_s=-1.0, use_vision_led=True,
                timeout=30.0):
        """Grab frames through the owner node. Returns (ok, message, [bgr]).

        BLOCKS — call from a worker thread. The reply carries the frames, so a
        captured frame can never be paired with a stale preview frame.
        """
        try:
            rospy.wait_for_service('/camera/capture', timeout=5.0)
            proxy = rospy.ServiceProxy('/camera/capture', CaptureImages)
            resp = proxy(int(num_samples), float(delay_between_s),
                         bool(use_vision_led))
        except Exception as e:
            return False, f'capture failed: {e}', []

        frames = []
        for img in resp.images:
            try:
                frames.append(self._bridge.imgmsg_to_cv2(
                    img, desired_encoding=self._decode_hint(img)).copy())
            except Exception as e:
                rospy.logwarn(f'[UI] capture frame convert failed: {e}')
        return resp.success, resp.message, frames

    def predict_ra(self, bgr, tag='', timeout=30.0):
        """Score one frame through inference_node. Returns a result dict.

        BLOCKS — call from a worker thread. The UI must not load a model of its
        own; inference_node holds the only resident copy.
        """
        try:
            rospy.wait_for_service('/inference/predict', timeout=5.0)
            proxy = rospy.ServiceProxy('/inference/predict', PredictRa)
            # Ship whatever we hold. A mono frame stays 1 channel on the wire;
            # inference_node asks cv_bridge for bgr8 and RaPredictor's model
            # input is bit-identical either way (verified, max |diff| = 0.0).
            encoding = 'mono8' if bgr.ndim == 2 else 'bgr8'
            msg = self._bridge.cv2_to_imgmsg(bgr, encoding=encoding)
            resp = proxy(msg, str(tag))
        except Exception as e:
            return {'success': False, 'message': f'inference failed: {e}',
                    'ra': float('nan'), 'models': [], 'elapsed_s': 0.0,
                    'tag': tag}
        return {
            'success': resp.success,
            'message': resp.message,
            'ra': float(resp.ra),
            'models': list(zip(resp.model_names, [float(v) for v in resp.ra_values])),
            'elapsed_s': float(resp.elapsed_s),
            'tag': resp.tag,
        }

    def set_stream_camera_enabled(self, name, enabled):
        """Turn one tag camera's detector and vendor stream on or off."""
        return self._call_setbool(f'/robot_camera/{name}/set_enabled', enabled)

    # ==========================================================
    # LIFT / BASE / TASKS
    # ==========================================================
    def lift_goto_mm(self, mm):
        """Fire-and-forget. Watch /lifter/state for arrival.

        ⚠️ This is /lifter/*, the guarded interface. Never publish to /lift/*,
        which is the raw navifra driver with no soft limit and no origin check
        — the two topic names differ by one character.
        """
        self._pub_lift_mm.publish(Float32(float(mm)))

    def lift_home(self, timeout=140.0):
        return self._call_trigger('/lifter/home', timeout)

    def lift_stop(self):
        return self._call_trigger('/lifter/stop', 5.0)

    def mobile_stop(self):
        """EMERGENCY latch on mobile_node — needs mobile_clear_stop() after."""
        return self._call_trigger('/mobile/stop', 5.0)

    def mobile_cancel(self):
        """Preempt stop: zero velocity, no emergency latch."""
        return self._call_trigger('/mobile/cancel', 5.0)

    def mobile_clear_stop(self):
        return self._call_trigger('/mobile/clear_stop', 5.0)

    # ---- manual relative moves (odometry-closed, no tag) ----
    # Same completion model as move_to_tag in MobileClient: mobile_node
    # stamps every finished move with an incrementing `seq`; read it BEFORE
    # publishing and wait for it to advance. /mobile/state is a periodic
    # 5 Hz topic; _cb_mobile keeps the latest dict for the poll below.

    def mobile_snapshot(self):
        with self._mobile_lock:
            return dict(self._mobile_latest) if self._mobile_latest else None

    def mobile_seq(self):
        st = self.mobile_snapshot()
        return int(st.get('seq', 0)) if st else 0

    def wait_for_mobile(self, since_seq, timeout=120.0, ack_timeout=5.0):
        """Block until mobile_node's seq passes `since_seq`. (ok, message)."""
        # Phase 1: did the node pick it up? Either it went busy, or it
        # already finished (seq advanced).
        deadline = rospy.get_time() + ack_timeout
        while not rospy.is_shutdown() and self._alive:
            st = self.mobile_snapshot()
            if st and (st.get('busy') or st.get('seq', 0) > since_seq):
                break
            if rospy.get_time() > deadline:
                return False, (f'mobile_node never acknowledged within '
                               f'{ack_timeout:.0f}s — is it running?')
            rospy.sleep(0.05)
        # Phase 2: completion.
        deadline = rospy.get_time() + timeout
        while not rospy.is_shutdown() and self._alive:
            st = self.mobile_snapshot()
            if st and st.get('seq', 0) > since_seq:
                res = st.get('result') or {}
                return bool(res.get('ok')), str(res.get('message', ''))
            if rospy.get_time() > deadline:
                return False, f'timed out after {timeout:.0f}s waiting for base'
            rospy.sleep(0.05)
        return False, 'shutting down'

    def mobile_drive(self, distance_m, speed=None, timeout=120.0):
        """Drive the base `distance_m` along body X (negative = reverse).
        Blocks until mobile_node reports completion. (ok, message)."""
        if self.mobile_snapshot() is None:
            return False, 'no /mobile/state — is mobile_node running?'
        seq = self.mobile_seq()
        req = {'type': 'move', 'distance_m': float(distance_m)}
        if speed:
            req['speed'] = float(speed)
        self._pub_mobile_move.publish(String(json.dumps(req)))
        self.log.emit(f'[UI] /mobile/move_cmd <- {json.dumps(req)}')
        return self.wait_for_mobile(seq, timeout)

    def mobile_pivot(self, angle_deg, speed=None, timeout=120.0):
        """Pivot the base in place by `angle_deg` (positive = CCW / left).
        Blocks until mobile_node reports completion. (ok, message)."""
        if self.mobile_snapshot() is None:
            return False, 'no /mobile/state — is mobile_node running?'
        seq = self.mobile_seq()
        req = {'type': 'pivot', 'angle_deg': float(angle_deg)}
        if speed:
            req['speed'] = float(speed)
        self._pub_mobile_move.publish(String(json.dumps(req)))
        self.log.emit(f'[UI] /mobile/move_cmd <- {json.dumps(req)}')
        return self.wait_for_mobile(seq, timeout)

    def mobile_speed_test(self, speed, max_distance_m, accel=None, decel=None,
                          hold_s=0.0, timeout=90.0):
        """KTL top-speed run through mobile_node (/mobile/move_cmd type
        speed_test, apriltag_nav/speed_test.py): straight, accelerates until
        the MEASURED speed reaches `speed`, decelerates, stops. Blocks until
        the base is at rest. Returns (ok, message, detail) — detail is
        mobile_node's result['speed_test'] dict ({} when none came back)."""
        if self.mobile_snapshot() is None:
            return False, 'no /mobile/state — is mobile_node running?', {}
        seq = self.mobile_seq()
        req = {'type': 'speed_test', 'speed': float(speed),
               'max_distance_m': float(max_distance_m)}
        if accel:
            req['accel'] = float(accel)
        if decel:
            req['decel'] = float(decel)
        if hold_s:
            req['hold_s'] = float(hold_s)
        self._pub_mobile_move.publish(String(json.dumps(req)))
        self.log.emit(f'[UI] /mobile/move_cmd <- {json.dumps(req)}')
        ok, message = self.wait_for_mobile(seq, timeout)
        res = (self.mobile_snapshot() or {}).get('result') or {}
        detail = res.get('speed_test') if res.get('seq', 0) > seq else None
        return ok, message, dict(detail or {})

    def send_task_command(self, command):
        """Publish a line to /task_command (TASK / GOTO / STOP / STATE)."""
        text = str(command).strip()
        if not text:
            return False
        self._pub_task_cmd.publish(String(text))
        self.log.emit(f'[UI] /task_command <- {text}')
        return True

    # ==========================================================
    # TAG-MAP CALIBRATION (path_tag_locator nodes)
    # ==========================================================
    # These nodes are NOT part of mobile_manipulator.launch — run
    # `roslaunch path_tag_locator path_tag_locator.launch` alongside the
    # stack first, or every call below fails with a wait_for_service
    # timeout. Progress arrives on the calib_progress signal.
    # ⚠️ A calibration session drives the base through /mobile/goto_tag —
    # do not send TASK/GOTO while one is running.

    def _cb_detections(self, msg, cam):
        if not self._alive:
            return
        with self._det_lock:
            self._det_latest[cam] = msg
        # Small list at frame rate — cheap enough to hand to the GUI thread
        # directly; the window shows it under the camera pane.
        self.tag_ids.emit(cam, [int(d.id) for d in msg.detections])

    def latest_detections(self, cam='hand_cam', max_age_s=1.0):
        """Fresh detections of one camera as a list of dicts (id,
        pose_x/y/z, center, yaw); [] if none/stale."""
        with self._det_lock:
            msg = self._det_latest.get(cam)
        if msg is None:
            return []
        if (rospy.Time.now() - msg.header.stamp).to_sec() > max_age_s:
            return []
        return [{'id': d.id, 'pose_x': d.pose_x, 'pose_y': d.pose_y,
                 'pose_z': d.pose_z, 'center_x': d.center_x,
                 'center_y': d.center_y, 'yaw': d.yaw}
                for d in msg.detections]

    def calib_nodes_online(self):
        """Fast master-registry check (no service call): are the
        path_tag_locator nodes up? They are NOT part of the main launch —
        `roslaunch path_tag_locator path_tag_locator.launch` runs them.
        Cheap enough for a periodic UI poll."""
        try:
            import rosgraph
            master = rosgraph.Master('/robot_ui')
            master.lookupService('/map_calibrator/run_calibration')
            return True
        except Exception:
            return False

    _CALIB_HINT = (' — is `roslaunch path_tag_locator '
                   'path_tag_locator.launch` running? (not part of the '
                   'main launch)')

    def locate_path_tag(self, tag_b_id=-1, auto_align=False,
                        initial_tcp=None):
        """One LocatePathTag call. BLOCKS (unbounded, like every ROS1
        service proxy here) — call from a worker thread.

        Returns a dict: success/message plus position_m + rpy_deg on
        success. tag_b_id -1 uses locator.yaml's default tag.
        """
        try:
            from path_tag_locator.srv import LocatePathTag
        except ImportError as e:
            return {'success': False,
                    'message': f'path_tag_locator not built: {e}'}
        try:
            rospy.wait_for_service('/path_tag_locator/locate_path_tag',
                                   timeout=5.0)
            proxy = rospy.ServiceProxy('/path_tag_locator/locate_path_tag',
                                       LocatePathTag)
            req = LocatePathTag._request_class()
            req.tag_b_id = int(tag_b_id)
            req.auto_align = bool(auto_align)
            if initial_tcp is not None:
                req.align_initial_tcp_mm_deg = [float(v)
                                                for v in initial_tcp]
            resp = proxy(req)
        except Exception as e:
            return {'success': False,
                    'message': f'locate failed: {e}{self._CALIB_HINT}'}
        return {
            'success': bool(resp.success),
            'message': resp.message,
            'position_m': list(resp.position_m),
            'rpy_deg': list(resp.rpy_deg),
            'align_iterations': int(resp.align_iterations_used),
        }

    def run_map_calibration(self, dry_run=False, plan_path='',
                            ref_tags_path=''):
        """Full RunMapCalibration session.

        Empty paths use map_calibrator.yaml's defaults (the 정반 1
        session). Sessions run PER PLATE — both plates carry cross tags
        with the same ids, so plan_path and ref_tags_path must be
        swapped TOGETHER for 정반 2.

        BLOCKS for the whole session (minutes) — call from a worker
        thread. Per-tag results stream on calib_progress meanwhile.
        Returns (ok, message, report dict).
        """
        try:
            from path_tag_locator.srv import RunMapCalibration
        except ImportError as e:
            return False, f'path_tag_locator not built: {e}', {}
        try:
            rospy.wait_for_service('/map_calibrator/run_calibration',
                                   timeout=5.0)
            proxy = rospy.ServiceProxy('/map_calibrator/run_calibration',
                                       RunMapCalibration)
            req = RunMapCalibration._request_class()
            req.dry_run = bool(dry_run)
            req.plan_path = str(plan_path)
            req.ref_tags_path = str(ref_tags_path)
            resp = proxy(req)
        except Exception as e:
            return (False,
                    f'run_calibration failed: {e}{self._CALIB_HINT}', {})
        return bool(resp.success), resp.message, {
            'num_succeeded': int(resp.num_succeeded),
            'num_failed': int(resp.num_failed),
            'output_yaml_path': resp.output_yaml_path,
        }

    def cancel_map_calibration(self):
        """Cooperative session abort: the calibrator stops after the
        current entry, keeping the partial output. Not an e-stop."""
        return self._call_trigger('/map_calibrator/cancel_calibration',
                                  10.0)

    def handeye_capture(self):
        """One hand-eye sample (needs use_handeye_calib:=true launch)."""
        return self._call_trigger('/handeye_calib/capture', 30.0)

    def handeye_compute(self):
        return self._call_trigger('/handeye_calib/compute', 120.0)

    def handeye_status(self):
        return self._call_trigger('/handeye_calib/status', 10.0)

    def handeye_auto_sample(self):
        """Start the automatic sweep (returns at once; progress on
        handeye_progress). The node moves the arm through /arm/move_cart."""
        return self._call_trigger('/handeye_calib/auto_sample', 10.0)

    def handeye_cancel(self):
        return self._call_trigger('/handeye_calib/cancel', 10.0)

    def handeye_reset(self):
        return self._call_trigger('/handeye_calib/reset', 10.0)

    def handeye_load_latest(self):
        return self._call_trigger('/handeye_calib/load_latest', 30.0)

    def handeye_online(self):
        """Master-registry check for the hand-eye node (the launch flag
        use_handeye_calib:=true), same shape as calib_nodes_online()."""
        try:
            import rosgraph
            master = rosgraph.Master('/robot_ui')
            master.lookupService('/handeye_calib/capture')
            return True
        except Exception:
            return False

    # ==========================================================
    # SERVICE HELPERS
    # ==========================================================
    # ------------------------------------------------------------------
    # BASLER VISION TIP (chain_calib.basler_tip_ros, 2026-09-18)
    # ------------------------------------------------------------------
    def basler_tip(self, cmd, session_dir=None, standoff_mm=None, exclude=(), tag_id=None, use_design=False):
        """One step of the vision-tip measurement against the A4 20 mm tag
        sheet: 'check' | 'capture_hand' | 'capture_basler' | 'status' |
        'solve' | 'verify'. Runs the SAME BaslerTipSession the command-line
        tool does, on this node. Returns (ok, message, extra) — message is
        the multi-line report, extra the counts (+ the solve numbers).

        BLOCKS — worker thread. capture_basler with standoff_mm publishes
        /arm/standoff (moves the arm a few mm, the Keyence loop); 'verify'
        MOVES THE ARM: one MoveL that puts the (measured, or design when
        use_design) tip 20 mm above sheet tag ``tag_id``, then the standoff
        loop and one Basler frame — refused when farther than 0.35 m from
        the current flange. Nothing else moves anything. chain_calib is
        imported lazily so the UI starts without it built."""
        try:
            from chain_calib.basler_tip_ros import BaslerTipSession, default_session_dir
        except Exception as e:      # noqa: BLE001
            return False, f'chain_calib not importable: {e} (catkin_make?)', {}
        try:
            S = BaslerTipSession(session_dir or default_session_dir())
            if cmd == 'check':
                return S.check()
            if cmd == 'capture_hand':
                return S.capture_hand()
            if cmd == 'capture_basler':
                return S.capture_basler(standoff_mm)
            if cmd == 'status':
                return S.status(exclude)
            if cmd == 'solve':
                return S.solve(exclude)
            if cmd == 'verify':
                if tag_id is None:
                    return False, 'verify: tag id required', {}
                return S.verify(int(tag_id), 16.5 if standoff_mm is None else float(standoff_mm),
                                bool(use_design), exclude=exclude)
            return False, f'unknown basler_tip command {cmd!r}', {}
        except Exception as e:      # noqa: BLE001
            return False, f'basler_tip {cmd} failed: {type(e).__name__}: {e}', {}

    def basler_tip_default_dir(self):
        try:
            from chain_calib.basler_tip_ros import default_session_dir
            return default_session_dir()
        except Exception:           # noqa: BLE001
            return ''

    def _call_trigger(self, name, timeout):
        try:
            rospy.wait_for_service(name, timeout=min(5.0, timeout))
            resp = rospy.ServiceProxy(name, Trigger)()
            return bool(resp.success), resp.message
        except Exception as e:
            return False, f'{name} failed: {e}'

    def _call_setbool(self, name, value):
        try:
            rospy.wait_for_service(name, timeout=5.0)
            resp = rospy.ServiceProxy(name, SetBool)(bool(value))
            return bool(resp.success), resp.message
        except Exception as e:
            return False, f'{name} failed: {e}'

    # ==========================================================
    # SHUTDOWN
    # ==========================================================
    def shutdown(self):
        """Release what the UI asked other nodes to hold, then go quiet.

        Order matters. Publish the camera release FIRST, while publishers still
        work: if the window closes with preview running, basler_camera_node
        would otherwise keep the sensor open and warm with nobody looking.

        Then stop delivering. Clearing _alive before unregistering closes the
        window where a message already handed to a rospy callback thread lands
        on a QObject Qt has started destroying — which raises "wrapped C/C++
        object of type RosBridge has been deleted", once per frame, from every
        camera at once.

        Motion is deliberately NOT cancelled here. Closing a window is not a
        stop request, and silently aborting a running task would surprise more
        than it protects; the UI has an explicit STOP ALL for that.
        """
        try:
            self.set_camera_active(False)
        except Exception:
            pass

        self._alive = False
        for sub in self._subs:
            try:
                sub.unregister()
            except Exception:
                pass
        self._subs = []
        # Release anything blocked in wait_for_motion so a worker thread does
        # not sit out its full timeout while the process is trying to exit.
        self._arm_event.set()

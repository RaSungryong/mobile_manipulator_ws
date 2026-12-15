#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Arm controller node — ROS front end for the Fairino FR10v6.

Sole owner of the arm. task_executor no longer instantiates ArmController; it
talks to this node through ArmClient (src/apriltag_nav/arm_client.py), which
mirrors the old in-process call surface. The operator UI reaches the arm the
same way and must never open its own Fairino RPC connection.

Design note — this node WRAPS `arm_controller.ArmController`
without touching its logic. That controller carries the parts that matter and
are easy to lose in a rewrite:
  * TOOL_ID = 1 (vision_tip TCP) on every move — not the flange
  * q0 IK seed via GetInverseKinRef
  * the validated 4-DOF pose transform
  * 13-column incremental result CSV
  * Keyence closed-loop standoff with the activate threshold
A previous node-per-device attempt (the deleted scripts_ros/ tree) reimplemented
the controller instead of wrapping it and silently lost several of these — most
damagingly it used tool=0 (flange) rather than TOOL_ID=1, so every move had the
wrong TCP offset. Do not "simplify" this node by inlining the controller.

Interface
---------
Subscribes:
  /arm/scan_command   std_msgs/String   JSON list of scan points
  /arm/cancel         std_msgs/Bool     true = abort current motion/scan
  /arm/move_cart      std_msgs/String   JSON {"pose":[x,y,z,rx,ry,rz], "physical": bool (default false:
                                         true = absolute target, joint zero offsets applied on the command side),
                                              "vel":30, "acc":50}
  /arm/jog_cmd        std_msgs/String   JSON {"axis":"z", "delta":1.0,
                                              "vel":30, "acc":50}
  /arm/move_joint     std_msgs/String   JSON {"joints":[j1..j6 deg],
                                              "vel":30, "acc":50}  — MoveJ
  /arm/jog_joint      std_msgs/String   JSON {"joint":"j3"|3, "delta":1.0,
                                              "vel":30, "acc":50}  — one joint
                                        (robot_ui's joint control, 2026-09-21;
                                         same rules as move_cart / jog_cmd)
Services:
  /arm/move_home      std_srvs/Trigger  synchronous; refused while busy
  /arm/reset_error    std_srvs/Trigger  clear a latched controller error
                                        (joint limit, collision stop) —
                                        ResetAllError + RobotEnable + Mode(0),
                                        no motion; refused while busy
Publishes:
  /arm/state          robot_msgs/ArmState  ~10 Hz — live pose, joints,
                                           busy, motion_seq + result
                                           (during a scan the pose is the
                                           worker's per-move snapshot)
  /arm/scan_progress  std_msgs/String   JSON per scan phase / point: start, move,
                                        done, result, failed, finished — `done` when
                                        the frames are captured, `result` with the
                                        Ra from the inference worker a little later
  /arm/status         std_msgs/String   "idle" | "busy" (latched, LEGACY)

The controller itself additionally subscribes /robot_pose and keyence/value and
publishes /scan_finished, /scan/ra_value, /scan/point_result, /scan/image.

Why manual teaching lives here
------------------------------
move_cart / jog exist so an operator UI can hunt for a data-collection pose by
hand. They are deliberately NOT services: a Cartesian move takes seconds and is
cancellable, which by this workspace's own rule (duration / cancellability /
is there a result) argues for actionlib — but actionlib is not used anywhere in
this stack yet, and introducing it for one command would give the arm two
different completion protocols alongside /arm/scan_command + /scan_finished.
So they follow mobile_node's motion_seq model instead, which CLAUDE.md already
records as the better of the two shapes in use: the caller reads motion_seq,
publishes, and waits for it to advance. A stale pre-command state cannot satisfy
that wait. If actionlib is ever adopted, these three are the natural first move.

Both commands are refused — not queued — while a scan is running. Queueing a jog
behind a scan would move the arm some seconds after the operator let go of the
button, at a moment nobody is expecting motion.

ROS parameters
--------------
All of ArmController's ~params resolve in THIS node's private namespace
(num_samples, delay_between_samples, stabilization_time, save_images,
output_dir, keyence_*, capture_service, ...). They used to sit on
mobile_manipulator_system — see mobile_manipulator.launch.

This node's own:
  ~state_rate_hz   10.0   /arm/state publish rate
  ~default_vel     30.0   velocity for move_cart / jog when the JSON omits it
  ~default_acc     50.0   acceleration, likewise
  ~jog_max_step    50.0   largest single jog [mm or deg]; a typo'd step is the
                          realistic way to drive the tool into the workpiece
"""

import json
import threading

import rospy
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger, TriggerResponse
from robot_msgs.msg import ArmState

from apriltag_nav.arm_controller import ArmController
from apriltag_nav.arm_link_watch import LinkMonitor
from apriltag_nav.paths import MODEL_PATH as DEFAULT_MODEL_PATH


class ArmControllerNode:
    def __init__(self):
        rospy.init_node('arm_node', anonymous=False)

        model_path = rospy.get_param('~model_path', DEFAULT_MODEL_PATH)
        robot_ip = rospy.get_param('~robot_ip', '192.168.58.2')

        self._state_rate = float(rospy.get_param('~state_rate_hz', 10.0))
        # How old the worker's pose snapshot may be and still be published as
        # valid while a motion holds the executor lock (see _tick_state).
        self._live_pose_max_age_s = float(
            rospy.get_param('~live_pose_max_age_s', 60.0))
        self._default_vel = float(rospy.get_param('~default_vel', 30.0))
        self._default_acc = float(rospy.get_param('~default_acc', 50.0))
        self._jog_max_step = float(rospy.get_param('~jog_max_step', 50.0))

        # /arm/status is kept because docs, tools/test_all_devices.py and the
        # Korean guide all name it. New consumers should read /arm/state.
        self._status_pub = rospy.Publisher('/arm/status', String,
                                           queue_size=1, latch=True)
        self._state_pub = rospy.Publisher('/arm/state', ArmState,
                                          queue_size=1, latch=True)
        self._publish_status('starting')

        self.arm = ArmController(robot_ip=robot_ip, model_path=model_path)

        # Arm Ethernet link health: the NIC carrier of the route to the
        # controller, read every state tick (2026-10-06, see arm_link_watch).
        # ~link_monitor false turns it off; ~link_iface pins the interface.
        self._link = None
        if bool(rospy.get_param('~link_monitor', True)):
            self._link = LinkMonitor(robot_ip,
                                     iface=rospy.get_param('~link_iface', '') or None)

        # Serialises execution: one motion at a time, in a worker thread so
        # /arm/cancel is still delivered while a scan or move is running.
        self._exec_lock = threading.Lock()
        self._worker = None

        # Completion bookkeeping. Guarded because the worker thread writes it
        # and the state timer reads it.
        self._seq_lock = threading.Lock()
        self._motion_seq = 0
        self._result_message = ''
        self._result_success = False
        self._state_word = 'starting'

        # Last successfully read pose, so a transient RPC hiccup shows up as
        # pose_valid=False for one cycle instead of a jump to zeros.
        self._last_pose = [0.0] * 6
        self._last_joints = [0.0] * 6
        self._pose_valid = False

        rospy.Subscriber('/arm/scan_command', String, self._cb_scan,
                         queue_size=1)
        rospy.Subscriber('/arm/cancel', Bool, self._cb_cancel, queue_size=1)
        rospy.Subscriber('/arm/move_cart', String, self._cb_move_cart,
                         queue_size=1)
        rospy.Subscriber('/arm/jog_cmd', String, self._cb_jog, queue_size=1)
        rospy.Subscriber('/arm/move_joint', String, self._cb_move_joint,
                         queue_size=1)
        rospy.Subscriber('/arm/jog_joint', String, self._cb_jog_joint,
                         queue_size=1)
        # On-demand Keyence standoff from the current pose (robot_ui's
        # distance-sensor assist, 2026-09-15). JSON {"target_mm": 10.0}
        # (optional). Completion through motion_seq like move_cart / jog;
        # cancel through /arm/cancel like every other motion.
        rospy.Subscriber('/arm/standoff', String, self._cb_standoff,
                         queue_size=1)
        # Ra data collection mode (2026-10-06). Both are handled on the
        # callback thread like /arm/cancel — the scan worker holds the
        # executor lock for the whole scan, so a worker-queued handler
        # could never release the point it is waiting on.
        rospy.Subscriber('/arm/collect_mode', Bool, self._cb_collect_mode,
                         queue_size=1)
        rospy.Subscriber('/arm/scan_continue', String, self._cb_scan_continue,
                         queue_size=4)
        rospy.Subscriber('/arm/collect_config', String, self._cb_collect_config,
                         queue_size=1)
        # Save the Ra typed so far at an entry stop without releasing it
        # (2026-10-07 evening) — same payload shape as /arm/scan_continue.
        rospy.Subscriber('/arm/collect_save', String, self._cb_collect_save,
                         queue_size=4)
        # Step evaluation mode (2026-11-13): one work point per Next, capture +
        # Ra on Estimate. Callback thread, same reason as the collect topics.
        rospy.Subscriber('/arm/step_mode', Bool, self._cb_step_mode, queue_size=1)
        rospy.Subscriber('/arm/step_cmd', String, self._cb_step_cmd, queue_size=4)
        # Ra model choice (2026-11-13): "auto" | "flat" | "curved" (or JSON
        # {"choice": ...}) — which model scores the frames; state on the
        # latched /arm/ra_model_state. Callback thread: it loads the model.
        rospy.Subscriber('/arm/ra_model', String, self._cb_ra_model, queue_size=1)
        rospy.Service('/arm/move_home', Trigger, self._srv_move_home)
        rospy.Service('/arm/reset_error', Trigger, self._srv_reset_error)

        self._publish_status('idle')
        rospy.Timer(rospy.Duration(1.0 / max(1.0, self._state_rate)),
                    self._tick_state)

        rospy.loginfo("[ArmNode] Ready — /arm/scan_command, /arm/cancel, "
                      "/arm/move_cart, /arm/jog_cmd, /arm/move_joint, /arm/jog_joint, /arm/move_home, "
                      "/arm/reset_error, /arm/collect_mode, /arm/collect_config, /arm/scan_continue, /arm/collect_save, "
                      "/arm/step_mode, /arm/step_cmd, /arm/ra_model; "
                      "state on /arm/state")

    # ==========================================================
    # STATUS / STATE
    # ==========================================================
    def _publish_status(self, state):
        self._state_word = state
        try:
            self._status_pub.publish(String(state))
        except Exception:
            pass

    def _busy(self):
        return self._worker is not None and self._worker.is_alive()

    def _bump(self, success, message):
        """Record one COMPLETED motion. Clients wait on motion_seq advancing."""
        with self._seq_lock:
            self._motion_seq += 1
            self._result_success = bool(success)
            self._result_message = str(message)
            seq = self._motion_seq
        if success:
            rospy.loginfo(f"[ArmNode] motion {seq}: {message}")
        else:
            rospy.logwarn(f"[ArmNode] motion {seq}: {message}")

    def _tick_state(self, _event):
        """Publish /arm/state. Never raises — a dead timer means a blind UI."""
        try:
            # Read the pose only when no motion holds the executor. The Fairino
            # RPC is one connection; issuing a read from this timer thread while
            # a worker thread is mid-MoveCart interleaves two request/response
            # pairs on it. Skipping the read costs a stale pose for the duration
            # of the move, which the UI shows as pose_valid=False rather than as
            # a wrong number.
            acquired = self._exec_lock.acquire(blocking=False)
            if acquired:
                try:
                    pose = self.arm.get_tcp_pose()
                    joints = self.arm.get_joints_deg()
                finally:
                    self._exec_lock.release()
                if pose is not None:
                    self._last_pose = pose
                if joints is not None:
                    self._last_joints = joints
                self._pose_valid = pose is not None
            else:
                # A motion holds the lock (a scan holds it for MINUTES).
                # The worker refreshes a snapshot after every move it makes,
                # so serve that instead of going blind: it is exactly where
                # the arm is between moves, and a few seconds stale at
                # worst during one. Before 2026-09-14 the whole scan showed
                # pose_valid=False and the UI displayed "—" throughout.
                live = self.arm.live_pose()
                if live is not None and live[2] <= self._live_pose_max_age_s:
                    self._last_pose, self._last_joints = live[0], live[1]
                    self._pose_valid = True
                else:
                    self._pose_valid = False

            msg = ArmState()
            msg.header.stamp = rospy.Time.now()
            msg.state = self._state_word
            msg.busy = self._busy()
            msg.tcp_pose = self._last_pose
            msg.pose_valid = self._pose_valid
            msg.joints = self._last_joints
            with self._seq_lock:
                msg.motion_seq = self._motion_seq
                msg.result_message = self._result_message
                msg.result_success = self._result_success
            # Link + RPC health. Independent of the executor lock on purpose:
            # while a worker sits in a blocked SDK call this timer is what
            # says so (rpc_stalled) instead of publishing a healthy-looking
            # state for 15 s.
            if self._link is not None:
                link = self._link.poll()
                msg.link_iface = link['link_iface']
                msg.link_up = link['link_up']
                msg.link_down_count = link['link_down_count']
            else:
                msg.link_up = True
            rpc = self.arm.rpc_health()
            if rpc:
                msg.rpc_stalled = rpc['rpc_stalled']
                msg.rpc_stall_count = rpc['rpc_stall_count']
                msg.rpc_last_stall = rpc['rpc_last_stall']
            self._state_pub.publish(msg)
        except Exception as e:
            rospy.logwarn_throttle(10.0, f"[ArmNode] state publish failed: {e}")

    def _start_worker(self, target, args, what):
        """Run `target` in the single executor thread, or refuse if one is up."""
        if self._busy():
            self._bump(False, f"refused: busy, dropped {what}")
            return False
        self._worker = threading.Thread(target=target, args=args, daemon=True)
        self._worker.start()
        return True

    # ==========================================================
    # SCAN
    # ==========================================================
    def _cb_scan(self, msg):
        try:
            scan_points = json.loads(msg.data)
        except Exception as e:
            rospy.logerr(f"[ArmNode] Bad /arm/scan_command JSON: {e}")
            # Unblock the caller, which is waiting on /scan_finished.
            self.arm.publish_done()
            return

        if not isinstance(scan_points, list):
            rospy.logerr("[ArmNode] /arm/scan_command must be a JSON list")
            self.arm.publish_done()
            return

        if self._busy():
            rospy.logwarn("[ArmNode] Busy — ignoring scan request")
            return

        self._start_worker(self._run_scan, (scan_points,), 'scan')

    def _run_scan(self, scan_points):
        with self._exec_lock:
            self._publish_status('busy')
            try:
                self.arm.execute_scan_points(scan_points)
                self._bump(True, f"scan {len(scan_points)} pts ok")
            except Exception as e:
                rospy.logerr(f"[ArmNode] Scan failed: {e}")
                self._bump(False, f"scan failed: {e}")
                # execute_scan_points normally publishes /scan_finished itself;
                # on an unexpected raise it may not have, and the caller would
                # wait forever.
                try:
                    self.arm.publish_done()
                except Exception:
                    pass
            finally:
                self._publish_status('idle')

    # ==========================================================
    # MANUAL TEACHING — absolute move / incremental jog
    # ==========================================================
    def _cb_move_cart(self, msg):
        try:
            req = json.loads(msg.data)
            pose = req['pose']
        except Exception as e:
            self._bump(False, f"bad /arm/move_cart JSON: {e}")
            return
        vel = float(req.get('vel', self._default_vel))
        acc = float(req.get('acc', self._default_acc))
        # "linear": true (default) = MoveL straight TCP path; false = MoveCart
        # joint-interpolated — see ArmController.move_cart for when each.
        linear = bool(req.get('linear', True))
        # "physical": true = an ABSOLUTE target; the joint zero offsets are
        # applied on the command side (2026-09-28). Default false: a target
        # built from the current reading (UI MOVE, align steps) must not be.
        physical = bool(req.get('physical', False))
        self._start_worker(self._run_move_cart, (pose, vel, acc, linear, physical),
                           'move_cart')

    def _run_move_cart(self, pose, vel, acc, linear=True, physical=False):
        with self._exec_lock:
            self._publish_status('busy')
            try:
                ok, message = self.arm.move_cart(pose, vel=vel, acc=acc,
                                                 linear=linear, physical=physical)
                self._bump(ok, message)
            except Exception as e:
                rospy.logerr(f"[ArmNode] move_cart failed: {e}")
                self._bump(False, f"move_cart exception: {e}")
            finally:
                self._publish_status('idle')

    def _cb_jog(self, msg):
        try:
            req = json.loads(msg.data)
            axis = req['axis']
            delta = req['delta']
        except Exception as e:
            self._bump(False, f"bad /arm/jog_cmd JSON: {e}")
            return
        vel = float(req.get('vel', self._default_vel))
        acc = float(req.get('acc', self._default_acc))
        self._start_worker(self._run_jog, (axis, delta, vel, acc), 'jog')

    def _run_jog(self, axis, delta, vel, acc):
        with self._exec_lock:
            self._publish_status('busy')
            try:
                ok, message = self.arm.jog(axis, delta, vel=vel, acc=acc,
                                           max_step=self._jog_max_step)
                self._bump(ok, message)
            except Exception as e:
                rospy.logerr(f"[ArmNode] jog failed: {e}")
                self._bump(False, f"jog exception: {e}")
            finally:
                self._publish_status('idle')

    def _cb_move_joint(self, msg):
        try:
            req = json.loads(msg.data)
            joints = req['joints']
        except Exception as e:
            self._bump(False, f"bad /arm/move_joint JSON: {e}")
            return
        vel = float(req.get('vel', self._default_vel))
        acc = float(req.get('acc', self._default_acc))
        self._start_worker(self._run_move_joint, (joints, vel, acc),
                           'move_joint')

    def _run_move_joint(self, joints, vel, acc):
        with self._exec_lock:
            self._publish_status('busy')
            try:
                ok, message = self.arm.move_joint(joints, vel=vel, acc=acc)
                self._bump(ok, message)
            except Exception as e:
                rospy.logerr(f"[ArmNode] move_joint failed: {e}")
                self._bump(False, f"move_joint exception: {e}")
            finally:
                self._publish_status('idle')

    def _cb_jog_joint(self, msg):
        try:
            req = json.loads(msg.data)
            joint = req['joint']
            delta = req['delta']
        except Exception as e:
            self._bump(False, f"bad /arm/jog_joint JSON: {e}")
            return
        vel = float(req.get('vel', self._default_vel))
        acc = float(req.get('acc', self._default_acc))
        self._start_worker(self._run_jog_joint, (joint, delta, vel, acc),
                           'jog_joint')

    def _run_jog_joint(self, joint, delta, vel, acc):
        with self._exec_lock:
            self._publish_status('busy')
            try:
                ok, message = self.arm.jog_joint(
                    joint, delta, vel=vel, acc=acc,
                    max_step=self._jog_max_step)
                self._bump(ok, message)
            except Exception as e:
                rospy.logerr(f"[ArmNode] jog_joint failed: {e}")
                self._bump(False, f"jog_joint exception: {e}")
            finally:
                self._publish_status('idle')

    def _cb_standoff(self, msg):
        target = None
        try:
            req = json.loads(msg.data) if msg.data.strip() else {}
            if req.get('target_mm') is not None:
                target = float(req['target_mm'])
        except Exception as e:
            self._bump(False, f"bad /arm/standoff JSON: {e}")
            return
        self._start_worker(self._run_standoff, (target,), 'standoff')

    def _run_standoff(self, target):
        with self._exec_lock:
            self._publish_status('busy')
            try:
                ok, message, _ = self.arm.adjust_standoff(target)
                self._bump(ok, message)
            except Exception as e:
                rospy.logerr(f"[ArmNode] standoff failed: {e}")
                self._bump(False, f"standoff exception: {e}")
            finally:
                self._publish_status('idle')

    # ==========================================================
    # RA DATA COLLECTION MODE
    # ==========================================================
    def _cb_collect_mode(self, msg):
        try:
            ok, message = self.arm.set_collect_mode(bool(msg.data))
            rospy.loginfo(f"[ArmNode] {message}")
        except Exception as e:
            rospy.logerr(f"[ArmNode] collect_mode failed: {e}")

    def _cb_collect_config(self, msg):
        """JSON {mode: 'pause'|'mark', batch_size, premark, retreat_mm,
        mark_retreat_mm, mark_dwell_s} — any subset."""
        try:
            cfg = json.loads(msg.data) if msg.data.strip() else {}
            ok, message = self.arm.set_collect_config(cfg)
            (rospy.loginfo if ok else rospy.logwarn)(f"[ArmNode] {message}")
        except Exception as e:
            rospy.logerr(f"[ArmNode] collect_config failed: {e}")

    def _cb_scan_continue(self, msg):
        """pause mode: {"points": [{"group_id", "point_id", "ra" | "readings",
        "note", "skip"}, ...]} (one-point batches also take the flat
        {"ra"} / {"readings"} / {"skip"} form); mark mode: anything.
        Releases the stop the collect mode is waiting on; refused (logged)
        when nothing is waiting."""
        try:
            payload = json.loads(msg.data) if msg.data.strip() else {}
        except Exception as e:
            rospy.logerr(f"[ArmNode] bad /arm/scan_continue JSON: {e}")
            return
        try:
            ok, message = self.arm.collect_continue(payload)
            (rospy.loginfo if ok else rospy.logwarn)(f"[ArmNode] scan_continue: {message}")
        except Exception as e:
            rospy.logerr(f"[ArmNode] scan_continue failed: {e}")

    def _cb_collect_save(self, msg):
        """{"points": [{"group_id", "point_id", "ra" | "readings", "note",
        "skip"}, ...]} — any subset of the waiting entry batch: written to the
        measured CSV at once, the stop stays open. Refused (logged) when
        nothing is waiting or at a marking stop."""
        try:
            payload = json.loads(msg.data) if msg.data.strip() else {}
        except Exception as e:
            rospy.logerr(f"[ArmNode] bad /arm/collect_save JSON: {e}")
            return
        try:
            ok, message = self.arm.collect_save(payload)
            (rospy.loginfo if ok else rospy.logwarn)(f"[ArmNode] collect_save: {message}")
        except Exception as e:
            rospy.logerr(f"[ArmNode] collect_save failed: {e}")

    # ==========================================================
    # STEP EVALUATION MODE
    # ==========================================================
    def _cb_step_mode(self, msg):
        try:
            ok, message = self.arm.set_step_mode(bool(msg.data))
            rospy.loginfo(f"[ArmNode] {message}")
        except Exception as e:
            rospy.logerr(f"[ArmNode] step_mode failed: {e}")

    def _cb_step_cmd(self, msg):
        """{"cmd": "next" | "estimate"} (a bare word works too). Refused
        (logged) when no step stop waits."""
        text = (msg.data or '').strip()
        try:
            payload = json.loads(text) if text.startswith('{') else {'cmd': text}
        except Exception as e:
            rospy.logerr(f"[ArmNode] bad /arm/step_cmd JSON: {e}")
            return
        try:
            ok, message = self.arm.step_command(payload)
            (rospy.loginfo if ok else rospy.logwarn)(f"[ArmNode] step_cmd: {message}")
        except Exception as e:
            rospy.logerr(f"[ArmNode] step_cmd failed: {e}")

    # ==========================================================
    # RA MODEL CHOICE
    # ==========================================================
    def _cb_ra_model(self, msg):
        """"auto" | "flat" | "curved" (a bare word, or {"choice": ...}). An
        unknown name or a model that does not load is refused and logged; the
        truth is on /arm/ra_model_state."""
        text = (msg.data or '').strip()
        try:
            choice = (json.loads(text).get('choice', '') if text.startswith('{') else text)
        except Exception as e:
            rospy.logerr(f"[ArmNode] bad /arm/ra_model JSON: {e}")
            return
        try:
            ok, message = self.arm.set_ra_model(choice)
            (rospy.loginfo if ok else rospy.logwarn)(f"[ArmNode] ra_model: {message}")
        except Exception as e:
            rospy.logerr(f"[ArmNode] ra_model failed: {e}")

    # ==========================================================
    # CANCEL
    # ==========================================================
    def _cb_cancel(self, msg):
        if not msg.data:
            return
        try:
            self.arm.cancel()
        except Exception as e:
            rospy.logerr(f"[ArmNode] Cancel failed: {e}")

    # ==========================================================
    # HOME
    # ==========================================================
    def _srv_move_home(self, _req):
        if self._busy():
            return TriggerResponse(
                success=False,
                message="arm busy with a scan — cancel it first")
        with self._exec_lock:
            self._publish_status('busy')
            try:
                reached = self.arm.move_to_home()
                if reached is False:
                    # 2026-12-14: move_to_home reports a refused MoveJ (the
                    # via pose or the home itself) instead of always "home"
                    self._bump(False, 'move_home failed: MoveJ refused (see the arm_node log)')
                    return TriggerResponse(
                        success=False,
                        message="home pose NOT reached: MoveJ refused (see the arm_node log)")
                self._bump(True, 'move_home ok')
                return TriggerResponse(success=True, message="home")
            except Exception as e:
                rospy.logerr(f"[ArmNode] move_to_home failed: {e}")
                self._bump(False, f"move_home failed: {e}")
                return TriggerResponse(success=False, message=str(e))
            finally:
                self._publish_status('idle')

    # ==========================================================
    # ERROR RESET — recovery after a joint-limit / collision stop
    # ==========================================================
    def _srv_reset_error(self, _req):
        """Clear the controller's latched error without moving (2026-09-28).
        Before this the only way was restarting arm_node. Synchronous (about
        1 s), under the executor lock so it cannot interleave with a pose
        read on the single RPC socket; refused while a motion runs."""
        if self._busy():
            return TriggerResponse(
                success=False,
                message="arm busy — cancel the motion first")
        with self._exec_lock:
            try:
                ok, message = self.arm.reset_error()
            except Exception as e:
                rospy.logerr(f"[ArmNode] reset_error failed: {e}")
                ok, message = False, f"reset_error exception: {e}"
            self._bump(ok, f"reset_error: {message}")
            return TriggerResponse(success=ok, message=message)

    # ==========================================================
    # SHUTDOWN
    # ==========================================================
    def shutdown(self):
        try:
            self.arm.cancel()
        except Exception:
            pass
        try:
            self.arm.shutdown()
        except Exception:
            pass
        self._publish_status('shutdown')


if __name__ == '__main__':
    node = ArmControllerNode()
    rospy.on_shutdown(node.shutdown)
    rospy.spin()

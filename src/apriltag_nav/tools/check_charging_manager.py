#!/usr/bin/env python3
"""Offline check of task_executor's charging manager (2026-09-09).

    python3 src/apriltag_nav/tools/check_charging_manager.py

Loads the real task_executor with rospy / messages stubbed and the device
clients replaced by fakes that record calls; drives `_tick()` with a fake
battery. Exit status 1 on failure.
"""
import importlib.util
import os
import sys
import types
import json

WS = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
sys.path.insert(0, os.path.join(WS, 'src'))


class _Clock:
    t = 1000.0


CLK = _Clock()
LOG = []


def _log(*a, **k):
    try:
        msg = a[0] % a[1:] if len(a) > 1 else a[0]
    except Exception:
        msg = ' '.join(str(x) for x in a)
    LOG.append(str(msg))


class _Time:
    def __init__(self, s): self.s = float(s)
    @staticmethod
    def now(): return _Time(CLK.t)
    def to_sec(self): return self.s


def _sleep(s):
    CLK.t += float(s)


class _Rate:
    def __init__(self, hz): self.dt = 1.0 / hz
    def sleep(self): CLK.t += self.dt


rospy = types.ModuleType('rospy')
rospy.Time = _Time
rospy.Duration = lambda s: types.SimpleNamespace(s=float(s), to_sec=lambda: float(s))
rospy.Rate = _Rate
rospy.sleep = _sleep
rospy.get_time = lambda: CLK.t
rospy.is_shutdown = lambda: False
rospy.init_node = lambda *a, **k: None
rospy.get_param = lambda k, d=None: d
rospy.on_shutdown = lambda f: None
rospy.Publisher = lambda *a, **k: types.SimpleNamespace(publish=lambda m: None, get_num_connections=lambda: 0)
rospy.Subscriber = lambda *a, **k: None
rospy.ServiceProxy = lambda *a, **k: (lambda *x, **y: types.SimpleNamespace(success=True, message='ok'))
rospy.wait_for_service = lambda *a, **k: None
for n in ('loginfo', 'logwarn', 'logerr', 'logdebug'):
    setattr(rospy, n, _log)
    setattr(rospy, n + '_throttle', lambda period, *a, **k: _log(*a))
sys.modules['rospy'] = rospy


class _Msg:
    def __init__(self, *a, **k):
        self.data = a[0] if a else None


def _msgmod(name, *classes):
    m = types.ModuleType(name)
    for c in classes:
        setattr(m, c, type(c, (_Msg,), {}))
    sys.modules[name] = m


_msgmod('std_msgs'); _msgmod('std_msgs.msg', 'Bool', 'String', 'Int32', 'Int16', 'Float32')
_msgmod('sensor_msgs'); _msgmod('sensor_msgs.msg', 'BatteryState', 'Image', 'CameraInfo')
_msgmod('std_srvs'); _msgmod('std_srvs.srv', 'Trigger', 'TriggerResponse', 'SetBool', 'SetBoolResponse')
_msgmod('geometry_msgs'); _msgmod('geometry_msgs.msg', 'Twist')
_msgmod('nav_msgs'); _msgmod('nav_msgs.msg', 'Odometry')
_msgmod('robot_msgs'); _msgmod('robot_msgs.msg', 'Pose2DWithFlag', 'AprilTagDetectionArray', 'AprilTagDetection', 'ArmState')
_msgmod('robot_msgs.srv', 'PredictRa', 'CaptureImages')

spec = importlib.util.spec_from_file_location('task_executor', os.path.join(WS, 'scripts', 'task_executor.py'))
te = importlib.util.module_from_spec(spec)
spec.loader.exec_module(te)


# ---------------------------------------------------------------- fakes
class FakeMobile:
    """Arriving at the dock tag makes the charger contacts (unless dock_ok is
    False); any forward move breaks them."""
    def __init__(self): self.calls = []; self.fail_goto = False; self.dock_ok = True; self.battery = None
    def move_to_tag(self, tag):
        self.calls.append(('goto', int(tag))); CLK.t += 5.0
        if int(tag) == DOCK and self.battery is not None:
            self.battery.docked = bool(self.dock_ok)
        return not self.fail_goto
    def drive_distance(self, d, speed=None):
        self.calls.append(('drive', round(float(d), 3))); CLK.t += 2.0
        if d > 0 and self.battery is not None:
            self.battery.docked = False
        return True
    def emergency_stop_robot(self): self.calls.append(('estop',))
    def preempt_stop_robot(self): self.calls.append(('preempt',))
    def clear_stop_flag(self): pass


class FakeArm:
    def __init__(self): self.calls = []
    def move_to_home(self): self.calls.append('home')
    def cancel(self): self.calls.append('cancel')
    def execute_scan_points(self, pts): self.calls.append(('scan', len(pts)))
    current_pose_msg = None


class FakeLift:
    def __init__(self): self.calls = []
    def home(self): self.calls.append('home'); return True, 'lift at origin'
    def goto_mm(self, mm): self.calls.append(('goto', mm)); return True, 'ok'


class FakeDevices:
    def __init__(self): self.battery_state = None; self._b = None
    @property
    def battery_percent(self): return self._b.pct if self._b else None
    def shutdown(self, **k): pass


class Battery:
    """Fake BMS + charger: current flows only after /crevis/charging true was sent AND the base is docked."""
    def __init__(self, ex, pct):
        self.pct = pct; self.relay = False; self.docked = True; self.ex = ex
        ex.devices._b = self
        ex.devices.set_charging = self.set_charging
        ex.devices.charging_by_bms = lambda min_a=0.5: self.charging()
        ex.devices.battery_low = lambda: self.pct < 20.0
        ex.devices.safe_to_move = lambda: (True, 'ok')
        ex.devices.take_estop_edge = lambda: False
        ex.devices.take_estop_cleared_edge = lambda: False
        ex.devices.estop_active = False
        self.lamp = []
        ex.devices.set_status_color = lambda c: self.lamp.append(c)
    def set_charging(self, on):
        self.relay = bool(on); LOG.append(f'/crevis/charging <- {on}')
    def charging(self):
        return self.relay and self.docked


# The dock the charging manager drives to: robot.yaml navifra.charging.dock_tag
# (500 = the dock tag of the old layout; 590 = the stop-pose node on tag 500
# since the new tag layout was applied, 2026-12-29).
import yaml as _yaml  # noqa: E402
DOCK = int(_yaml.safe_load(open(os.path.join(WS, 'config', 'robot.yaml')))['navifra']['charging']['dock_tag'])


def make(pct, docked=True, low_battery_return=True):
    CLK.t = 1000.0; LOG.clear()
    ex = te.MobileManipulatorTaskExecutor.__new__(te.MobileManipulatorTaskExecutor)
    # minimal init without ROS: reuse the real constructor pieces we need
    import yaml
    cfg = yaml.safe_load(open(os.path.join(WS, 'config', 'robot.yaml')))
    ex._navifra_cfg = cfg['navifra']
    ex._status_colors = ex._navifra_cfg['status_colors']
    # The automatic low-battery return is OFF in robot.yaml since 2026-09-15
    # (low_battery_return: false); the cases that exercise it turn it on here.
    ex._charge_cfg = dict(ex._navifra_cfg['charging'], low_battery_return=bool(low_battery_return))
    ex._charge_enabled = True
    ex._charge_phase = 'unknown'; ex._charge_next_eval = 0.0; ex._lamp_key = None; ex._task_completed = False
    ex._state = te.MobileManipulatorState.IDLE
    ex.scan_done = False
    ex._current_task_name = None; ex._current_task = None
    ex._pending_task_name = None; ex._pending_task = None
    ex._stop_requested = False; ex._task_running = False
    ex._battery_warned = False
    ex._progress_index = 0; ex._progress_total = 0; ex._progress_tag = -1; ex._progress_note = None
    ex._lift_home_on_finish = True
    ex._debug_mode = False
    ex._task_state_pub = types.SimpleNamespace(publish=lambda m: None)
    import threading
    ex._scan_done_event = threading.Event()
    ex.devices = FakeDevices()
    ex.task_mgr = types.SimpleNamespace(START_TAG=500, scan_points={}, lift_heights={},
                                        get_task=lambda n: [{'tag': 106, 'scan': True}] if n == 'scan_test' else [],
                                        get_scan_points=lambda n, t: [{'x': 0}],
                                        get_lift_height=lambda n: None,
                                        build_goto_task=lambda t: [{'tag': int(t), 'scan': False}])
    ex.mobile, ex.arm, ex.lift = FakeMobile(), FakeArm(), FakeLift()
    b = Battery(ex, pct); b.docked = docked
    ex.mobile.battery = b
    return ex, b


checks = []


def check(name, cond, detail=''):
    checks.append(bool(cond))
    print(('PASS ' if cond else 'FAIL ') + name + (f'  [{detail}]' if detail else ''))


def ticks(ex, n):
    for _ in range(n):
        ex._tick(); CLK.t += 0.2


def main():
    # ---- 1. docked and charging at 57 %: lamp red, nothing queued
    ex, b = make(57.0); b.relay = True
    ticks(ex, 15)
    check('1 charging at 57%: phase charging, lamp magenta, no task', ex._charge_phase == 'charging' and b.lamp and b.lamp[-1] == 'magenta'
          and ex.mobile.calls == [], f'phase {ex._charge_phase} lamp {b.lamp[-1:]} calls {ex.mobile.calls}')

    # ---- 2. reaches 85 %: charging false, NO motion (undock_forward_m 0 since
    # 2026-10-06, user: the base stays on the dock), phase full, lamp white
    b.pct = 85.2
    ticks(ex, 20)
    check('2 85%: /crevis/charging false, base NOT moved, phase full, lamp white',
          ex._charge_phase == 'full' and b.relay is False and ex.mobile.calls == [] and b.lamp[-1] == 'white',
          f'phase {ex._charge_phase} relay {b.relay} calls {ex.mobile.calls} lamp {b.lamp[-1:]}')
    ticks(ex, 30)
    check('3 stays full afterwards (no repeated undock, no return)', ex.mobile.calls == [])
    # 2b. a positive undock_forward_m still drives forward (the old behaviour, opt-in)
    ex, b = make(57.0); b.relay = True; ex._charge_cfg['undock_forward_m'] = 0.10
    ticks(ex, 15); b.pct = 85.2; ticks(ex, 20)
    check('2b undock_forward_m 0.10: the 85 % stop still drives 0.10 m forward',
          ex._charge_phase == 'full' and b.relay is False and ex.mobile.calls == [('drive', 0.1)], str(ex.mobile.calls))

    # ---- 4. user task running, battery drops to 29 %: preempt, lift home, goto 500, charging true, confirmed
    ex, b = make(60.0, docked=False); ex._charge_phase = 'full'
    # a scan task whose scan never finishes on its own; the preempt must break it
    ex._pending_task_name, ex._pending_task = 'scan_test', ex.task_mgr.get_task('scan_test')
    import threading
    def run_task():
        ex._tick()          # activates and runs scan_test (blocks in the scan wait)
    th = threading.Thread(target=run_task, daemon=True); th.start()
    for _ in range(30):
        if ex._task_running: break
        _sleep(0.05); __import__('time').sleep(0.01)
    b.pct = ex._charge_cfg['return_pct'] - 1.0
    # the manager runs from the main loop while the task thread blocks
    for _ in range(40):
        ex._charge_tick(); CLK.t += 0.3; __import__('time').sleep(0.01)
        if ex._stop_requested: break
    check('4a below return_pct during a task: task preempted for battery_return', ex._stop_requested and ex._pending_task_name == 'battery_return',
          f'stop {ex._stop_requested} pending {ex._pending_task_name}')
    th.join(timeout=5.0)
    b.docked = True
    # run the queued return task to completion
    ticks(ex, 5)
    check('4b return task: lift home -> goto 500 -> /crevis/charging true -> confirmed charging',
          ex.lift.calls == ['home'] and ('goto', DOCK) in ex.mobile.calls and b.relay is True and ex._charge_phase == 'charging',
          f'lift {ex.lift.calls} mobile {ex.mobile.calls} relay {b.relay} phase {ex._charge_phase}')
    check('4c lamp magenta while charging', b.lamp[-1] == 'magenta', str(b.lamp[-2:]))

    # ---- 5. user TASK completes normally at 60 %: return after task; a GOTO does not
    ex, b = make(60.0, docked=False); ex._charge_phase = 'full'
    ex._pending_task_name, ex._pending_task = 'scan_line_x', [{'tag': 106, 'scan': False}]
    ticks(ex, 3)
    b.docked = True
    ticks(ex, 6)
    check('5a completed TASK -> battery_return queued and run -> charging',
          ex.mobile.calls[:1] == [('goto', 106)] and ('goto', DOCK) in ex.mobile.calls and ex._charge_phase == 'charging' and b.relay,
          f'{ex.mobile.calls} phase {ex._charge_phase}')
    ex, b = make(60.0, docked=False); ex._charge_phase = 'full'
    ex._pending_task_name, ex._pending_task = 'goto_100', [{'tag': 100, 'scan': False}]
    ticks(ex, 10)
    check('5b completed GOTO -> stays there (no return, no relay)', ex.mobile.calls == [('goto', 100)] and not b.relay and ex._charge_phase == 'working',
          f'{ex.mobile.calls} phase {ex._charge_phase}')

    # ---- 6. return_after_task off: no return
    ex, b = make(60.0, docked=False); ex._charge_phase = 'full'
    ex._charge_cfg = dict(ex._charge_cfg, return_after_task=False)
    ex._pending_task_name, ex._pending_task = 'scan_line_x', [{'tag': 106, 'scan': False}]
    ticks(ex, 8)
    check('6 return_after_task false: stays where the task ended', ex.mobile.calls == [('goto', 106)] and not b.relay, str(ex.mobile.calls))

    # ---- 7. STOP disarms the auto-return; a new task re-arms it
    ex, b = make(15.0, docked=False); ex._charge_phase = 'full'
    ex._command_cb(types.SimpleNamespace(data='STOP'))
    ticks(ex, 15)
    check('7a after STOP at 15%: no auto-return', ex._charge_phase == 'stopped' and ('goto', DOCK) not in ex.mobile.calls, f'{ex._charge_phase} {ex.mobile.calls}')
    ex._pending_task_name, ex._pending_task = 'scan_line_x', [{'tag': 106, 'scan': False}]
    ticks(ex, 3); b.docked = True; ticks(ex, 6)
    check('7b a user TASK re-arms it: after the task, return + charge', ('goto', DOCK) in ex.mobile.calls and ex._charge_phase == 'charging', f'{ex.mobile.calls} {ex._charge_phase}')

    # ---- 8. docking produces no current: ERROR, dock_failed, no retry
    ex, b = make(15.0, docked=False); ex._charge_phase = 'working'
    ex.mobile.dock_ok = False   # contacts never made
    ticks(ex, 3)
    n_goto = ex.mobile.calls.count(('goto', DOCK))
    check('8a no current after docking: dock_failed, error logged, relay left true for the operator to see',
          ex._charge_phase == 'dock_failed' and n_goto == 1 and any('no charging current' in l for l in LOG),
          f'phase {ex._charge_phase} gotos {n_goto}')
    ticks(ex, 30)
    check('8b not retried', ex.mobile.calls.count(('goto', DOCK)) == 1)

    # ---- 9. manager disabled: nothing happens at 25 %
    ex, b = make(15.0, docked=False); ex._charge_enabled = False
    ticks(ex, 15)
    check('9 disabled: no motion, no relay', ex.mobile.calls == [] and not b.relay)

    # ---- 9b. low_battery_return OFF (the robot.yaml default since 2026-09-15):
    # a 15 % battery queues nothing while idle, and a running task is not abandoned
    ex, b = make(15.0, docked=False, low_battery_return=False); ex._charge_phase = 'working'
    for _ in range(6):
        ex._charge_tick(); CLK.t += 2.5
    check('9b low_battery_return off: 15 % idle -> no return queued', ex._pending_task_name is None and ex._charge_phase == 'working',
          f'pending {ex._pending_task_name} phase {ex._charge_phase}')
    ex._task_running = True; ex._current_task_name = 'scan_test'
    for _ in range(6):
        ex._charge_tick(); CLK.t += 2.5
    check('9c low_battery_return off: 15 % mid-task -> task not abandoned', not ex._stop_requested and ex._pending_task_name is None,
          f'stop {ex._stop_requested} pending {ex._pending_task_name}')
    ex._task_running = False; ex._current_task_name = None
    # the key OFF still republishes /task_state as the battery moves (live battery_pct)
    b.pct = 14.0
    for _ in range(3):
        ex._charge_tick(); CLK.t += 2.5

    # ---- 10. operator CHARGE at 55 % (well above return_pct), manager disabled
    ex, b = make(55.0, docked=False); ex._charge_enabled = False
    ex._command_cb(types.SimpleNamespace(data='CHARGE'))
    check('10a CHARGE queues battery_return and sets phase returning',
          ex._pending_task_name == 'battery_return' and ex._charge_phase == 'returning')
    b.docked = True
    ticks(ex, 30)
    check('10b it runs: lift home -> goto 500 -> /crevis/charging true -> confirmed',
          'home' in ex.lift.calls and ('goto', DOCK) in ex.mobile.calls and b.relay
          and ex._charge_phase == 'charging', f'{ex.lift.calls} {ex.mobile.calls} relay={b.relay} {ex._charge_phase}')
    # ---- 11. operator UNDOCK while charging
    ex._command_cb(types.SimpleNamespace(data='UNDOCK'))
    check('11a UNDOCK queues battery_undock, phase stopped (plain idle lamp, no auto-return)',
          ex._pending_task_name == 'battery_undock' and ex._charge_phase == 'stopped')
    ticks(ex, 30)
    check('11b it runs: /crevis/charging false, the base does NOT move, no return afterwards',
          not b.relay and not any(c[0] == 'drive' for c in ex.mobile.calls) and ex.mobile.calls.count(('goto', DOCK)) == 1
          and ex._charge_phase == 'stopped', f'relay={b.relay} {ex.mobile.calls} {ex._charge_phase}')
    # ---- 11c. CHARGE again from the dock: relay on, confirmed, no extra drive
    # (the robot never left the dock; the FakeMobile's goto returns at once
    # like move_to_tag's "Already at target tag 500")
    ex._command_cb(types.SimpleNamespace(data='CHARGE'))
    ticks(ex, 30)
    check('11c CHARGE from the dock: relay on, charging confirmed, no straight move',
          b.relay and ex._charge_phase == 'charging' and not any(c[0] == 'drive' for c in ex.mobile.calls),
          f'relay={b.relay} {ex.mobile.calls} {ex._charge_phase}')
    # ---- 12. /task_state carries the charge fields
    seen = []
    ex._task_state_pub = types.SimpleNamespace(publish=lambda m: seen.append(json.loads(m.data)))
    ex._publish_task_state()
    check('12 /task_state carries charge_phase / charging / battery_pct',
          seen and seen[-1]['charge_phase'] == 'charging' and seen[-1]['charging'] is True
          and seen[-1]['battery_pct'] == 55.0, str(seen[-1:]))

    # ---- 13. e-stop pressed -> ERROR / red; RELEASED with nothing running
    # -> IDLE / green by itself (user rule 2026-10-07: the robot booted red
    # and stayed red until the first command although the PLC had been reset)
    ERR, IDLE = te.MobileManipulatorState.ERROR, te.MobileManipulatorState.IDLE
    ex, b = make(55.0)
    edges = {'set': [], 'clr': []}
    ex.devices.take_estop_edge = lambda: edges['set'].pop() if edges['set'] else False
    ex.devices.take_estop_cleared_edge = lambda: edges['clr'].pop() if edges['clr'] else False
    edges['set'].append(True); ex.devices.estop_active = True
    ticks(ex, 2)
    check('13a e-stop edge while idle -> ERROR, lamp red',
          ex.state is ERR and b.lamp[-1] == 'red', f'{ex.state} {b.lamp[-2:]}')
    edges['clr'].append(True)                 # cleared edge but the flag still says active
    ticks(ex, 1)
    check('13b a cleared edge contradicted by estop_active=True changes nothing',
          ex.state is ERR, str(ex.state))
    ex.devices.estop_active = False; edges['clr'].append(True)
    seen = []
    ex._task_state_pub = types.SimpleNamespace(publish=lambda m: seen.append(json.loads(m.data)))
    ticks(ex, 1)
    check('13c e-stop released, nothing running -> IDLE, lamp green, note on /task_state',
          ex.state is IDLE and b.lamp[-1] == 'green' and seen and seen[-1]['state'] == 'IDLE'
          and seen[-1]['note'] == 'e-stop cleared' and seen[-1]['stop_requested'] is False,
          f'{ex.state} {b.lamp[-2:]} {seen[-1:]}')
    check('13d the log says so', any('ERROR -> IDLE' in l for l in LOG))
    ticks(ex, 3)
    check('13e no further edge, stays IDLE, lamp not re-driven', ex.state is IDLE and b.lamp.count('green') == 1, str(b.lamp))
    # released while a task is still winding down (ERROR + _task_running True
    # is the real transient: _abort_for_estop ran, _run_task not returned yet)
    ex._state = ERR; ex._task_running = True; edges['clr'].append(True)
    ticks(ex, 1)
    check('13f released while a task is winding down: ERROR kept', ex.state is ERR)
    ex._task_running = False; edges['clr'].append(True)
    ticks(ex, 1)
    check('13g the next release edge with nothing running -> IDLE', ex.state is IDLE)
    # released while NOT in ERROR (e.g. IDLE after a command already ran): nothing
    edges['clr'].append(True); n_lamp = len(b.lamp)
    ticks(ex, 1)
    check('13h release edge in IDLE: state and lamp untouched', ex.state is IDLE and len(b.lamp) == n_lamp)
    # a TASK refused by the safety gate under e-stop -> ERROR; release -> IDLE
    ex.devices.estop_active = True
    ex.devices.safe_to_move = lambda: (False, 'hardware e-stop active (/safety/estop=true)')
    ex._command_cb(types.SimpleNamespace(data='TASK scan_test'))
    ticks(ex, 2)
    check('13i TASK under e-stop refused by the gate -> ERROR, nothing ran',
          ex.state is ERR and ex._current_task is None and not any(c[0] == 'goto' for c in ex.mobile.calls),
          f'{ex.state} {ex.mobile.calls}')
    ex.devices.estop_active = False; ex.devices.safe_to_move = lambda: (True, 'ok'); edges['clr'].append(True)
    ticks(ex, 1)
    check('13j release after the refusal -> IDLE (the refused task is NOT re-run)',
          ex.state is IDLE and ex._pending_task is None and not any(c[0] == 'goto' for c in ex.mobile.calls))
    # the REAL NavifraDevices latch: first message false = idle, not a release
    d = te.NavifraDevices.__new__(te.NavifraDevices)
    d._estop = None; d._estop_stamp = 0.0; d._estop_edge_seen = False; d._estop_cleared_seen = False; d._on_estop = None
    Bool = sys.modules['std_msgs.msg'].Bool
    d._cb_estop(Bool(False))
    check('13k NavifraDevices: a first false message latches no cleared edge', not d.take_estop_cleared_edge())
    d._cb_estop(Bool(True)); d._cb_estop(Bool(True)); d._cb_estop(Bool(False)); d._cb_estop(Bool(False))
    check('13l NavifraDevices: true,true,false,false -> one set edge, one cleared edge, then none',
          d.take_estop_edge() and not d.take_estop_edge() and d.take_estop_cleared_edge()
          and not d.take_estop_cleared_edge() and d.estop_active is False)
    # boot shape: true as the FIRST message (fail-safe startup) -> set edge, no cleared edge
    d2 = te.NavifraDevices.__new__(te.NavifraDevices)
    d2._estop = None; d2._estop_stamp = 0.0; d2._estop_edge_seen = False; d2._estop_cleared_seen = False; d2._on_estop = None
    d2._cb_estop(Bool(True))
    check('13m NavifraDevices: true as the first message (fail-safe startup) is a set edge',
          d2.take_estop_edge() and not d2.take_estop_cleared_edge() and d2.estop_active)
    d2._cb_estop(Bool(False))
    check('13n ... and the PLC reset afterwards is a cleared edge', d2.take_estop_cleared_edge())

    # ---- 14. STOP / e-stop while the arm is going HOME before a task starts
    # (2026-12-29 13:25: CHARGE, STOP 2.6 s later during the home move ->
    # _run_task(None) -> TypeError, the executor process died).
    ex, b = make(55.0, docked=False); ex._charge_phase = 'full'
    ex._command_cb(types.SimpleNamespace(data='CHARGE'))

    def home_then_stop():
        ex.arm.calls.append('home')
        ex._command_cb(types.SimpleNamespace(data='STOP'))
    ex.arm.move_to_home = home_then_stop
    crashed = None
    try:
        ticks(ex, 3)
    except Exception as e:      # noqa: BLE001 — the point of the check
        crashed = repr(e)
    check('14a STOP during the pre-task arm home: the executor survives', crashed is None, str(crashed))
    check('14b ... the task is not run: no drive, no lift move, relay untouched',
          not [c for c in ex.mobile.calls if c[0] in ('goto', 'drive')] and ex.lift.calls == [] and not b.relay,
          f'mobile {ex.mobile.calls} lift {ex.lift.calls} relay {b.relay}')
    check('14c ... state IDLE, nothing running or pending, charge phase stopped',
          ex.state == te.MobileManipulatorState.IDLE and not ex._task_running and ex._current_task is None
          and ex._pending_task is None and ex._charge_phase == 'stopped',
          f'state {ex.state} running {ex._task_running} phase {ex._charge_phase}')
    ex.arm.move_to_home = lambda: ex.arm.calls.append('home')
    b.docked = True
    ex._command_cb(types.SimpleNamespace(data='CHARGE'))
    ticks(ex, 30)
    check('14d a CHARGE afterwards runs normally (dock, relay on)',
          ('goto', DOCK) in ex.mobile.calls and b.relay is True, f'{ex.mobile.calls} relay {b.relay}')
    # the same with a hardware e-stop instead of STOP: survives, state stays ERROR
    ex, b = make(55.0, docked=False); ex._charge_phase = 'full'
    ex._command_cb(types.SimpleNamespace(data='TASK scan_test'))

    def home_then_estop():
        ex.arm.calls.append('home'); ex._abort_for_estop()
    ex.arm.move_to_home = home_then_estop
    crashed = None
    try:
        ticks(ex, 2)
    except Exception as e:      # noqa: BLE001
        crashed = repr(e)
    check('14e e-stop during the pre-task arm home: survives, ERROR kept, no scan, no drive',
          crashed is None and ex.state == te.MobileManipulatorState.ERROR and not ex._task_running
          and not [c for c in ex.mobile.calls if c[0] == 'goto']
          and not [c for c in ex.arm.calls if isinstance(c, tuple)],
          f'crashed {crashed} state {ex.state} mobile {ex.mobile.calls} arm {ex.arm.calls}')

    n = sum(1 for c in checks if not c)
    print(f'\n{len(checks) - n}/{len(checks)} checks passed')
    return 1 if n else 0


if __name__ == '__main__':
    sys.exit(main())

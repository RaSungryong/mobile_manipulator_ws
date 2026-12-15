#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Offline checks of the KTL test sequences (robot_ui.ktl_test and the
plugins ktl_localization / ktl_speed_test, 2026-12-10; item 1's plugin
ktl_repeatability is the TCP method since 2026-12-14 and has its own check,
check_ktl_tcp_repeat.py — the base-only sequence is still checked here)
against a fake bridge: a base that "arrives" on a tag with a planted bias
and scatter, front_cam detections with frame noise, and a canned speed-run
result. Records go to a temp dir; nothing touches ROS.

    source devel/setup.bash && python3 src/robot_ui/tools/check_ktl_test.py
"""

import csv
import math
import os
import random
import shutil
import sys
import tempfile
import time

import yaml

import rospy
rospy.get_param = lambda name, default=None: default

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'plugins'))

from apriltag_nav import paths                              # noqa: E402
TMP = tempfile.mkdtemp(prefix='ktl_check_')
paths.KTL_TEST_DIR = TMP                                    # before ktl_test is imported
# ... and the frame folder of the TCP test: a plugin reloads ktl_test, so the
# module constant cannot be patched afterwards (2026-12-14: with the plugin
# file left at DRY_RUN = False this check wrote 4x4 px fake frames into the
# real results/ktl_test)
paths.RESULTS_DIR = os.path.join(TMP, 'results')

from robot_ui import ktl_test as K                          # noqa: E402
from robot_ui import tip_check as TC                        # noqa: E402

N_OK = N_FAIL = 0


def check(cond, what, detail=''):
    global N_OK, N_FAIL
    if cond:
        N_OK += 1
        print(f'  ok   {what}')
    else:
        N_FAIL += 1
        print(f'  FAIL {what}' + (f'  [{detail}]' if detail else ''))


HOME_DEG = TC.home_joints_deg().tolist()


class FakeBridge:
    """Just enough of RosBridge for the three sequences."""

    def __init__(self, bias=None, sd_stop=1.0, seed=1):
        self.holds = []                 # hold_s of every speed request
        self.rng = random.Random(seed)
        self.bias = bias or {}
        self.sd_stop = sd_stop
        self.calls = []
        self.grabs = []
        self.ts = {'state': 'IDLE', 'task': None, 'stamp': time.time() - 10,
                   'charging': False, 'charge_phase': 'working'}
        self._pending = None
        self.tag = 500
        self.stop = (0.0, 0.0)
        self.goto_ok = True
        self.fail_gotos = set()         # 1-based GOTO numbers that fail
        self.wrong_id_gotos = {}        # GOTO number -> id front_cam shows instead
        self.blind_gotos = set()        # GOTO numbers after which no tag is seen
        self.n_goto = 0
        self.instant_gotos = set()      # GOTO numbers that start AND finish between two polls
        self.estop = False
        self.lift_mm = 0.0
        self.joints = list(HOME_DEG)
        self.speed_detail = None
        self.speed_delay = 0.0
        self.cancelled = False

    # ---- states
    def cached_states(self):
        if self._pending:
            name, n = self._pending
            if n == 0:
                self.ts = dict(self.ts, state='MOVING', task=name, stamp=time.time())
                self._pending = (name, 1)
            else:
                self.ts = dict(self.ts, state='IDLE', task=None, stamp=time.time())
                if name == 'battery_undock':
                    self.ts.update(charging=False, charge_phase='working')
                self._pending = None
        return {'task_state': dict(self.ts), 'lift_state': {'height_mm': self.lift_mm},
                'battery_state': {'percentage': 71.5}, 'estop_state': self.estop}

    def send_task_command(self, cmd):
        self.calls.append(('task', cmd))
        if cmd.startswith('GOTO'):
            tag = int(cmd.split()[1])
            self.n_goto += 1
            self._pending = ('goto_%d' % tag, 0)
            if self.n_goto in self.instant_gotos:
                # already on the tag: the executor is back in IDLE before the
                # caller looks even once
                self._pending = None
                self.ts = dict(self.ts, state='IDLE', task=None, stamp=time.time() + 0.01,
                               note="task 'goto_%d' completed" % tag)
            self.goto_ok = self.n_goto not in self.fail_gotos
            if self.goto_ok:
                self.tag = tag
                bx, by = self.bias.get(tag, (0.0, 0.0))
                self.stop = (bx + self.rng.gauss(0, self.sd_stop),
                             by + self.rng.gauss(0, self.sd_stop))
        elif cmd == 'UNDOCK':
            self._pending = ('battery_undock', 0)

    def mobile_snapshot(self):
        return {'result': {'ok': self.goto_ok, 'tag': self.tag,
                           'message': 'arrived' if self.goto_ok else 'tag not visible'},
                'last_known_tag': self.tag, 'front_cam_ok': True, 'estop': self.estop,
                'busy': None, 'emergency_stop': False, 'seq': self.n_goto}

    def latest_detections(self, cam='front_cam', max_age_s=1.0):
        if self.n_goto in self.blind_gotos:
            return []
        tid = self.wrong_id_gotos.get(self.n_goto, self.tag)
        x = (self.stop[0] + self.rng.gauss(0, 0.05)) / 1000.0
        y = (self.stop[1] + self.rng.gauss(0, 0.05)) / 1000.0
        # a neighbour tag further ahead in the same frame: must not be picked
        return [{'id': tid + 1, 'pose_x': 0.25, 'pose_y': 0.003},
                {'id': tid, 'pose_x': x, 'pose_y': y}]

    def arm_snapshot(self):
        return {'pose_valid': True, 'tcp_pose': [0.0] * 6, 'joints': list(self.joints)}

    # ---- frames for the report (no tag in them: the report has nothing to measure)
    def grab_image(self, cam, timeout):
        import numpy as np
        self.grabs.append(cam)
        return np.zeros((48, 64, 3), np.uint8)

    def camera_info(self, cam, timeout):
        return [60.0, 0, 32.0, 0, 60.0, 24.0, 0, 0, 1.0], [0.0] * 5, (64, 48)

    # ---- speed run
    def mobile_speed_test(self, speed, max_distance_m, accel=None, decel=None,
                          hold_s=0.0, timeout=90.0):
        self.calls.append(('speed', speed, round(max_distance_m, 3), accel, decel))
        self.holds.append(hold_s)
        t0 = time.time()
        while time.time() - t0 < self.speed_delay and not self.cancelled:
            time.sleep(0.01)
        if self.cancelled:
            return False, 'ABORTED (stop_requested)', {
                'reached': False, 'end_reason': 'stop_requested', 'v_peak_mps': 0.2,
                'distance_m': 0.1, 'lateral_max_m': 0.0, 'stop_distance_m': 0.05,
                'stop_distance_predicted_m': None}
        d = self.speed_detail or {
            'reached': True, 'end_reason': 'reached', 'v_peak_mps': round(speed * 1.08, 3),
            'v_peak_twist_mps': round(speed * 1.09, 3), 'v_cmd_peak_mps': round(speed * 1.1, 3),
            'distance_m': 1.2, 'lateral_max_m': 0.012, 'lateral_end_m': 0.004,
            'yaw_max_deg': 0.6, 'stop_distance_m': 0.70, 'stop_distance_predicted_m': 0.67,
            'duration_s': 6.1, 'log': '/x/run.csv'}
        return bool(d['reached']), 'speed test: reached' if d['reached'] else 'NOT reached', d

    def mobile_cancel(self):
        self.calls.append(('cancel',))
        self.cancelled = True
        return True, 'preempt stop'


class Ctx:
    def __init__(self, bridge, cancel_after_logs=None):
        self.bridge = bridge
        self.lines = []
        self.cancel_when = None

    def log(self, m):
        self.lines.append(str(m))

    def cancelled(self):
        return bool(self.cancel_when and self.cancel_when(self))

    def sleep(self, t):
        return not self.cancelled()

    def text(self):
        return '\n'.join(self.lines)


def gotos(b):
    return [int(c[1].split()[1]) for c in b.calls if c[0] == 'task' and c[1].startswith('GOTO')]


def read_csv(path):
    with open(path, newline='') as f:
        return list(csv.DictReader(f))


def main():
    print('statistics')
    st = K.repeat_stats([(0, 0), (2, 0), (0, 2), (2, 2)])
    check(abs(st['l_bar_mm'] - math.sqrt(2)) < 1e-9 and abs(st['mean_x_mm'] - 1) < 1e-9
          and abs(st['l_max_mm'] - math.sqrt(2)) < 1e-9,
          'item 1: deviation = distance from the mean stop position (square of side 2 -> 1.414)')
    d = [0, 2, 2, math.hypot(2, 2)]
    db = sum(d) / 4
    check(abs(st['d_bar_mm'] - db) < 1e-9
          and abs(st['d_dev_bar_mm'] - sum(abs(v - db) for v in d) / 4) < 1e-9,
          'item 1: the scalar reading |d - mean d| is reported beside it')
    st = K.repeat_stats([(5.0, 0.0)] * 10)
    check(st['l_bar_mm'] == 0.0 and st['d_bar_mm'] == 5.0,
          'ten identical stops 5 mm off the tag: repeatability 0, distance 5 (the two items differ)')
    ls = K.localization_stats([{'d_mm': 2.0, 'match': True}, {'d_mm': 4.0, 'match': False}])
    check(ls == {'n': 2, 'd_bar_mm': 3.0, 'd_max_mm': 4.0, 'matches': 1}, 'item 2: mean, max, id matches')

    print('measurement at rest')
    b = FakeBridge({105: (1.5, -2.0)}, sd_stop=0.0)
    b.send_task_command('GOTO 105')
    m, why = K.measure_at_rest(Ctx(b), frames=15, settle_s=0.0)
    check(m and m['tag'] == 105 and abs(m['x_mm'] - 1.5) < 0.1 and abs(m['y_mm'] + 2.0) < 0.1
          and m['n'] == 15 and abs(m['d_mm'] - 2.5) < 0.1,
          'median of 15 distinct frames, the tag nearest the crosshair (not the neighbour ahead)',
          str(m))
    b.blind_gotos = {1}
    t0 = time.time()
    m, why = K.measure_at_rest(Ctx(b), frames=15, settle_s=0.0, timeout_s=0.3)
    check(m is None and 'only 0 frame' in why and time.time() - t0 < 2.0,
          'no tag in view -> no value, with the reason', why)

    print('item 1 — repeatability')
    b = FakeBridge({105: (1.0, 2.0), 106: (-0.5, 1.0)}, sd_stop=1.0)
    c = Ctx(b)
    r = K.run_repeatability(c, K.RepeatSettings(105, 106, count=10, settle_s=0.0))
    g = gotos(b)
    check(g == [105] + [106, 105] * 10, 'one positioning GOTO 105, then 106 / 105 alternating ten times',
          str(g))
    rows = read_csv(os.path.join(r['dir'], 'runs.csv'))
    check(len(rows) == 20 and all(x['valid'] == '1' and x['used'] == '1' for x in rows)
          and rows[0]['from_tag'] == '105' and rows[0]['commanded_tag'] == '106'
          and rows[0]['recognised_tag'] == '106' and rows[0]['battery_pct'] == '71.5',
          'runs.csv: 20 arrivals, the positioning drive is not in it')
    t = {x['tag']: x for x in r['tags']}
    check(r['complete'] and r['pass'] and t[105]['n'] == 10 and t[106]['n'] == 10
          and 0.5 < t[105]['l_bar_mm'] < 2.5 and abs(t[105]['mean_x_mm'] - 1.0) < 1.0
          and abs(t[106]['mean_y_mm'] - 1.0) < 1.0,
          'PASS with 1 mm of stop scatter; the mean position recovers the planted bias',
          f"{t[105]['l_bar_mm']}, {t[106]['l_bar_mm']}")
    xs = [(float(x['x_mm']), float(x['y_mm'])) for x in rows if x['commanded_tag'] == '105']
    check(abs(K.repeat_stats(xs)['l_bar_mm'] - t[105]['l_bar_mm']) < 0.02,
          'the summary value is recomputable from runs.csv')
    sm = yaml.safe_load(open(os.path.join(r['dir'], 'summary.yaml')))
    check(sm['result']['pass'] is True and sm['settings']['count'] == 10 and 'software_commit' in sm
          and os.path.isfile(os.path.join(r['dir'], 'summary.csv')),
          'summary.yaml carries the result, the settings and the software commit')

    b = FakeBridge({}, sd_stop=14.0)
    r = K.run_repeatability(Ctx(b), K.RepeatSettings(105, 106, count=10, settle_s=0.0))
    check(r['complete'] and not r['pass'] and max(x['l_bar_mm'] for x in r['tags']) > 10.0,
          '14 mm of stop scatter -> complete but FAIL')

    b = FakeBridge({}, sd_stop=1.0)
    b.fail_gotos = {4}                       # positioning, 106, 105, [106 fails]
    c = Ctx(b)
    r = K.run_repeatability(c, K.RepeatSettings(105, 106, count=10, settle_s=0.0))
    g = gotos(b)
    rows = read_csv(os.path.join(r['dir'], 'runs.csv'))
    check(g[:6] == [105, 106, 105, 106, 105, 106] and len(g) == 23 and r['complete'] and r['pass']
          and sum(1 for x in rows if x['valid'] == '0') == 1 and 'GOTO 106 failed' in rows[2]['note']
          and all(x['n'] == 10 for x in r['tags']),
          'a failed arrival is recorded invalid, the robot returns to the leg start, the leg repeats',
          str(g[:8]))
    b = FakeBridge({}, sd_stop=1.0)
    b.fail_gotos = {2, 4, 6}
    r = K.run_repeatability(Ctx(b), K.RepeatSettings(105, 106, count=10, settle_s=0.0))
    check(not r['complete'] and not r['pass'] and 'invalid arrivals in a row' in r['stopped'],
          'three invalid arrivals in a row stop the test, result incomplete', str(r['stopped']))
    b = FakeBridge({}, sd_stop=1.0)
    b.wrong_id_gotos = {2: 107}
    r = K.run_repeatability(Ctx(b), K.RepeatSettings(105, 106, count=3, settle_s=0.0))
    rows = read_csv(os.path.join(r['dir'], 'runs.csv'))
    check(rows[0]['valid'] == '0' and 'recognised tag 107' in rows[0]['note'] and r['complete'],
          'an arrival where front_cam shows another tag is invalid')

    for name, mut, word in (
            ('the same tag twice', lambda b, s: setattr(s, 'tag_b', 105), 'two different tags'),
            ('a busy executor', lambda b, s: b.ts.update(state='SCANNING', task='x'), 'busy'),
            ('an active e-stop', lambda b, s: setattr(b, 'estop', True), 'e-stop'),
            ('a tag that is not in map.yaml', lambda b, s: setattr(s, 'tag_b', 999), 'not in map.yaml')):
        b = FakeBridge()
        s = K.RepeatSettings(105, 106, settle_s=0.0)
        mut(b, s)
        c = Ctx(b)
        r = K.run_repeatability(c, s)
        check(r is None and gotos(b) == [] and word in c.text(), f'refused with {name}, nothing driven')
    b = FakeBridge()
    c = Ctx(b)
    r = K.run_repeatability(c, K.RepeatSettings(105, 106, dry_run=True))
    check(r is None and b.calls == [] and 'DRY RUN' in c.text() and 'front_cam now: tag 500' in c.text(),
          'dry run: reads the current view, sends nothing')
    b = FakeBridge()
    b.ts.update(charging=True, charge_phase='charging')
    r = K.run_repeatability(Ctx(b), K.RepeatSettings(105, 106, count=2, settle_s=0.0))
    check(b.calls[0] == ('task', 'UNDOCK') and r['complete'], 'charging on the dock: UNDOCK first')
    b = FakeBridge()
    c = Ctx(b)
    c.cancel_when = lambda ctx: b.n_goto >= 5
    r = K.run_repeatability(c, K.RepeatSettings(105, 106, count=10, settle_s=0.0))
    check(r['stopped'] == 'cancelled' and not r['complete'] and len(gotos(b)) <= 6
          and os.path.isfile(os.path.join(r['dir'], 'summary.yaml')),
          'Stop: no further drive, the partial result is still written')

    print('a GOTO that finishes between two polls (the base already stands on the tag)')
    b = FakeBridge({105: (0.0, 0.0)}, 0.0)
    b.instant_gotos = {1}
    ok, msg, _t = TC._goto(Ctx(b), 105)
    check(ok, f'accepted on the completion note + a new mobile seq ({msg})')
    b = FakeBridge({105: (0.0, 0.0)}, 0.0)
    b.tag = 105
    # the same note left by an EARLIER goto_105, republished with a fresh stamp,
    # while this command is never picked up: not a completion
    b.ts = dict(b.ts, state='IDLE', task=None, stamp=time.time() + 5.0,
                note="task 'goto_105' completed")
    ok, msg = TC._wait_task(Ctx(b), 'goto_105', 5.0, ack_s=0.5, finished=lambda: False)
    check(not ok and 'did not start' in msg, 'a stale completion note without a new seq is not accepted')
    ok, msg = TC._wait_task(Ctx(b), 'goto_105', 5.0, ack_s=0.5)
    check(not ok and 'did not start' in msg, 'without the evidence callback the old rule stands')

    print('item 2 — localization')
    TAGS = [102, 105, 107, 109, 111, 114, 116, 119, 122, 124]
    b = FakeBridge({t: (2.0, 1.0) for t in TAGS}, sd_stop=0.5)
    c = Ctx(b)
    r = K.run_localization(c, K.LocalizeSettings(TAGS, settle_s=0.0))
    rows = read_csv(os.path.join(r['dir'], 'runs.csv'))
    check(gotos(b) == TAGS and len(rows) == 10 and r['complete'] and r['pass'] and r['matches'] == 10
          and 1.5 < r['d_bar_mm'] < 3.0 and rows[0]['commanded_tag'] == '102'
          and rows[0]['recognised_tag'] == '102' and rows[0]['match'] == '1',
          'ten tags, one arrival each; mean distance = the planted 2.2 mm offset; 10/10 recognised',
          str(r))
    img_dir = os.path.join(K.IMAGE_ROOT, os.path.basename(r['dir']))
    names = sorted(f for f in os.listdir(img_dir) if f.endswith('.png'))
    cam = yaml.safe_load(open(os.path.join(img_dir, 'camera.yaml')))
    check(names == ['t%02d_tag%d.png' % (i + 1, t) for i, t in enumerate(TAGS)]
          and [x['image'] for x in rows] == names and b.grabs == ['front_cam'] * 10
          and cam['camera'] == 'front_cam' and cam['image_size'] == [64, 48] and len(cam['K']) == 9
          and 'ground_plane' in cam,
          'one front_cam frame per stop, named by order and commanded tag, and camera.yaml beside them')
    check(os.path.isfile(os.path.join(img_dir, 'report.html'))
          and os.path.isfile(os.path.join(K.IMAGE_ROOT, 'index.html'))
          and r.get('report') and '/ktl/' in c.text() and img_dir.startswith(TMP),
          'the report page and the index are written when the run ends (temp dir)')
    b = FakeBridge({t: (2.0, 1.0) for t in TAGS}, sd_stop=0.5)
    r2 = K.run_localization(Ctx(b), K.LocalizeSettings(TAGS, settle_s=0.0, save_images=False))
    # (two runs inside one second share a record name, so the folder test
    # only applies when the names differ)
    check(r2['pass'] and b.grabs == [] and 'report' not in r2
          and (os.path.basename(r2['dir']) == os.path.basename(r['dir'])
               or not os.path.isdir(os.path.join(K.IMAGE_ROOT, os.path.basename(r2['dir'])))),
          'save_images off: no frame, no folder, no report — the result is the same')
    b = FakeBridge({}, sd_stop=0.5)
    b.wrong_id_gotos = {3: 108}
    r = K.run_localization(Ctx(b), K.LocalizeSettings(TAGS, settle_s=0.0))
    check(r['complete'] and not r['pass'] and r['matches'] == 9,
          'one recognised tag differs from the commanded one -> FAIL although the distance is small')
    b = FakeBridge({t: (9.0, 9.0) for t in TAGS}, sd_stop=0.5)
    r = K.run_localization(Ctx(b), K.LocalizeSettings(TAGS, settle_s=0.0))
    check(r['complete'] and not r['pass'] and r['d_bar_mm'] > 10.0, 'mean distance 12.7 mm -> FAIL')
    b = FakeBridge()
    b.fail_gotos = {2}
    r = K.run_localization(Ctx(b), K.LocalizeSettings(TAGS, settle_s=0.0))
    g = gotos(b)
    check(r['complete'] and g[:3] == [102, 105, 105] and len(g) == 11,
          'a failed arrival is retried once at the same tag')
    b = FakeBridge()
    b.fail_gotos = {2, 3}
    r = K.run_localization(Ctx(b), K.LocalizeSettings(TAGS, settle_s=0.0))
    check(not r['complete'] and not r['pass'] and 'tag 105' in r['stopped'] and r['n'] == 1,
          'two failures at one tag stop the test, result incomplete')
    b = FakeBridge()
    c = Ctx(b)
    r = K.run_localization(c, K.LocalizeSettings([102, 102, 105], settle_s=0.0))
    check(r is None and gotos(b) == [], 'a tag listed twice is refused')

    print('item 3 — speed ladder')
    def rowsf(*specs):
        return [{'run_id': str(i), 'target_mps': str(t), 'clean': str(cl)} for i, (t, cl) in enumerate(specs)]
    a = K.ladder_check
    check(a(0.3, [])[0] and not a(0.5, [])[0] and not a(1.0, [])[0], 'no runs yet: 0.3 allowed, 0.5 and 1.0 refused')
    r1 = rowsf((0.3, 1))
    check(a(0.5, r1)[0] and not a(0.7, r1)[0], 'one clean 0.3 run: 0.5 allowed, 0.7 refused')
    r2 = rowsf((0.3, 1), (0.5, 1))
    check(not a(0.7, r2)[0] and '1 clean run(s) of the 2' in a(0.7, r2)[1], 'one clean 0.5 run is not enough for 0.7',
          a(0.7, r2)[1])
    r3 = rowsf((0.3, 1), (0.5, 1), (0.5, 1))
    check(a(0.7, r3)[0] and a(0.6, r3)[0] and not a(0.85, r3)[0], 'two clean 0.5 runs: up to 0.7 allowed, 0.85 refused')
    check(not a(0.7, rowsf((0.3, 1), (0.5, 1), (0.5, 0)))[0], 'a run that was not clean does not count')
    check(not a(0.7, r3, reject=['2'])[0], 'a run listed in REJECT_RUNS does not count')
    r5 = rowsf((0.3, 1), (0.5, 1), (0.5, 1), (0.7, 1), (0.7, 1), (0.85, 1), (0.85, 1))
    check(a(1.0, r5)[0] and not a(1.0, r5[:-1])[0], '1.0 m/s only after two clean runs at 0.85')
    cv = K.clean_verdict
    good = {'reached': True, 'lateral_max_m': 0.02, 'stop_distance_m': 0.7, 'stop_distance_predicted_m': 0.67}
    check(cv(True, good) == (True, '') and not cv(False, dict(good, reached=False, end_reason='not_reached'))[0]
          and not cv(True, dict(good, lateral_max_m=0.13))[0]
          and not cv(True, dict(good, stop_distance_m=1.2))[0]
          and cv(True, dict(good, stop_distance_m=1.918, stop_distance_predicted_m=2.30))[0],
          'clean = reached, within 100 mm of the line, stop distance at most 0.3 m BEYOND the prediction')

    print('item 3 — the run')
    runs_csv = os.path.join(TMP, 'speed', 'speed_runs.csv')

    def speed(b, **kw):
        c = Ctx(b)
        kw.setdefault('countdown_s', 2)
        s = K.SpeedSettings(runs_csv=runs_csv, **kw)
        return K.run_speed(c, s), c

    b = FakeBridge()
    r, c = speed(b, target_mps=0.3, free_straight_m=0.0, armed=True)
    check(r is None and b.calls == [] and 'FREE_STRAIGHT_M is not set' in c.text(), 'refused until the free straight is entered')
    r, c = speed(b, target_mps=0.3, free_straight_m=2.0, armed=True)
    check(r is None and b.calls == [] and 'needs about 0.6 m and the budget is 0.0 m' in c.text(),
          'refused when the free straight minus 2 m is shorter than the run', c.lines[-1])
    r, c = speed(b, target_mps=0.5, free_straight_m=6.0, armed=True)
    check(r is None and b.calls == [] and 'above the 0.30 m/s step' in c.text(), '0.5 m/s as the first run is refused')
    r, c = speed(b, target_mps=0.3, free_straight_m=3.0, armed=False)
    check(r is None and b.calls == [] and 'NOT ARMED' in c.text(), 'not armed: plan and checks only, nothing sent')
    for name, mut, word in (
            ('the arm away from home', lambda b: b.joints.__setitem__(1, b.joints[1] + 20), 'home pose'),
            ('the lift raised', lambda b: setattr(b, 'lift_mm', 50.0), 'lift is at 50 mm'),
            ('the robot charging', lambda b: b.ts.update(charging=True), 'charging'),
            ('the e-stop active', lambda b: setattr(b, 'estop', True), 'e-stop'),
            ('a task running', lambda b: b.ts.update(state='MOVING', task='goto_105'), 'busy')):
        b2 = FakeBridge()
        mut(b2)
        r, c = speed(b2, target_mps=0.3, free_straight_m=3.0, armed=True)
        check(r is None and b2.calls == [] and word in c.text(), f'refused with {name}')

    real_call = FakeBridge.mobile_speed_test
    del FakeBridge.mobile_speed_test
    try:
        r, c = speed(FakeBridge(), target_mps=0.3, free_straight_m=3.0, armed=True)
        check(r is None and 'restart the stack' in c.text(),
              'a UI node without the speed call says to restart')
    finally:
        FakeBridge.mobile_speed_test = real_call

    b = FakeBridge()
    r, c = speed(b, target_mps=0.3, free_straight_m=3.0, armed=True)
    rows = read_csv(runs_csv)
    check(r and r[0] and b.calls == [('speed', 0.3, 1.0, 0.3, 0.3)] and 'starting in 2 s' in c.text()
          and 'starting in 1 s' in c.text(),
          'armed: countdown, then ONE request with budget = free straight - 2 m', str(b.calls))
    check(len(rows) == 1 and list(rows[0].keys()) == K.SPEED_COLS and rows[0]['clean'] == '1'
          and rows[0]['target_mps'] == '0.3' and rows[0]['tape_distance_m'] == ''
          and rows[0]['v_peak_mps'] == '0.324' and rows[0]['battery_pct'] == '71.5',
          'the run is appended to speed_runs.csv with a blank tape column', str(rows[0])[:120])
    check('0.50 m/s needs 2 more clean run(s)' in c.text(), 'the log names the next step', c.lines[-1])
    r, c = speed(b, target_mps=0.5, free_straight_m=4.0, armed=True)
    check(r and r[0] and b.calls[-1][:3] == ('speed', 0.5, 2.0), 'after the clean 0.3 run a 0.5 run is accepted')
    b.speed_detail = {'reached': False, 'end_reason': 'not_reached', 'v_peak_mps': 0.61,
                      'distance_m': 3.0, 'lateral_max_m': 0.01}
    r, c = speed(b, target_mps=0.5, free_straight_m=4.0, armed=True)
    rows = read_csv(runs_csv)
    check(r and not r[0] and rows[-1]['clean'] == '0' and 'not reached' in rows[-1]['clean_note']
          and not K.ladder_check(0.7, rows)[0],
          'a run that did not reach its speed is recorded, not clean, and unlocks nothing')
    b.speed_detail = None
    b2 = FakeBridge()
    c2 = Ctx(b2)
    c2.cancel_when = lambda ctx: any('starting in' in l for l in ctx.lines)
    r = K.run_speed(c2, K.SpeedSettings(0.3, 3.0, armed=True, runs_csv=runs_csv))
    check(r is None and b2.calls == [] and 'nothing moved' in c2.text(), 'Stop during the countdown: nothing is sent')
    b3 = FakeBridge()
    b3.speed_delay = 1.0
    c3 = Ctx(b3)
    armed = []
    c3.cancel_when = lambda ctx: bool(b3.calls) and (armed.append(1) or len(armed) > 3)
    r = K.run_speed(c3, K.SpeedSettings(0.3, 3.0, armed=True, countdown_s=0, runs_csv=runs_csv))
    check(r and not r[0] and ('cancel',) in b3.calls and read_csv(runs_csv)[-1]['end_reason'] == 'stop_requested',
          'Stop during the run: /mobile/cancel is sent, the aborted run is recorded')

    print('item 3 — hold at speed, time at the target, older record files')
    ts = os.path.join(TMP, 'series.csv')
    with open(ts, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['t_s', 'phase', 'v_meas'])
        for i in range(101):                      # 0 .. 5 s, 0.05 s steps
            t = i * 0.05
            v = 1.02 if (1.0 <= t <= 2.5) or (3.0 <= t <= 3.4) else 0.6
            w.writerow([round(t, 2), 'x', v])
    check(K.time_at_target(ts, 1.0) == 1.5 and K.time_at_target(ts, 1.05) == 0.0
          and K.time_at_target('/nonexistent.csv', 1.0) is None,
          'time at the target = the longest unbroken stretch of the measured speed',
          str(K.time_at_target(ts, 1.0)))
    old_csv = os.path.join(TMP, 'speed_old', 'speed_runs.csv')
    os.makedirs(os.path.dirname(old_csv))
    old_cols = [c for c in K.SPEED_COLS if c not in ('hold_s', 't_at_target_s')]
    with open(old_csv, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=old_cols)
        w.writeheader()
        w.writerow(dict({c: '' for c in old_cols}, run_id='A', target_mps='0.3', reached='1',
                        clean='1', tape_distance_m='0.39', log='/nonexistent.csv'))
        w.writerow(dict({c: '' for c in old_cols}, run_id='B', target_mps='1.0', reached='1',
                        clean='1', v_peak_mps='1.07', log=ts))
    b = FakeBridge()
    b.speed_detail = {'reached': True, 'end_reason': 'reached', 'v_peak_mps': 1.07,
                      'distance_m': 4.8, 'lateral_max_m': 0.001, 'stop_distance_m': 1.9,
                      'stop_distance_predicted_m': 2.2, 'log': ts}       # 0.3 m short: clean
    c = Ctx(b)
    r = K.run_speed(c, K.SpeedSettings(1.0, 7.4, hold_s=1.0, armed=True, countdown_s=0,
                                       ladder=[(0.3, 1)], runs_csv=old_csv))
    rows = read_csv(old_csv)
    check(r and r[0] and b.holds == [1.0] and b.calls == [('speed', 1.0, 5.4, 0.3, 0.3)]
          and '1.0 s held at that speed' in c.text() and 'expected travel about 5.3 m' in c.text(),
          'HOLD_S reaches the base with the request; the plan counts its travel', str(b.calls))
    check(len(rows) == 3 and all(list(x.keys()) == K.SPEED_COLS for x in rows)
          and rows[0]['hold_s'] == '0.0' and rows[0]['tape_distance_m'] == '0.39'
          and rows[0]['t_at_target_s'] == '' and rows[1]['t_at_target_s'] == '1.5'
          and rows[1]['v_peak_mps'] == '1.07' and rows[2]['hold_s'] == '1.0'
          and rows[2]['t_at_target_s'] == '1.5' and rows[2]['clean'] == '1',
          'an older speed_runs.csv gains the two columns, keeps its cells, takes the new row',
          str(rows[2])[:160])
    check('at or above 1.00 m/s for 1.50 s' in c.text(), 'the log states the time at the target')
    r = K.run_speed(Ctx(b), K.SpeedSettings(1.0, 7.0, hold_s=1.0, armed=True, countdown_s=0,
                                            ladder=[(0.3, 1)], runs_csv=old_csv))
    check(r is None and len(b.calls) == 1, 'a hold the free straight cannot take is refused')

    print('item 3 — drive log and report when a run ends')
    full = os.path.join(TMP, 'speed', '20990101_000000_v1.00.csv')
    os.makedirs(os.path.dirname(full), exist_ok=True)
    with open(full, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['t_s', 'phase', 'cmd_v', 'cmd_w', 'v_meas', 'v_twist', 's_m', 'lateral_m',
                    'yaw_err_deg', 'odom_age_s'])
        dist = 0.0
        for i in range(401):                      # 8 s at 20 ms: up, 1 s held, down
            t = i * 0.02
            cmd = min(0.3 * t, 1.05) if t < 4.5 else max(0.0, 1.05 - 0.3 * (t - 4.5))
            v = max(0.0, cmd - 0.03) if t < 4.5 else cmd + 0.03 * (cmd > 0)
            dist += v * 0.02
            ph = 'accel' if t < 3.5 else 'hold' if t < 4.5 else 'decel' if cmd > 0 else 'settle'
            w.writerow([round(t, 4), ph, round(cmd, 4), 0.0, round(v, 4), round(v, 4),
                        round(dist, 4), 0.001, 0.0, 0.015])
    b = FakeBridge()
    b.speed_detail = {'reached': True, 'end_reason': 'reached', 'v_peak_mps': 1.05,
                      'distance_m': 4.2, 'lateral_max_m': 0.001, 'stop_distance_m': 1.9,
                      'stop_distance_predicted_m': 2.2, 'log': full}
    c = Ctx(b)
    runs2 = os.path.join(TMP, 'speed_rep', 'speed_runs.csv')
    r = K.run_speed(c, K.SpeedSettings(1.0, 7.4, hold_s=1.0, armed=True, countdown_s=0,
                                       ladder=[(0.3, 0)], runs_csv=runs2))
    rep = os.path.join(K.IMAGE_ROOT, '20990101_000000_v1.00_speed')
    page = open(os.path.join(rep, 'report.html'), encoding='utf-8').read() if os.path.isdir(rep) else ''
    txt = c.text()
    check(r and r[0] and 'drive log of run' in txt and 'measured [m/s]' in txt
          and sum(1 for ln in c.lines if ln.rstrip().endswith('*')) >= 2
          and '1 m/s REACHED' in txt and '/ktl/20990101_000000_v1.00_speed/report.html' in txt,
          'the drive log is printed into the script log, rows at or above 1 m/s starred')
    check('✓ 달성' in page and '<polyline' in page and 'drive_log.csv' in page
          and os.path.isfile(os.path.join(rep, 'drive_log.csv')) and rep.startswith(TMP)
          and '항목 3' in open(os.path.join(K.IMAGE_ROOT, 'index.html'), encoding='utf-8').read(),
          'report page with the speed graph + a copy of the time series, listed in the index (temp dir)')
    from robot_ui import ktl_report as KR
    st = KR.speed_stats(KR.read_speed_log(full), 1.0)
    check(abs(st['v_peak'] - 1.05) < 0.031 and st['reached'] and st['above'] is not None
          and 1.0 < st['above'][2] < 1.6 and not KR.speed_stats(KR.read_speed_log(full), 1.2)['reached'],
          'peak and the unbroken time at or above the goal are read from the time series',
          str(st['above']))

    print('the plugin files')
    import ktl_repeatability as P1
    import ktl_localization as P2
    import ktl_speed_test as P3
    check(P3.ARMED is False and P3.FREE_STRAIGHT_M == 0.0 and 0.3 <= P3.TARGET_SPEED_MPS <= 1.0
          and P1.DRY_RUN is True and len(P2.TAGS) == 10 and (P1.TAG_FIRST, P1.TAG_SECOND) == (106, 105),
          'defaults: speed test not armed, no free straight entered; item 1 a dry run; 10 tags')
    known = K._map_tags()
    check(all(t in known for t in P2.TAGS + [P1.TAG_FIRST, P1.TAG_SECOND]), 'every default tag is in map.yaml')
    b = FakeBridge()
    c = Ctx(b)
    P3.run(c)
    check(b.calls == [] and 'FREE_STRAIGHT_M is not set' in c.text(), 'ktl_speed_test as shipped moves nothing')
    # ktl_repeatability is the TCP method since 2026-12-14 (its own check:
    # check_ktl_tcp_repeat.py); the base-only sequence stays in the module.
    b = FakeBridge({}, sd_stop=1.0)
    c = Ctx(b)
    K.run_repeatability(c, K.RepeatSettings(settle_s=0.0))
    check(len(gotos(b)) == 21 and 'item 1: PASS' in c.text(),
          'the base-only reference sequence (run_repeatability) still runs end to end', c.lines[-1])
    b = FakeBridge({}, sd_stop=1.0)
    c = Ctx(b)
    P2.SETTLE_S = 0.0
    P2.DRY_RUN = False          # whichever way the file was left after a real run
    P2.run(c)
    check(gotos(b) == P2.TAGS and 'item 2: PASS' in c.text(), 'ktl_localization runs end to end', c.lines[-1])
    check(all(d.startswith(TMP) for d in [K.KTL_DIR, K.SPEED_DIR]),
          'every record of this check went to the temp dir')

    shutil.rmtree(TMP, ignore_errors=True)
    print(f'\n{N_OK} ok, {N_FAIL} failed')
    sys.exit(0 if N_FAIL == 0 else 1)


if __name__ == '__main__':
    main()

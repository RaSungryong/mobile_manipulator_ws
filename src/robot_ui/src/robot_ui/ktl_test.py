#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
KTL mobile-platform tests (docs/ktl_mobilerobot_test, 2026-12-10) — the
sequences behind the three Scripts-tab plugins:

    ktl_repeatability   item 1: round trips between two tags; at every
                        arrival the at-rest "tag centre vs FOV centre"
                        offset; 10 per tag; mean deviation per tag <= 10 mm
    ktl_localization    item 2: ten tags, one arrival each; recognised tag
                        id + the same offset; mean <= 10 mm
    ktl_speed_test      item 3: straight top-speed run from where the
                        operator put the robot; ladder 0.3 -> 0.5 -> 0.7 ->
                        0.85 -> 1.0 m/s, the next step only after the
                        previous one ran clean

The evaluation methods are the user's (05_decisions_kr.md D-03 .. D-06);
the formulas are in 02_evaluation_method_kr.md.

The measured value of items 1 and 2
-----------------------------------
front_cam's detection of the tag at rest, AFTER the GOTO has finished (the
base has arrived, aligned and — after a reverse arrival — re-seated on the
forward column): `pose_x`, `pose_y` of /front_cam/tag_detections, i.e. the
tag centre relative to the crosshair of the operator's overlay, in the
floor plane. x + = ahead of the crosshair, y + = to the robot's right; the
overlay prints the same two numbers as `offset: (x mm, y mm)`. One value =
the median over `frames` distinct frames. (nav_log's `camera_center_offset_
from_tag_mm` of the same stop is the same vector with the opposite sign.)

Nothing here commands a device directly: GOTO goes through /task_command
(task_executor homes the arm, mobile_node drives and aligns), the speed run
through mobile_node's /mobile/move_cmd.
"""

import csv
import math
import os
import subprocess
import threading
import time

import yaml

from apriltag_nav import paths
from robot_ui.tip_check import (HOME_JOINT_TOL_DEG, _arm_pose, _goto, _lift_m,
                                _task_state, _wait_task, home_joints_deg)

KTL_DIR = getattr(paths, 'KTL_TEST_DIR',
                  os.path.join(paths.LOG_DIR, 'apriltag_nav', 'ktl_test'))
SPEED_DIR = os.path.join(KTL_DIR, 'speed')
SPEED_RUNS_CSV = os.path.join(SPEED_DIR, 'speed_runs.csv')

LIMIT_MM = 10.0                      # the target of items 1 and 2
# Item 3 ladder: (stage speed, clean runs needed before going ABOVE it).
LADDER = [(0.3, 1), (0.5, 2), (0.7, 2), (0.85, 2)]
CLEAN_LATERAL_M = 0.10               # a clean run stays this close to its line
CLEAN_STOP_DIFF_M = 0.30             # and stops no more than this BEYOND the prediction
                                     # (one-sided since 2026-12-10: the prediction assumes
                                     # 0.3 s of latency and the base stops 13-31 % short of it)


# ---------------------------------------------------------------- statistics
def repeat_stats(points):
    """Item 1 numbers of one tag from its at-rest offsets [(x_mm, y_mm)].

    l_i   = distance of stop i from the MEAN stop position of this tag
    l_bar = mean of l_i                  <- the repeatability value
    d_i   = |offset i| ; d_dev_bar = mean |d_i - mean d| (the scalar reading
            of "deviation"; never larger than l_bar's vector reading by much,
            reported beside it)
    """
    n = len(points)
    if n == 0:
        return None
    mx = sum(p[0] for p in points) / n
    my = sum(p[1] for p in points) / n
    l = [math.hypot(p[0] - mx, p[1] - my) for p in points]
    d = [math.hypot(p[0], p[1]) for p in points]
    d_bar = sum(d) / n
    return {'n': n, 'mean_x_mm': mx, 'mean_y_mm': my,
            'l_bar_mm': sum(l) / n, 'l_max_mm': max(l),
            'd_bar_mm': d_bar, 'd_max_mm': max(d),
            'd_dev_bar_mm': sum(abs(v - d_bar) for v in d) / n}


def localization_stats(rows):
    """Item 2 numbers from rows [{'d_mm', 'match'}]."""
    n = len(rows)
    if n == 0:
        return None
    d = [r['d_mm'] for r in rows]
    return {'n': n, 'd_bar_mm': sum(d) / n, 'd_max_mm': max(d),
            'matches': sum(1 for r in rows if r['match'])}


def _median(v):
    s = sorted(v)
    n = len(s)
    return s[n // 2] if n % 2 else 0.5 * (s[n // 2 - 1] + s[n // 2])


def _sd(v):
    n = len(v)
    if n < 2:
        return 0.0
    m = sum(v) / n
    return math.sqrt(sum((x - m) ** 2 for x in v) / (n - 1))


# ---------------------------------------------------------------- measurement
def measure_at_rest(ctx, frames=15, settle_s=1.0, timeout_s=5.0, min_frames=None):
    """The tag under front_cam, at rest: median offset over `frames`
    distinct detection frames. Returns (result, reason); result is None
    when too few frames showed a tag.

    result: tag (the id seen in most frames — the tag the robot recognises
    itself to be on), x_mm, y_mm, d_mm, n, sd_x_mm, sd_y_mm, ids."""
    bridge = ctx.bridge
    min_frames = max(3, frames // 2) if min_frames is None else min_frames
    if not ctx.sleep(settle_s):
        return None, 'cancelled'
    seen = []
    last_sig = None
    t0 = time.time()
    while len(seen) < frames and time.time() - t0 < timeout_s:
        dets = bridge.latest_detections('front_cam', max_age_s=0.5)
        sig = tuple((d['id'], d['pose_x'], d['pose_y']) for d in dets)
        if dets and sig != last_sig:
            last_sig = sig
            near = min(dets, key=lambda d: math.hypot(d['pose_x'], d['pose_y']))
            seen.append((int(near['id']), 1000.0 * near['pose_x'], 1000.0 * near['pose_y']))
        if not ctx.sleep(0.02):
            return None, 'cancelled'
    if len(seen) < min_frames:
        return None, (f'front_cam showed a tag in only {len(seen)} frame(s) in '
                      f'{timeout_s:.0f} s (need {min_frames})')
    ids = sorted(set(s[0] for s in seen))
    tag = max(ids, key=lambda i: sum(1 for s in seen if s[0] == i))
    xs = [s[1] for s in seen if s[0] == tag]
    ys = [s[2] for s in seen if s[0] == tag]
    x, y = _median(xs), _median(ys)
    return {'tag': tag, 'x_mm': x, 'y_mm': y, 'd_mm': math.hypot(x, y),
            'n': len(xs), 'sd_x_mm': _sd(xs), 'sd_y_mm': _sd(ys), 'ids': ids}, 'ok'


# ---------------------------------------------------------------- records
def _git_commit():
    try:
        out = subprocess.run(['git', '-C', paths.WS_DIR, 'rev-parse', '--short', 'HEAD'],
                             stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, timeout=3)
        dirty = subprocess.run(['git', '-C', paths.WS_DIR, 'status', '--porcelain',
                                '--untracked-files=no'],
                               stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, timeout=5)
        c = out.stdout.decode().strip()
        return (c + ('+local changes' if dirty.stdout.strip() else '')) if c else None
    except Exception:
        return None


def _battery_pct(bridge):
    b = (bridge.cached_states() or {}).get('battery_state') or {}
    p = b.get('percentage')
    return None if p is None else round(float(p), 1)


class Record:
    """One session folder: runs.csv (a row per arrival, flushed at once),
    session.yaml, and summary.csv / summary.yaml at the end."""

    def __init__(self, name, cols, settings, root=None):
        self.dir = os.path.join(root or KTL_DIR, time.strftime('%Y%m%d_%H%M%S') + '_' + name)
        os.makedirs(self.dir, exist_ok=True)
        self.cols = cols
        self._f = open(os.path.join(self.dir, 'runs.csv'), 'w', newline='')
        self._w = csv.DictWriter(self._f, fieldnames=cols, extrasaction='ignore')
        self._w.writeheader()
        self._f.flush()
        self.session = {'test': name, 'started': time.strftime('%Y-%m-%d %H:%M:%S'),
                        'software_commit': _git_commit(), 'settings': settings}
        self._dump('session.yaml', self.session)

    def _dump(self, fname, data):
        tmp = os.path.join(self.dir, fname + '.tmp')
        with open(tmp, 'w') as f:
            yaml.safe_dump(data, f, sort_keys=False, allow_unicode=True)
        os.replace(tmp, os.path.join(self.dir, fname))

    def row(self, **kw):
        self._w.writerow({k: ('' if v is None else v) for k, v in kw.items()})
        self._f.flush()

    def summary(self, rows, cols, extra):
        with open(os.path.join(self.dir, 'summary.csv'), 'w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=cols, extrasaction='ignore')
            w.writeheader()
            w.writerows(rows)
        data = dict(self.session)
        data['finished'] = time.strftime('%Y-%m-%d %H:%M:%S')
        data.update(extra)
        self._dump('summary.yaml', data)

    def close(self):
        try:
            self._f.close()
        except Exception:
            pass


def _r(v, nd=2):
    return None if v is None else round(float(v), nd)


# ---------------------------------------------------------------- preflight
def _map_tags():
    with open(paths.MAP_PATH) as f:
        m = yaml.safe_load(f)
    return m.get('tags', m)


def _preflight_drive(ctx, tags, undock_if_charging):
    """Common checks before a GOTO sequence. Returns None or the reason."""
    bridge = ctx.bridge
    known = _map_tags()
    missing = [t for t in tags if int(t) not in known]
    if missing:
        return f'tag(s) {missing} are not in map.yaml'
    st = bridge.mobile_snapshot()
    if st is None:
        return 'no /mobile/state — is mobile_node running?'
    if st.get('estop') or (bridge.cached_states() or {}).get('estop_state'):
        return 'the e-stop is active'
    if not st.get('front_cam_ok', True):
        return f"front_cam is not working: {st.get('front_cam_reason')}"
    ts = _task_state(bridge)
    if ts is None:
        return 'no /task_state — is task_executor running?'
    if ts.get('state') != 'IDLE' or ts.get('task'):
        return f"task_executor is busy ({ts.get('state')} {ts.get('task')})"
    if ts.get('charging') or ts.get('charge_phase') == 'charging':
        if not undock_if_charging:
            return 'the robot is charging — send UNDOCK first (or set UNDOCK_IF_CHARGING)'
        ctx.log('robot is charging: sending UNDOCK first')
        bridge.send_task_command('UNDOCK')
        ok, msg = _wait_task(ctx, 'battery_undock', 120.0)
        if not ok:
            return f'UNDOCK failed: {msg}'
    return None


# ================================================================ item 1
REPEAT_COLS = ['run', 'time', 'from_tag', 'commanded_tag', 'recognised_tag', 'x_mm', 'y_mm',
               'd_mm', 'frames', 'sd_x_mm', 'sd_y_mm', 'valid', 'used', 'note', 'battery_pct']
REPEAT_SUMMARY_COLS = ['tag', 'n', 'mean_x_mm', 'mean_y_mm', 'l_bar_mm', 'l_max_mm',
                       'd_bar_mm', 'd_max_mm', 'd_dev_bar_mm', 'limit_mm', 'pass']


class RepeatSettings:
    def __init__(self, tag_a=105, tag_b=106, count=10, frames=15, settle_s=1.0,
                 max_retries=2, limit_mm=LIMIT_MM, undock_if_charging=True,
                 dry_run=False, root=None):
        self.tag_a, self.tag_b, self.count = int(tag_a), int(tag_b), int(count)
        self.frames, self.settle_s = int(frames), float(settle_s)
        self.max_retries, self.limit_mm = int(max_retries), float(limit_mm)
        self.undock_if_charging, self.dry_run, self.root = undock_if_charging, dry_run, root

    def as_dict(self):
        return {k: v for k, v in self.__dict__.items() if k != 'root'}


def _arrive(ctx, tag, s):
    """GOTO `tag`, then the at-rest measurement. (result | None, note)."""
    ok, msg, _t = _goto(ctx, tag)
    if not ok:
        return None, f'GOTO {tag} failed: {msg}'
    m, why = measure_at_rest(ctx, s.frames, s.settle_s)
    if m is None:
        return None, why
    return m, 'ok'


def run_repeatability(ctx, s):
    """Item 1. Returns the summary dict (None when refused / dry run)."""
    ctx.log(f'KTL item 1 — repeatability: tags {s.tag_a} <-> {s.tag_b}, {s.count} arrivals '
            f'per tag, median of {s.frames} frames at rest; pass = mean deviation per tag '
            f'<= {s.limit_mm:g} mm')
    if s.tag_a == s.tag_b or s.count < 2:
        ctx.log('REFUSED: two different tags and at least 2 arrivals per tag are needed')
        return None
    if s.dry_run:
        m, why = measure_at_rest(ctx, s.frames, 0.2)
        ctx.log('DRY RUN — nothing moves. ' + (
            f"front_cam now: tag {m['tag']}, offset ({m['x_mm']:+.1f}, {m['y_mm']:+.1f}) mm, "
            f"d {m['d_mm']:.1f} mm over {m['n']} frames (sd {m['sd_x_mm']:.2f} / "
            f"{m['sd_y_mm']:.2f} mm)" if m else f'no measurement: {why}'))
        return None
    why = _preflight_drive(ctx, [s.tag_a, s.tag_b], s.undock_if_charging)
    if why:
        ctx.log(f'REFUSED: {why}')
        return None

    rec = Record('repeatability', REPEAT_COLS, s.as_dict(), s.root)
    ctx.log(f'record: {rec.dir}')
    pts = {s.tag_a: [], s.tag_b: []}
    run_no = 0
    stopped = None
    try:
        ctx.log(f'positioning: GOTO {s.tag_a} (not counted)')
        ok, msg, _t = _goto(ctx, s.tag_a)
        if not ok:
            stopped = f'positioning GOTO {s.tag_a} failed: {msg}'
        origin, target = s.tag_a, s.tag_b
        retries = 0
        while stopped is None and min(len(pts[s.tag_a]), len(pts[s.tag_b])) < s.count:
            if ctx.cancelled():
                stopped = 'cancelled'
                break
            run_no += 1
            m, note = _arrive(ctx, target, s)
            valid = m is not None and m['tag'] == target
            if m is not None and not valid:
                note = f"recognised tag {m['tag']} is not the commanded {target}"
            used = bool(valid and len(pts[target]) < s.count)
            rec.row(run=run_no, time=time.strftime('%H:%M:%S'), from_tag=origin,
                    commanded_tag=target, recognised_tag=m['tag'] if m else None,
                    x_mm=_r(m['x_mm']) if m else None, y_mm=_r(m['y_mm']) if m else None,
                    d_mm=_r(m['d_mm']) if m else None, frames=m['n'] if m else None,
                    sd_x_mm=_r(m['sd_x_mm']) if m else None,
                    sd_y_mm=_r(m['sd_y_mm']) if m else None,
                    valid=int(valid), used=int(used), note='' if valid else note,
                    battery_pct=_battery_pct(ctx.bridge))
            if valid:
                retries = 0
                if used:
                    pts[target].append((m['x_mm'], m['y_mm']))
                ctx.log(f"  #{run_no} {origin} -> {target}: offset ({m['x_mm']:+.1f}, "
                        f"{m['y_mm']:+.1f}) mm, d {m['d_mm']:.1f} mm  "
                        f"[{len(pts[target])}/{s.count}]{'' if used else ' (extra, not used)'}")
                origin, target = target, origin
                continue
            if note == 'cancelled' or ctx.cancelled():
                stopped = 'cancelled'
                break
            retries += 1
            ctx.log(f'  #{run_no} {origin} -> {target}: INVALID — {note}')
            if retries > s.max_retries:
                stopped = f'{retries} invalid arrivals in a row at tag {target}: {note}'
                break
            # Back to where this leg starts, so the repeat is the same move.
            ctx.log(f'  back to {origin} (not counted), then the same leg again')
            ok, msg, _t = _goto(ctx, origin)
            if not ok:
                stopped = f'GOTO {origin} failed: {msg}'
    finally:
        rows = []
        for tag in (s.tag_a, s.tag_b):
            st = repeat_stats(pts[tag])
            if st:
                st = {k: (_r(v, 3) if isinstance(v, float) else v) for k, v in st.items()}
                st.update({'tag': tag, 'limit_mm': s.limit_mm,
                           'pass': int(st['n'] >= s.count and st['l_bar_mm'] <= s.limit_mm)})
                rows.append(st)
        complete = len(rows) == 2 and all(r['n'] >= s.count for r in rows)
        passed = complete and all(r['pass'] for r in rows)
        summary = {'complete': complete, 'pass': bool(passed), 'stopped': stopped,
                   'arrivals': run_no, 'tags': rows}
        rec.summary(rows, REPEAT_SUMMARY_COLS, {'result': summary})
        rec.close()
    for r in rows:
        ctx.log(f"tag {r['tag']}: n {r['n']}, mean deviation {r['l_bar_mm']:.2f} mm "
                f"(max {r['l_max_mm']:.2f}), |d - mean d| {r['d_dev_bar_mm']:.2f} mm, mean "
                f"position ({r['mean_x_mm']:+.2f}, {r['mean_y_mm']:+.2f}) mm -> "
                f"{'PASS' if r['pass'] else 'not passed'}")
    if stopped:
        ctx.log(f'STOPPED: {stopped} — the result is incomplete')
    else:
        ctx.log(f"item 1: {'PASS' if passed else 'FAIL'} (limit {s.limit_mm:g} mm) — {rec.dir}")
    summary['dir'] = rec.dir
    return summary


# ================================================================ item 2
LOCAL_COLS = ['order', 'time', 'commanded_tag', 'recognised_tag', 'match', 'x_mm', 'y_mm',
              'd_mm', 'frames', 'sd_x_mm', 'sd_y_mm', 'valid', 'note', 'battery_pct']


class LocalizeSettings:
    def __init__(self, tags, frames=15, settle_s=1.0, max_retries=1, limit_mm=LIMIT_MM,
                 undock_if_charging=True, dry_run=False, root=None):
        self.tags = [int(t) for t in tags]
        self.frames, self.settle_s = int(frames), float(settle_s)
        self.max_retries, self.limit_mm = int(max_retries), float(limit_mm)
        self.undock_if_charging, self.dry_run, self.root = undock_if_charging, dry_run, root

    def as_dict(self):
        return {k: v for k, v in self.__dict__.items() if k != 'root'}


def run_localization(ctx, s):
    """Item 2. Returns the summary dict (None when refused / dry run)."""
    ctx.log(f'KTL item 2 — localization: tags {s.tags}, one arrival each, median of '
            f'{s.frames} frames at rest; pass = mean distance <= {s.limit_mm:g} mm and '
            'every recognised tag = the commanded one')
    if len(set(s.tags)) != len(s.tags) or not s.tags:
        ctx.log('REFUSED: the tag list is empty or names a tag twice')
        return None
    if len(s.tags) != 10:
        ctx.log(f'note: the method names 10 tags, this list has {len(s.tags)}')
    if s.dry_run:
        m, why = measure_at_rest(ctx, s.frames, 0.2)
        ctx.log('DRY RUN — nothing moves. ' + (
            f"front_cam now: tag {m['tag']}, offset ({m['x_mm']:+.1f}, {m['y_mm']:+.1f}) mm, "
            f"d {m['d_mm']:.1f} mm over {m['n']} frames" if m else f'no measurement: {why}'))
        return None
    why = _preflight_drive(ctx, s.tags, s.undock_if_charging)
    if why:
        ctx.log(f'REFUSED: {why}')
        return None

    rec = Record('localization', LOCAL_COLS, s.as_dict(), s.root)
    ctx.log(f'record: {rec.dir}')
    good = []
    stopped = None
    try:
        for i, tag in enumerate(s.tags, 1):
            tries = 0
            while True:
                if ctx.cancelled():
                    stopped = 'cancelled'
                    break
                m, note = _arrive(ctx, tag, s)
                valid = m is not None
                match = bool(valid and m['tag'] == tag)
                rec.row(order=i, time=time.strftime('%H:%M:%S'), commanded_tag=tag,
                        recognised_tag=m['tag'] if m else None,
                        match=int(match) if valid else None,
                        x_mm=_r(m['x_mm']) if m else None, y_mm=_r(m['y_mm']) if m else None,
                        d_mm=_r(m['d_mm']) if m else None, frames=m['n'] if m else None,
                        sd_x_mm=_r(m['sd_x_mm']) if m else None,
                        sd_y_mm=_r(m['sd_y_mm']) if m else None,
                        valid=int(valid), note='' if valid else note,
                        battery_pct=_battery_pct(ctx.bridge))
                if valid:
                    good.append({'tag': tag, 'recognised': m['tag'], 'match': match,
                                 'x_mm': m['x_mm'], 'y_mm': m['y_mm'], 'd_mm': m['d_mm']})
                    ctx.log(f"  {i}/{len(s.tags)} tag {tag}: recognised {m['tag']}"
                            f"{'' if match else ' (MISMATCH)'}, offset ({m['x_mm']:+.1f}, "
                            f"{m['y_mm']:+.1f}) mm, d {m['d_mm']:.1f} mm")
                    break
                if note == 'cancelled' or ctx.cancelled():
                    stopped = 'cancelled'
                    break
                tries += 1
                ctx.log(f'  {i}/{len(s.tags)} tag {tag}: INVALID — {note}')
                if tries > s.max_retries:
                    stopped = f'tag {tag}: {note}'
                    break
            if stopped:
                break
    finally:
        st = localization_stats(good) or {'n': 0, 'd_bar_mm': None, 'd_max_mm': None,
                                         'matches': 0}
        complete = st['n'] == len(s.tags)
        passed = bool(complete and st['d_bar_mm'] <= s.limit_mm and st['matches'] == st['n'])
        summary = {'complete': complete, 'pass': passed, 'stopped': stopped,
                   'n': st['n'], 'd_bar_mm': _r(st['d_bar_mm'], 3),
                   'd_max_mm': _r(st['d_max_mm'], 3), 'matches': st['matches'],
                   'limit_mm': s.limit_mm}
        rec.summary([{k: (_r(v, 3) if isinstance(v, float) else v) for k, v in g.items()}
                     for g in good],
                    ['tag', 'recognised', 'match', 'x_mm', 'y_mm', 'd_mm'],
                    {'result': summary})
        rec.close()
    if st['n']:
        ctx.log(f"{st['n']} tag(s): mean distance {st['d_bar_mm']:.2f} mm, max "
                f"{st['d_max_mm']:.2f} mm, recognised = commanded on {st['matches']}/{st['n']}")
    if stopped:
        ctx.log(f'STOPPED: {stopped} — the result is incomplete')
    else:
        ctx.log(f"item 2: {'PASS' if passed else 'FAIL'} (limit {s.limit_mm:g} mm) — {rec.dir}")
    summary['dir'] = rec.dir
    return summary


# ================================================================ item 3
# hold_s (requested time at speed) and t_at_target_s (longest continuous time
# the MEASURED speed was at or above the target, from the run's time series)
# were added 2026-12-10 after the first runs; an older file is migrated the
# next time a run is recorded (_upgrade_speed_runs).
SPEED_COLS = ['run_id', 'time', 'target_mps', 'accel_mps2', 'decel_mps2', 'hold_s', 'budget_m',
              'ok', 'reached', 'end_reason', 'v_peak_mps', 'v_peak_twist_mps',
              'v_cmd_peak_mps', 't_at_target_s', 'distance_m', 'tape_distance_m', 'lateral_max_m', 'lateral_end_m',
              'yaw_max_deg', 'stop_distance_m', 'stop_distance_predicted_m', 'duration_s',
              'battery_pct', 'clean', 'clean_note', 'software_commit', 'log']


class SpeedSettings:
    def __init__(self, target_mps, free_straight_m, accel_mps2=0.3, decel_mps2=None,
                 margin_m=2.0, hold_s=0.0, armed=False, countdown_s=5, ladder=None,
                 reject_runs=(), runs_csv=None):
        self.target_mps = float(target_mps)
        self.free_straight_m = float(free_straight_m)
        self.accel_mps2 = float(accel_mps2)
        self.decel_mps2 = float(decel_mps2 if decel_mps2 else accel_mps2)
        self.margin_m, self.hold_s = float(margin_m), float(hold_s)
        self.armed, self.countdown_s = bool(armed), int(countdown_s)
        self.ladder = list(LADDER if ladder is None else ladder)
        self.reject_runs = [str(r) for r in reject_runs]
        self.runs_csv = runs_csv or SPEED_RUNS_CSV


def read_speed_runs(path):
    if not os.path.isfile(path):
        return []
    with open(path, newline='') as f:
        return list(csv.DictReader(f))


def time_at_target(log_csv, target):
    """Longest continuous time [s] the measured speed (`v_meas`, odometry
    distance / time) was at or above `target` in a run's time series; None
    when the file cannot be read."""
    try:
        with open(log_csv, newline='') as f:
            rows = [(float(r['t_s']), float(r['v_meas'])) for r in csv.DictReader(f)]
    except Exception:
        return None
    best, start, last = 0.0, None, None
    for t, v in rows:
        if v >= target - 1e-9:
            if start is None:
                start = t
            last = t
            best = max(best, last - start)
        else:
            start = None
    return round(best, 2)


def _upgrade_speed_runs(path):
    """Bring an existing speed_runs.csv to SPEED_COLS (columns added later
    are filled: hold_s 0 for runs made before the option existed,
    t_at_target_s from the run's own time series). Tape distances and every
    other cell are kept. No-op when the header already matches."""
    if not os.path.isfile(path):
        return False
    with open(path, newline='') as f:
        rd = csv.DictReader(f)
        header, rows = list(rd.fieldnames or []), list(rd)
    if header == SPEED_COLS:
        return False
    for r in rows:
        if 'hold_s' not in header:
            r['hold_s'] = 0.0
        if not r.get('t_at_target_s') and r.get('log'):
            try:
                t = time_at_target(r['log'], float(r['target_mps']))
            except Exception:
                t = None
            r['t_at_target_s'] = '' if t is None else t
    tmp = path + '.tmp'
    with open(tmp, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=SPEED_COLS, extrasaction='ignore', restval='')
        w.writeheader()
        w.writerows(rows)
    os.replace(tmp, path)
    return True


def clean_verdict(ok, detail):
    """Is this run clean enough to count toward the next speed step?
    (clean, note). The operator's own eyes are the other half — a run that
    looked wrong goes into REJECT_RUNS."""
    if not ok or not detail.get('reached'):
        return False, f"not reached ({detail.get('end_reason')})"
    notes = []
    lat = detail.get('lateral_max_m')
    if lat is not None and lat > CLEAN_LATERAL_M:
        notes.append(f'left the line by {lat * 1000:.0f} mm')
    sd, sp = detail.get('stop_distance_m'), detail.get('stop_distance_predicted_m')
    if sd is not None and sp is not None and sd - sp > CLEAN_STOP_DIFF_M:
        notes.append(f'stop distance {sd:.2f} m, {sd - sp:.2f} m beyond the predicted {sp:.2f} m')
    return (not notes), '; '.join(notes)


def ladder_check(target, runs, ladder=None, reject=()):
    """May a run at `target` be started? (allowed, reason, counts) — every
    ladder stage BELOW the target needs its number of clean runs at or
    above that stage's speed. counts: {stage: clean runs}."""
    ladder = LADDER if ladder is None else ladder
    reject = set(str(r) for r in reject)
    clean = []
    for r in runs:
        if str(r.get('run_id')) in reject or str(r.get('clean')) not in ('1', 'True', 'true'):
            continue
        try:
            clean.append(float(r['target_mps']))
        except Exception:
            pass
    counts = {st: sum(1 for t in clean if t >= st - 1e-9) for st, _n in ladder}
    for st, need in ladder:
        if st < target - 1e-9 and counts[st] < need:
            return False, (f'{target:.2f} m/s is above the {st:.2f} m/s step, which has '
                           f'{counts[st]} clean run(s) of the {need} needed'), counts
    return True, 'ok', counts


def _speed_preflight(ctx, s):
    bridge = ctx.bridge
    if not hasattr(bridge, 'mobile_speed_test'):
        return ('this UI node predates the speed test — restart the stack '
                '(sudo systemctl restart mobile-manipulator)')
    st = bridge.mobile_snapshot()
    if st is None:
        return 'no /mobile/state — is mobile_node running?'
    if st.get('busy'):
        return f"the base is busy ({st.get('busy')})"
    if st.get('estop') or (bridge.cached_states() or {}).get('estop_state'):
        return 'the e-stop is active'
    if st.get('emergency_stop'):
        return 'the base has an emergency stop latched — clear it first (Mobile tab)'
    ts = _task_state(bridge)
    if ts is None:
        return 'no /task_state — is task_executor running?'
    if ts.get('state') != 'IDLE' or ts.get('task'):
        return f"task_executor is busy ({ts.get('state')} {ts.get('task')})"
    if ts.get('charging') or ts.get('charge_phase') == 'charging':
        return 'the robot is charging on the dock — this run starts from a point you put it at'
    lift_m, msg = _lift_m(bridge)
    if lift_m is None:
        return msg
    if abs(lift_m) > 0.002:
        return f'the lift is at {lift_m * 1000:.0f} mm — it must be at its origin for this run'
    _pose, joints = _arm_pose(bridge)
    if joints is None:
        return '/arm/state has no valid pose — cannot confirm the arm is at home'
    off = max(abs(float(a) - float(b)) for a, b in zip(joints, home_joints_deg()))
    if off > HOME_JOINT_TOL_DEG:
        return f'the arm is not at its home pose (max {off:.1f} deg off) — send Arm home first'
    return None


def run_speed(ctx, s):
    """Item 3: one run. Returns (ok, detail) or None when refused / not armed."""
    from apriltag_nav.speed_test import required_distance
    need = required_distance(s.target_mps, s.accel_mps2, s.decel_mps2, hold_s=s.hold_s)
    budget = s.free_straight_m - s.margin_m
    hold = (f', then {s.hold_s:.1f} s held at that speed' if s.hold_s > 0 else '')
    ctx.log(f'KTL item 3 — top speed: target {s.target_mps:.2f} m/s{hold}, accel {s.accel_mps2:.2f} / '
            f'decel {s.decel_mps2:.2f} m/s^2; expected travel about {need:.1f} m; free straight '
            f'stated {s.free_straight_m:.1f} m -> budget {budget:.1f} m (keeps {s.margin_m:.1f} m '
            'clear beyond)')
    if s.free_straight_m <= 0:
        ctx.log('REFUSED: FREE_STRAIGHT_M is not set — measure the free straight floor ahead '
                'of the robot and enter it')
        return None
    if need > budget:
        ctx.log(f'REFUSED: this run needs about {need:.1f} m and the budget is {budget:.1f} m '
                f'— {need + s.margin_m:.1f} m of free straight floor is needed (or a higher '
                'acceleration)')
        return None
    runs = read_speed_runs(s.runs_csv)
    allowed, why, counts = ladder_check(s.target_mps, runs, s.ladder, s.reject_runs)
    ctx.log('speed steps so far: ' + ', '.join(
        f'{st:.2f} m/s: {counts[st]}/{n} clean' for st, n in s.ladder))
    if not allowed:
        ctx.log(f'REFUSED: {why}. Raise the speed one step at a time.')
        return None
    why = _speed_preflight(ctx, s)
    if why:
        ctx.log(f'REFUSED: {why}')
        return None
    if not s.armed:
        ctx.log('NOT ARMED — nothing moves. Check: the robot points along the free straight, '
                'nobody and nothing within 1 m of the path or beyond its end, one person at '
                'the e-stop. Then set ARMED = True and press RUN again.')
        return None

    for k in range(s.countdown_s, 0, -1):
        ctx.log(f'starting in {k} s — Stop cancels')
        if not ctx.sleep(1.0):
            ctx.log('cancelled before the start — nothing moved')
            return None

    bridge = ctx.bridge
    out = {}

    def call():
        try:
            out['r'] = bridge.mobile_speed_test(
                s.target_mps, budget, accel=s.accel_mps2, decel=s.decel_mps2, hold_s=s.hold_s)
        except Exception as ex:                 # never leave the waiter hanging
            out['r'] = (False, f'exception: {ex}', {})

    th = threading.Thread(target=call, daemon=True)
    th.start()
    cancelled = False
    while th.is_alive():
        if ctx.cancelled() and not cancelled:
            cancelled = True
            ctx.log('Stop pressed — cancelling the run (zero command)')
            try:
                bridge.mobile_cancel()
            except Exception as ex:
                ctx.log(f'mobile_cancel failed: {ex} — use STOP ALL / the e-stop')
        th.join(0.05)
    ok, msg, detail = out.get('r', (False, 'no result', {}))
    ctx.log(msg)

    clean, note = clean_verdict(ok, detail)
    run_id = time.strftime('%Y%m%d_%H%M%S')
    os.makedirs(os.path.dirname(s.runs_csv), exist_ok=True)
    _upgrade_speed_runs(s.runs_csv)
    t_at = time_at_target(detail.get('log'), s.target_mps) if detail.get('log') else None
    new = not os.path.isfile(s.runs_csv)
    with open(s.runs_csv, 'a', newline='') as f:
        w = csv.DictWriter(f, fieldnames=SPEED_COLS, extrasaction='ignore')
        if new:
            w.writeheader()
        row = {'run_id': run_id, 'time': time.strftime('%Y-%m-%d %H:%M:%S'),
               'target_mps': s.target_mps, 'accel_mps2': s.accel_mps2,
               'decel_mps2': s.decel_mps2, 'hold_s': s.hold_s,
               't_at_target_s': '' if t_at is None else t_at,
               'budget_m': round(budget, 2), 'ok': int(bool(ok)),
               'tape_distance_m': '', 'battery_pct': _battery_pct(bridge),
               'clean': int(clean), 'clean_note': note, 'software_commit': _git_commit()}
        for k in ('reached', 'end_reason', 'v_peak_mps', 'v_peak_twist_mps', 'v_cmd_peak_mps',
                  'distance_m', 'lateral_max_m', 'lateral_end_m', 'yaw_max_deg',
                  'stop_distance_m', 'stop_distance_predicted_m', 'duration_s', 'log'):
            v = detail.get(k)
            row[k] = '' if v is None else (int(v) if isinstance(v, bool) else v)
        w.writerow(row)
    if detail.get('v_peak_mps') is not None:
        ctx.log(f"run {run_id}: measured peak {detail['v_peak_mps']:.3f} m/s (odom twist "
                f"{detail.get('v_peak_twist_mps')}), travelled {detail.get('distance_m')} m, "
                f"lateral max {1000 * (detail.get('lateral_max_m') or 0):.0f} mm, stop distance "
                f"{detail.get('stop_distance_m')} m (predicted "
                f"{detail.get('stop_distance_predicted_m')})")
    if t_at is not None:
        ctx.log(f'run {run_id}: measured speed at or above {s.target_mps:.2f} m/s for '
                f'{t_at:.2f} s without a break (hold requested {s.hold_s:.1f} s)')
    ctx.log(f"run {run_id}: {'CLEAN — counts toward the next step' if clean else 'NOT clean: ' + note}"
            f" — record {s.runs_csv}")
    ctx.log('Measure the travelled distance with a tape and write it into tape_distance_m of '
            'that row. If anything looked wrong (shaking, a sound, the arm swinging), add '
            f"'{run_id}' to REJECT_RUNS and do not raise the speed.")
    _a, _w, counts = ladder_check(9.9, read_speed_runs(s.runs_csv), s.ladder, s.reject_runs)
    nxt = next((st for st, n in s.ladder if counts[st] < n), None)
    if nxt is None:
        ctx.log(f'every step is complete — {paths_max_speed():.2f} m/s runs are allowed')
    else:
        need_n = dict(s.ladder)[nxt]
        ctx.log(f'next: {nxt:.2f} m/s needs {need_n - counts[nxt]} more clean run(s) before '
                'a higher speed is allowed')
    return ok, detail


def paths_max_speed():
    """The ceiling robot.yaml gives a speed request (for the log line)."""
    try:
        with open(paths.CONFIG_PATH) as f:
            cfg = yaml.safe_load(f)
        return float(cfg['robot']['speed_test']['max_speed_mps'])
    except Exception:
        return 1.0

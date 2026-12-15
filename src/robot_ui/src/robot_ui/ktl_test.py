#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
KTL mobile-platform tests (docs/ktl_mobilerobot_test, 2026-12-10) — the
sequences behind the three Scripts-tab plugins:

    ktl_repeatability   item 1 (method of 2026-12-14, run_tcp_repeatability
                        at the end of this file): stops 106 <-> 105; at
                        each stop the arm goes to two taught poses P1, P2
                        over the plate and hand_cam reads a fixed tag
                        under each; mean of the two points' deviations
                        <= 10 mm. (The 2026-12-10 method — front_cam, base
                        only — is run_repeatability, kept as a reference.)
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
# photos of items 1 and 2, one folder per run (named like the run's record)
IMAGE_ROOT = os.path.join(paths.RESULTS_DIR, 'ktl_test')
SPEED_RUNS_CSV = os.path.join(SPEED_DIR, 'speed_runs.csv')

LIMIT_MM = 10.0                      # the target of items 1 and 2
SPEED_GOAL_MPS = 1.0                 # the target of item 3 (the report's goal line)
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
              'd_mm', 'frames', 'sd_x_mm', 'sd_y_mm', 'valid', 'note', 'image', 'battery_pct']


class LocalizeSettings:
    def __init__(self, tags, frames=15, settle_s=1.0, max_retries=1, limit_mm=LIMIT_MM,
                 undock_if_charging=True, dry_run=False, root=None, save_images=True,
                 image_root=None, report=True):
        self.tags = [int(t) for t in tags]
        self.frames, self.settle_s = int(frames), float(settle_s)
        self.max_retries, self.limit_mm = int(max_retries), float(limit_mm)
        self.undock_if_charging, self.dry_run, self.root = undock_if_charging, dry_run, root
        # one raw front_cam frame per stop + the camera model beside them
        # (results/ktl_test/<session>/), and the report page made from them
        self.save_images, self.image_root, self.report = bool(save_images), image_root, bool(report)

    def as_dict(self):
        return {k: v for k, v in self.__dict__.items() if k not in ('root', 'image_root')}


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
    img_dir = os.path.join(s.image_root or IMAGE_ROOT, os.path.basename(rec.dir))
    ctx.log(f'record: {rec.dir}' + (f'  images: {img_dir}' if s.save_images else ''))
    if s.save_images:
        why = _save_front_cam_model(ctx.bridge, img_dir)
        if why:
            ctx.log(f'note: camera.yaml not written ({why}) — the photos are saved, but a '
                    'report cannot be made from them')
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
                image = None
                if valid and s.save_images:
                    image = _save_frame(ctx.bridge, 'front_cam',
                                        os.path.join(img_dir, f't{i:02d}_tag{tag}.png'))
                rec.row(order=i, time=time.strftime('%H:%M:%S'), commanded_tag=tag,
                        image=os.path.basename(image) if image else None,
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
    if s.save_images and s.report and st['n']:
        summary['report'] = _auto_report(ctx, 'loc', img_dir, s.limit_mm)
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
    if getattr(s, 'report', True) and detail.get('log') and os.path.isfile(str(detail['log'])):
        ctx.log(f"drive log of run {run_id} (every 0.5 s; * = measured speed at or above "
                f"{SPEED_GOAL_MPS:g} m/s):")
        _auto_report(ctx, 'speed', detail['log'], SPEED_GOAL_MPS, runs_csv=s.runs_csv)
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


# ================================================================ item 1, TCP (2026-12-14)
# The item-1 method since 2026-12-14 (05_decisions_kr.md D-11, D-12): the
# repeatability of the ARM's tool after a transfer, not of the base alone.
# The base alternates between two stops (106, 105). At each stop the arm is
# sent to the same two taught poses P1, P2 over the plate — world poses,
# converted through that arrival's /robot_pose exactly like a pose-mode scan
# — and hand_cam reads where a tag FIXED on the plate under each pose sits
# in its frame. The scatter of that position over all visits (both stops
# pooled, `count` per stop) is the point's deviation; the mean of the two
# points' deviations is the value, <= 10 mm to pass.
#
# `run_repeatability` above (front_cam, base only — the 2026-12-10 method,
# D-03, withdrawn) is kept as a base-only reference measurement; no plugin
# runs it.
#
# P1 / P2 are TAUGHT: the operator jogs the arm to the pose at one of the
# stops and `teach_point` (tools/ktl_teach_point.py) stores it as a world
# pose of the flange. Two forms are stored, and the run uses the one that
# matches how arm_node is commanding:
#   world_T_physical  the flange where it PHYSICALLY is under the joint zero
#                     offsets (FK(q + dq) in xy and rotation, the reading's
#                     z) — replayed with move_cart(physical=True), the path
#                     a pose-mode scan takes. Replaying it at the taught
#                     stop reproduces the taught joints.
#   world_T_reading   the controller's own reading — replayed with
#                     physical=False when the command-side offsets are off.
TCP_POINTS_PATH = os.path.join(paths.CONFIG_DIR, 'ktl_tcp_points.yaml')
TCP_IMAGE_ROOT = IMAGE_ROOT
TCP_LIFT_TOL_MM = 2.0

TCP_COLS = ['visit', 'time', 'from_tag', 'stop_tag', 'point', 'marker_id', 'x_mm', 'y_mm',
            'range_mm', 'yaw_deg', 'frames', 'sd_x_mm', 'sd_y_mm', 'valid', 'used', 'note',
            'robot_x', 'robot_y', 'theta_deg', 'lift_mm', 'target_x', 'target_y', 'target_z',
            'target_rx', 'target_ry', 'target_rz', 'tcp_x', 'tcp_y', 'tcp_z', 'tcp_rx',
            'tcp_ry', 'tcp_rz', 'j1', 'j2', 'j3', 'j4', 'j5', 'j6', 'image', 'battery_pct']
TCP_SUMMARY_COLS = ['point', 'marker_id', 'n', 'mean_x_mm', 'mean_y_mm', 'l_bar_mm', 'l_max_mm',
                    'stop_a', 'n_a', 'l_bar_a_mm', 'stop_b', 'n_b', 'l_bar_b_mm',
                    'between_stops_mm']


def _np():
    import numpy as np
    return np


def arm_T_world(pose, lift_m):
    """4x4 (m): p_arm = T . p_world, from the transform a pose-mode scan
    uses (`transform_world_to_arm` with the arrival /robot_pose and the
    lift). World z is that transform's datum; the same function converts
    both ways here, so the datum cancels."""
    np = _np()
    from apriltag_nav.arm_transform import transform_world_to_arm
    from robot_ui.tip_check import world_to_arm_R
    p0, _ = transform_world_to_arm(dict(x=0.0, y=0.0, z=0.0, rx=0, ry=0, rz=0), pose, lift_m)
    Rm = world_to_arm_R(pose, lift_m)
    if (np.max(np.abs(Rm.T @ Rm - np.eye(3))) > 1e-6) or abs(np.linalg.det(Rm) - 1.0) > 1e-6:
        raise ValueError('world -> arm is not a rigid rotation (tilted mount?) — the taught '
                         'pose cannot be carried between stops this way')
    T = np.eye(4)
    T[:3, :3] = Rm
    T[:3, 3] = np.asarray(p0, dtype=float) / 1000.0
    return T


def _inv4(T):
    np = _np()
    Ti = np.eye(4)
    Ti[:3, :3] = T[:3, :3].T
    Ti[:3, 3] = -T[:3, :3].T @ T[:3, 3]
    return Ti


def physical_flange_T(tcp_pose, joints_deg, corrector=None):
    """(T 4x4 m in the arm frame, applied) — the pose to ask for with
    move_cart(physical=True) so that the controller ends at `tcp_pose`
    with `joints_deg`: the reading times the offsets' effect D(q), with the
    reading's z kept (the xy-only mode arm_node runs). applied False = no
    joint offsets loaded, T is the reading."""
    from apriltag_nav import joint_offset_cmd as JC
    C = JC.pose_to_T(tcp_pose)
    corr = corrector if corrector is not None else JC.load_default(skip_z=True)
    if not corr.enabled:
        return C, False
    P = C @ corr.offset_effect(joints_deg)
    P[2, 3] = C[2, 3]
    return P, True


def load_tcp_points(path=None):
    path = path or TCP_POINTS_PATH
    if not os.path.exists(path):
        return {}
    with open(path) as f:
        return (yaml.safe_load(f) or {}).get('points') or {}


def teach_point(name, tcp_pose, joints_deg, robot_pose, lift_m, marker=None, path=None,
                corrector=None, pose_source='arrival'):
    """Store the arm's CURRENT pose as taught point `name` (P1 / P2).

    tcp_pose [x y z mm, rx ry rz deg] and joints_deg from ONE /arm/state;
    robot_pose = dict(x, y, theta, id) of the stop the base is standing on;
    marker = dict(id, x_mm, y_mm, range_mm) of the tag hand_cam sees now
    (optional — recorded so the run can say how far the view moved).
    Returns the stored entry."""
    from apriltag_nav import joint_offset_cmd as JC
    from robot_ui.tip_check import _Pose
    name = str(name).upper()
    pose = _Pose(robot_pose['x'], robot_pose['y'], robot_pose['theta'])
    T_AW = arm_T_world(pose, lift_m)
    C = JC.pose_to_T(tcp_pose)
    P, applied = physical_flange_T(tcp_pose, joints_deg, corrector)
    W = _inv4(T_AW)
    entry = {
        'taught': time.strftime('%Y-%m-%d %H:%M:%S'),
        'stop_tag': int(robot_pose['id']),
        'robot_pose': {'x': float(robot_pose['x']), 'y': float(robot_pose['y']),
                       'theta_deg': float(robot_pose['theta']), 'source': pose_source},
        'lift_mm': round(float(lift_m) * 1000.0, 2),
        'tcp_reading_arm': [round(float(v), 4) for v in tcp_pose[:6]],
        'joints_deg': [round(float(v), 4) for v in joints_deg[:6]],
        'joint_offsets_applied': bool(applied),
        'world_T_physical': [[float(v) for v in row] for row in (W @ P)],
        'world_T_reading': [[float(v) for v in row] for row in (W @ C)],
        'marker': marker,
    }
    path = path or TCP_POINTS_PATH
    data = {}
    if os.path.exists(path):
        with open(path) as f:
            data = yaml.safe_load(f) or {}
    data.setdefault('points', {})[name] = entry
    data['note'] = ('KTL item 1 taught poses (robot_ui.ktl_test.teach_point). World poses of '
                    'the arm flange; regenerate by teaching again, do not edit by hand.')
    tmp = path + '.tmp'
    with open(tmp, 'w') as f:
        yaml.safe_dump(data, f, sort_keys=False, allow_unicode=True)
    os.replace(tmp, path)
    return entry


def tcp_target(entry, pose, lift_m, physical=True, T_AW=None):
    """Arm-frame pose [x y z mm, rx ry rz deg] of a taught point at the
    stop described by `pose` / `lift_m` (or by a ready `T_AW` =
    arm_T_world(pose, lift_m): it costs several config reads, so a caller
    with more than one point computes it once)."""
    np = _np()
    from apriltag_nav import joint_offset_cmd as JC
    W = np.asarray(entry['world_T_physical' if physical else 'world_T_reading'], dtype=float)
    return JC.T_to_pose((arm_T_world(pose, lift_m) if T_AW is None else T_AW) @ W)


def hand_cam_scale(tag_size_m):
    """Factor that turns hand_cam's pose_x/y/z into true metres for a tag of
    `tag_size_m`: the detector solves the pose for ITS configured size
    (robot.yaml robot_camera.tag_size.hand_cam) and a tag pose scales
    linearly with the tag's size."""
    cam = paths.load_yaml_block('robot_camera') or {}
    cfg = (cam.get('tag_size') or {}).get('hand_cam')
    if cfg is None:
        cfg = (paths.load_yaml_block('robot') or {}).get('tag_size')
    if not cfg:
        return 1.0, None
    return float(tag_size_m) / float(cfg), float(cfg)


def measure_hand_tag(ctx, marker_id, frames=15, settle_s=1.0, scale=1.0, timeout_s=8.0,
                     min_frames=None):
    """Tag `marker_id` in hand_cam, at rest: median position over `frames`
    distinct detection frames, in the camera frame, mm (x right, y down in
    the image, range along the optical axis). (result | None, reason)."""
    bridge = ctx.bridge
    min_frames = max(3, frames // 2) if min_frames is None else min_frames
    if not ctx.sleep(settle_s):
        return None, 'cancelled'
    seen, last_sig, others = [], None, set()
    t0 = time.time()
    while len(seen) < frames and time.time() - t0 < timeout_s:
        dets = bridge.latest_detections('hand_cam', max_age_s=0.5)
        sig = tuple((d['id'], d['pose_x'], d['pose_y']) for d in dets)
        if dets and sig != last_sig:
            last_sig = sig
            hit = [d for d in dets if int(d['id']) == int(marker_id)]
            others.update(int(d['id']) for d in dets if int(d['id']) != int(marker_id))
            if hit:
                d = hit[0]
                seen.append((1000.0 * scale * d['pose_x'], 1000.0 * scale * d['pose_y'],
                             1000.0 * scale * d['pose_z'], float(d.get('yaw') or 0.0)))
        if not ctx.sleep(0.03):
            return None, 'cancelled'
    if len(seen) < min_frames:
        return None, (f'hand_cam showed tag {marker_id} in only {len(seen)} frame(s) in '
                      f'{timeout_s:.0f} s (need {min_frames})'
                      + (f'; other tags in view: {sorted(others)}' if others else ''))
    xs, ys = [s[0] for s in seen], [s[1] for s in seen]
    return {'x_mm': _median(xs), 'y_mm': _median(ys), 'range_mm': _median([s[2] for s in seen]),
            'yaw_deg': _median([s[3] for s in seen]), 'n': len(seen),
            'sd_x_mm': _sd(xs), 'sd_y_mm': _sd(ys)}, 'ok'


def _save_frame(bridge, cam, path):
    """One raw frame of `cam` (the driver's image) to `path` — evidence of
    the shot, and what the report measures again. Returns the path or None;
    never raises — the measurement does not depend on it."""
    try:
        grab = getattr(bridge, 'grab_image', None)
        if grab is not None:
            img = grab(cam, 2.0)
        else:
            import rospy
            from cv_bridge import CvBridge
            from sensor_msgs.msg import Image
            msg = rospy.wait_for_message(f'/{cam}/color/image_raw', Image, timeout=2.0)
            img = CvBridge().imgmsg_to_cv2(msg, desired_encoding='bgr8')
        if img is None:
            return None
        import cv2
        os.makedirs(os.path.dirname(path), exist_ok=True)
        return path if cv2.imwrite(path, img) else None
    except Exception:
        return None


def _save_hand_frame(bridge, path):
    return _save_frame(bridge, 'hand_cam', path)


def _save_front_cam_model(bridge, img_dir):
    """camera.yaml beside the item 2 photos: front_cam's CameraInfo and the
    ground-plane calibration in use, so the photos can be measured again
    with no stack running. None, or why it could not be written."""
    try:
        info = getattr(bridge, 'camera_info', None)
        if info is not None:
            K, D, size = info('front_cam', 3.0)
        else:
            import rospy
            from sensor_msgs.msg import CameraInfo
            msg = rospy.wait_for_message('/front_cam/color/camera_info', CameraInfo, timeout=3.0)
            K, D, size = list(msg.K), list(msg.D), (msg.width, msg.height)
        from robot_ui import ktl_report
        model = ktl_report.front_cam_model(K, D, size, '/front_cam/color/camera_info')
        os.makedirs(img_dir, exist_ok=True)
        with open(os.path.join(img_dir, ktl_report.CAMERA_FILE), 'w') as f:
            yaml.safe_dump(model, f, sort_keys=False)
        return None
    except Exception as e:                 # the test goes on without it
        return f'{type(e).__name__}: {e}'


def _auto_report(ctx, kind, img_dir, limit_mm, **kw):
    """Make the report page from the run's photos when the run ends
    (robot_ui.ktl_report; `kind` 'tcp' | 'loc' | 'speed' — for 'speed'
    `img_dir` is the run's time-series CSV, `limit_mm` the goal in m/s, and
    the drive log is printed into the script log). Returns the path or None;
    a failure is logged and never fails the test."""
    try:
        import importlib
        from robot_ui import ktl_report
        importlib.reload(ktl_report)        # plugins hot-reload this module too
        quiet = []
        if kind == 'speed':
            # img_dir = the run's time series; its drive log goes to the script log
            r = ktl_report.speed_report(img_dir, goal=limit_mm, log=ctx.log, **kw)
            ctx.log(f"browser: http://<robot>:8080/ktl/{r['session']}/report.html")
            return r['out']
        if kind == 'tcp':
            r = ktl_report.tcp_report([img_dir], limit_mm=limit_mm, log=quiet.append, **kw)
        else:
            r = ktl_report.loc_report([img_dir], limit_mm=limit_mm, log=quiet.append, **kw)
        ctx.log(f"report: {r['out']}  (browser: http://<robot>:8080/ktl/{r['session']}/report.html)")
        return r['out']
    except Exception as e:
        ctx.log(f'report not made: {type(e).__name__}: {e}')
        return None


def tcp_repeat_stats(samples, points, stops, count, limit_mm=LIMIT_MM):
    """Item 1 numbers. samples: [(point, stop_tag, x_mm, y_mm)] — the USED
    ones. Per point: the pooled deviation over both stops (the pass value's
    ingredient), each stop's own, and the distance between the two stops'
    mean positions. value = mean of the points' pooled deviations."""
    rows = []
    for pt in points:
        mine = [s for s in samples if s[0] == pt]
        st = repeat_stats([(s[2], s[3]) for s in mine])
        if not st:
            continue
        row = {'point': pt, 'n': st['n'], 'mean_x_mm': st['mean_x_mm'],
               'mean_y_mm': st['mean_y_mm'], 'l_bar_mm': st['l_bar_mm'],
               'l_max_mm': st['l_max_mm']}
        per = []
        for key, tag in zip('ab', stops):
            ss = repeat_stats([(s[2], s[3]) for s in mine if s[1] == tag])
            row['stop_' + key] = tag
            row['n_' + key] = ss['n'] if ss else 0
            row['l_bar_%s_mm' % key] = ss['l_bar_mm'] if ss else None
            per.append(ss)
        row['between_stops_mm'] = (math.hypot(per[0]['mean_x_mm'] - per[1]['mean_x_mm'],
                                              per[0]['mean_y_mm'] - per[1]['mean_y_mm'])
                                   if per[0] and per[1] else None)
        rows.append(row)
    complete = (len(rows) == len(points)
                and all(r['n_a'] >= count and r['n_b'] >= count for r in rows))
    value = (sum(r['l_bar_mm'] for r in rows) / len(rows)) if rows else None
    return {'points': rows, 'complete': complete, 'value_mm': value,
            'pass': bool(complete and value is not None and value <= limit_mm)}


class TcpRepeatSettings:
    def __init__(self, tag_first=106, tag_second=105, count=5, points=('P1', 'P2'),
                 markers=None, tag_size_m=0.060, frames=15, settle_s=1.0,
                 approach_above_m=0.05, vel_travel=30.0, vel_approach=15.0,
                 max_invalid=3, limit_mm=LIMIT_MM, undock_if_charging=True,
                 physical=None, save_images=True, dry_run=True, points_path=None, root=None,
                 image_root=None):
        self.tag_first, self.tag_second, self.count = int(tag_first), int(tag_second), int(count)
        self.points = [str(p).upper() for p in points]
        self.markers = {str(k).upper(): int(v) for k, v in (markers or {'P1': 25, 'P2': 26}).items()}
        self.tag_size_m, self.frames, self.settle_s = float(tag_size_m), int(frames), float(settle_s)
        self.approach_above_m = float(approach_above_m)
        self.vel_travel, self.vel_approach = float(vel_travel), float(vel_approach)
        self.max_invalid, self.limit_mm = int(max_invalid), float(limit_mm)
        self.undock_if_charging, self.physical = undock_if_charging, physical
        self.save_images, self.dry_run = bool(save_images), bool(dry_run)
        self.points_path, self.root, self.image_root = points_path, root, image_root

    def as_dict(self):
        return {k: v for k, v in self.__dict__.items()
                if k not in ('root', 'image_root')}


def _offsets_on_command_side(bridge):
    """Is arm_node applying the joint offsets to physical targets? None when
    it cannot be read (then the launch default, on, is assumed)."""
    fn = getattr(bridge, 'arm_offsets_cmd_enabled', None)
    if fn is not None:
        return fn()
    try:
        import rospy
        for name in rospy.get_param_names():
            if name.endswith('/apply_joint_offsets_cmd'):
                return bool(rospy.get_param(name))
    except Exception:
        pass
    return None


def _tcp_plan(s, entries, pose, lift_m, physical):
    """[(point, target6, above6, ok, why)] at one stop."""
    from robot_ui.tip_check import check_bounds
    out = []
    T_AW = arm_T_world(pose, lift_m)
    for pt in s.points:
        tgt = tcp_target(entries[pt], pose, lift_m, physical, T_AW)
        above = list(tgt)
        above[2] += s.approach_above_m * 1000.0
        ok, why = check_bounds(tgt)
        if ok and s.approach_above_m > 0:
            ok, why = check_bounds(above)
        out.append((pt, tgt, above, ok, why))
    return out


def _tcp_visit(ctx, s, entries, tag, physical, scale, img_dir, visit_no):
    """One stop: GOTO, then every point. Returns (results, fatal):
    results = [(point, m | None, note, ctxinfo)], fatal = a reason that must
    end the test (arm trouble, cancel), or None."""
    from robot_ui.tip_check import _robot_pose
    bridge = ctx.bridge
    info = {}
    ok, msg, t_cmd = _goto(ctx, tag)
    if not ok:
        return [(pt, None, f'GOTO {tag} failed: {msg}', info) for pt in s.points], (
            'cancelled' if (msg == 'cancelled' or ctx.cancelled()) else None)
    pose, why = _robot_pose(bridge, tag, t_cmd)
    if pose is None:
        return [(pt, None, why, info) for pt in s.points], None
    lift, why = _lift_m(bridge)
    if lift is None:
        return [(pt, None, why, info) for pt in s.points], None
    info.update(robot_x=pose.x, robot_y=pose.y, theta_deg=pose.theta, lift_mm=lift * 1000.0)
    _p, joints = _arm_pose(bridge)
    if joints is None or max(abs(a - b) for a, b in zip(joints, home_joints_deg())) > HOME_JOINT_TOL_DEG:
        return [], f'arm is not at the home pose after GOTO {tag} — nothing sent to the arm'
    plan = _tcp_plan(s, entries, pose, lift, physical)
    bad = [(pt, why) for pt, _t, _a, okb, why in plan if not okb]
    if bad:
        return [], f'target out of bounds at stop {tag}: {bad[0][0]} — {bad[0][1]}'

    results = []
    prev_above = None
    for k, (pt, tgt, above, _ok, _why) in enumerate(plan):
        if ctx.cancelled():
            return results, 'cancelled'
        steps = []
        if s.approach_above_m > 0:
            if prev_above is not None:
                steps.append((prev_above, True, s.vel_approach, 'up'))
            # the first move leaves the home pose: arm_node routes it through
            # the home via pose (user rule 2026-12-14); joint-interpolated
            steps.append((above, False, s.vel_travel, 'above ' + pt))
            steps.append((tgt, True, s.vel_approach, 'down to ' + pt))
        else:
            steps.append((tgt, False, s.vel_travel, 'to ' + pt))
        for target, linear, vel, what in steps:
            ok, msg = bridge.arm_move_cart(list(target), vel=vel, timeout=120.0,
                                           linear=linear, physical=physical)
            if not ok:
                return results, (f'arm move ({what}) at stop {tag} failed: {msg} — '
                                 'the arm is left where it stopped')
            if ctx.cancelled():
                return results, 'cancelled'
        prev_above = above
        m, note = measure_hand_tag(ctx, s.markers[pt], s.frames, s.settle_s, scale)
        if note == 'cancelled':
            return results, 'cancelled'
        tcp, jts = _arm_pose(bridge)
        pinfo = dict(info, target=list(tgt), tcp=None if tcp is None else list(tcp),
                     joints=None if jts is None else list(jts), image=None)
        if s.save_images and img_dir:
            pinfo['image'] = _save_hand_frame(
                bridge, os.path.join(img_dir, f'v{visit_no:02d}_tag{tag}_{pt}.png'))
        results.append((pt, m, note, pinfo))
    if s.approach_above_m > 0 and prev_above is not None:
        ok, msg = bridge.arm_move_cart(list(prev_above), vel=s.vel_approach, timeout=120.0,
                                       linear=True, physical=physical)
        if not ok:
            return results, f'arm move (up) at stop {tag} failed: {msg} — the arm is left there'
    ok, msg = bridge.arm_home(timeout=120.0)
    if not ok:
        return results, f'arm home at stop {tag} failed: {msg} — the base is not driven'
    return results, None


def _arm_at_home(bridge):
    _p, joints = _arm_pose(bridge)
    return joints is not None and max(
        abs(a - b) for a, b in zip(joints, home_joints_deg())) <= HOME_JOINT_TOL_DEG


def _tcp_home_first(ctx, s, entries):
    """Bring the arm to the home pose before the test drives (user,
    2026-12-14: the script does it instead of refusing — the arm is normally
    still standing where P2 was taught). The way a visit leaves a point:
    straight up to the travel height first when the flange is below it, then
    /arm/move_home (arm_node routes that through the via pose). None when the
    arm is at home, else the reason nothing further may run."""
    bridge = ctx.bridge
    if _arm_at_home(bridge):
        return None
    pose, _j = _arm_pose(bridge)
    if pose is None:
        return 'no valid /arm/state — is arm_node up?'
    if ctx.cancelled():
        return 'cancelled'
    travel_z = max(float(entries[p]['tcp_reading_arm'][2]) for p in s.points) \
        + s.approach_above_m * 1000.0
    if float(pose[2]) < travel_z - 1.0:
        up = [float(v) for v in pose]
        up[2] = travel_z
        ctx.log(f'arm is not at home: raising the flange {travel_z - float(pose[2]):.0f} mm '
                f'to z {travel_z:.0f} mm (MoveL), then Arm home pose')
        ok, msg = bridge.arm_move_cart(up, vel=s.vel_approach, linear=True, physical=False)
        if not ok:
            return (f'the arm is not at the home pose and the lift before homing failed ({msg}) '
                    '— bring it home by hand (Arm home pose)')
    else:
        ctx.log('arm is not at home: Arm home pose')
    if ctx.cancelled():
        return 'cancelled'
    ok, msg = bridge.arm_home()
    if not ok:
        return f'Arm home pose failed ({msg}) — the arm was left where it is'
    if not _arm_at_home(bridge):
        time.sleep(0.5)                 # one more /arm/state period
        if not _arm_at_home(bridge):
            return 'the arm did not reach the home pose'
    return None


def run_tcp_repeatability(ctx, s):
    """Item 1 (2026-12-14). Returns the summary dict (None: refused / dry run)."""
    from robot_ui.tip_check import design_stop_pose
    bridge = ctx.bridge
    stops = (s.tag_first, s.tag_second)
    ctx.log(f'KTL item 1 — TCP repeatability after transfer: stops {stops[0]} <-> {stops[1]}, '
            f'points {s.points} (hand_cam on tags {[s.markers.get(p) for p in s.points]}, '
            f'{s.tag_size_m * 1000:g} mm), {s.count} visits per stop; pass = mean of the '
            f"points' deviations <= {s.limit_mm:g} mm")
    if stops[0] == stops[1] or s.count < 1 or not s.points:
        ctx.log('REFUSED: two different stop tags, count >= 1 and at least one point are needed')
        return None
    entries = load_tcp_points(s.points_path)
    missing = [p for p in s.points if p not in entries]
    if missing:
        ctx.log(f'REFUSED: point(s) {missing} are not taught yet '
                f'({s.points_path or TCP_POINTS_PATH}). Jog the arm to the pose at stop '
                f'{stops[0]} or {stops[1]} and run tools/ktl_teach_point.py <name>.')
        return None
    if [p for p in s.points if p not in s.markers]:
        ctx.log('REFUSED: MARKERS needs a tag id for every point')
        return None
    scale, cfg_size = hand_cam_scale(s.tag_size_m)
    ctx.log(f'hand_cam detector is configured for {cfg_size} m tags; readings are scaled '
            f'x{scale:.4f} for the {s.tag_size_m * 1000:g} mm tags')
    physical = s.physical
    if physical is None:
        on = _offsets_on_command_side(bridge)
        physical = True if on is None else bool(on)
    for pt in s.points:
        e = entries[pt]
        if physical and not e.get('joint_offsets_applied'):
            ctx.log(f'REFUSED: {pt} was taught without the joint offsets but the arm is '
                    'commanded with them — teach it again')
            return None
        ctx.log(f"  {pt}: taught {e.get('taught')} at stop {e.get('stop_tag')}, lift "
                f"{e.get('lift_mm')} mm, marker {s.markers[pt]}")
    ctx.log('targets are sent as ' + ('PHYSICAL poses (joint offsets applied by arm_node, xy)'
                                      if physical else 'controller readings (no joint offsets)'))

    # Reach / clearance at the DESIGN stop poses, before anything moves.
    lift_now, why = _lift_m(bridge)
    lift_plan = lift_now if lift_now is not None else float(entries[s.points[0]]['lift_mm']) / 1000.0
    refuse = None
    for tag in stops:
        for pt, tgt, _above, okb, whyb in _tcp_plan(s, entries, design_stop_pose(tag), lift_plan, physical):
            ctx.log(f"  stop {tag} {pt}: flange ({tgt[0]:.0f}, {tgt[1]:.0f}, {tgt[2]:.0f}) mm, "
                    f"rpy ({tgt[3]:.1f}, {tgt[4]:.1f}, {tgt[5]:.1f}) — {'OK' if okb else 'OUT OF BOUNDS'}: {whyb}")
            if not okb and refuse is None:
                refuse = f'{pt} is out of bounds from stop {tag}: {whyb}'
    if s.dry_run:
        for pt in s.points:
            m, whym = measure_hand_tag(ctx, s.markers[pt], max(3, s.frames // 3), 0.1, scale, 2.0)
            ctx.log(f'  hand_cam now, tag {s.markers[pt]}: ' + (
                f"({m['x_mm']:+.1f}, {m['y_mm']:+.1f}) mm at {m['range_mm']:.0f} mm" if m
                else f'not seen ({whym})'))
        ctx.log('DRY RUN — nothing moves.' + (f' Would be REFUSED: {refuse}' if refuse else
                                              ' Set DRY_RUN = False to run.'))
        return None
    if refuse:
        ctx.log(f'REFUSED: {refuse}')
        return None
    if lift_now is None:
        ctx.log(f'REFUSED: {why}')
        return None
    for pt in s.points:
        if abs(lift_now * 1000.0 - float(entries[pt]['lift_mm'])) > TCP_LIFT_TOL_MM:
            ctx.log(f"REFUSED: the lift is at {lift_now * 1000:.1f} mm, {pt} was taught at "
                    f"{entries[pt]['lift_mm']} mm")
            return None
    why = _tcp_home_first(ctx, s, entries)
    if why:
        ctx.log(f'REFUSED: {why}')
        return None
    why = _preflight_drive(ctx, list(stops), s.undock_if_charging)
    if why:
        ctx.log(f'REFUSED: {why}')
        return None

    rec = Record('tcp_repeatability', TCP_COLS,
                 dict(s.as_dict(), physical=physical, hand_cam_scale=scale), s.root)
    rec.session['points'] = {p: entries[p] for p in s.points}
    rec._dump('session.yaml', rec.session)
    img_dir = os.path.join(s.image_root or TCP_IMAGE_ROOT, os.path.basename(rec.dir))
    ctx.log(f'record: {rec.dir}' + (f'  images: {img_dir}' if s.save_images else ''))
    counts = {(p, t): 0 for p in s.points for t in stops}
    samples = []
    stopped = None
    visit = 0
    invalid_run = 0
    try:
        ctx.log(f'positioning: GOTO {stops[1]} (not counted)')
        ok, msg, _t = _goto(ctx, stops[1])
        if not ok:
            stopped = f'positioning GOTO {stops[1]} failed: {msg}'
        here, k = stops[1], 0
        while stopped is None and min(counts.values()) < s.count:
            if ctx.cancelled():
                stopped = 'cancelled'
                break
            tag = stops[k % 2]
            k += 1
            if all(counts[(p, tag)] >= s.count for p in s.points):
                # this stop is complete; drive there only so the next visit of
                # the other stop again arrives from here
                ok, msg, _t = _goto(ctx, tag)
                if not ok:
                    stopped = f'GOTO {tag} failed: {msg}'
                here = tag
                continue
            visit += 1
            results, fatal = _tcp_visit(ctx, s, entries, tag, physical, scale,
                                        img_dir if s.save_images else None, visit)
            all_ok = bool(results) and all(m is not None for _p2, m, _n, _i in results)
            for pt, m, note, inf in results:
                used = bool(m is not None and counts[(pt, tag)] < s.count)
                tg, tc, jt = inf.get('target'), inf.get('tcp'), inf.get('joints')
                row = dict(visit=visit, time=time.strftime('%H:%M:%S'), from_tag=here,
                           stop_tag=tag, point=pt, marker_id=s.markers[pt],
                           valid=int(m is not None), used=int(used),
                           note='' if m is not None else note,
                           robot_x=_r(inf.get('robot_x'), 4), robot_y=_r(inf.get('robot_y'), 4),
                           theta_deg=_r(inf.get('theta_deg'), 3), lift_mm=_r(inf.get('lift_mm'), 1),
                           image=os.path.basename(inf['image']) if inf.get('image') else None,
                           battery_pct=_battery_pct(bridge))
                if m is not None:
                    row.update(x_mm=_r(m['x_mm'], 3), y_mm=_r(m['y_mm'], 3),
                               range_mm=_r(m['range_mm'], 1), yaw_deg=_r(m['yaw_deg'], 2),
                               frames=m['n'], sd_x_mm=_r(m['sd_x_mm'], 3), sd_y_mm=_r(m['sd_y_mm'], 3))
                for names, vals in ((('target_x', 'target_y', 'target_z', 'target_rx', 'target_ry', 'target_rz'), tg),
                                    (('tcp_x', 'tcp_y', 'tcp_z', 'tcp_rx', 'tcp_ry', 'tcp_rz'), tc),
                                    (('j1', 'j2', 'j3', 'j4', 'j5', 'j6'), jt)):
                    if vals is not None:
                        row.update({n: _r(v, 3) for n, v in zip(names, vals)})
                rec.row(**row)
                if used:
                    counts[(pt, tag)] += 1
                    samples.append((pt, tag, m['x_mm'], m['y_mm']))
                ctx.log(f"  visit {visit} stop {tag} {pt}: " + (
                    f"tag {s.markers[pt]} at ({m['x_mm']:+.2f}, {m['y_mm']:+.2f}) mm, range "
                    f"{m['range_mm']:.0f} mm  [{counts[(pt, tag)]}/{s.count}]"
                    + ('' if used else ' (extra, not used)') if m is not None
                    else f'INVALID — {note}'))
            here = tag if results or fatal is None else here
            if fatal:
                stopped = fatal
                break
            invalid_run = 0 if all_ok else invalid_run + 1
            if invalid_run >= s.max_invalid:
                why_ = next((n for _p2, m, n, _i in results if m is None), 'no result')
                stopped = f'{invalid_run} invalid visits in a row: {why_}'
    finally:
        st = tcp_repeat_stats(samples, s.points, stops, s.count, s.limit_mm)
        rows = []
        for r in st['points']:
            r = {k2: (_r(v, 3) if isinstance(v, float) else v) for k2, v in r.items()}
            r['marker_id'] = s.markers[r['point']]
            rows.append(r)
        summary = {'complete': st['complete'], 'pass': st['pass'], 'stopped': stopped,
                   'value_mm': _r(st['value_mm'], 3), 'limit_mm': s.limit_mm, 'visits': visit,
                   'points': rows}
        rec.summary(rows, TCP_SUMMARY_COLS, {'result': summary})
        rec.close()
    for r in rows:
        ctx.log(f"{r['point']}: n {r['n']}, deviation {r['l_bar_mm']:.2f} mm (max "
                f"{r['l_max_mm']:.2f}); stop {r['stop_a']} alone {r['l_bar_a_mm']} mm, stop "
                f"{r['stop_b']} alone {r['l_bar_b_mm']} mm, between the two stops' means "
                f"{r['between_stops_mm']} mm")
    if stopped:
        ctx.log(f'STOPPED: {stopped}')
    if summary['complete']:
        ctx.log(f"item 1: {'PASS' if summary['pass'] else 'FAIL'} — mean of the points' "
                f"deviations {summary['value_mm']:.2f} mm (limit {s.limit_mm:g} mm)")
    else:
        ctx.log('item 1: INCOMPLETE'
                + (f" (so far {summary['value_mm']:.2f} mm)" if summary['value_mm'] is not None else ''))
    if s.save_images and getattr(s, 'report', True) and samples:
        summary['report'] = _auto_report(ctx, 'tcp', img_dir, s.limit_mm, tag_size_m=s.tag_size_m,
                                         markers={p: int(s.markers[p]) for p in s.points})
    return summary

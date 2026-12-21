#!/usr/bin/env python3
"""Offline checks of the FINAL-TAG align band (robot.yaml `final_align`,
user decision 2026-12-16): the align that leaves the base at the LAST tag
of a command uses a tighter yaw band (0.1 deg) than every other align
(align_threshold_deg, 0.2), because the arm works there and a yaw error is
a tip error along the lane (1.7 mm per 0.1 deg at 1 m of reach).

    python3 src/apriltag_nav/tools/check_final_align.py

Runs the real MobileController with the real robot.yaml against the 2-D
plant of check_nav_sequencing.py, with corner noise on the detections and,
for one case, a base that under-executes small turns. Exit status 1 on
failure.
"""
import copy
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import check_nav_sequencing as H  # noqa: E402  (stubs rospy, loads the controller)
import check_via_tags as V        # noqa: E402  (corner noise)

CAM, CLK, LOG, Rate = H.CAM, H.CLK, H.LOG, H.Rate
# Corner noise (px). A 90 mm tag's edge is 271 px, so 0.05 px is ~0.015 deg
# per frame — the at-rest repeatability measured on the robot is 0.013 deg
# (plate calibration O-21). 0.3 px (0.09 deg per frame, what check_via_tags
# uses) is larger than the band under test.
NOISE = 0.05
WEAK = (0.6, 0.0)   # executes 60 % of an angular command, no dead band
TOL = 0.03          # plant truth vs the 3-frame median the align judged, deg
checks = []


def check(name, cond, detail=''):
    checks.append(bool(cond))
    print(('PASS ' if cond else 'FAIL ') + name + (f'  [{detail}]' if detail else ''))


def cfg_with(via=False, **fa):
    cfg = copy.deepcopy(H.CFG0)
    cfg['robot'].setdefault('via_tag', {})['enabled'] = via
    cfg['robot'].setdefault('final_align', {})
    cfg['robot']['final_align'].update(fa)
    return cfg


def weak_turns(p, gain, dead):
    """The base executes only `gain` of an angular command and nothing at
    all below `dead` rad/s (stiction): what the real skid-steer base does
    to small in-place turns."""
    real = p.cmd

    def cmd():
        v, w = real()
        return v, (0.0 if abs(w) < dead else w * gain)
    p.cmd = cmd


def run(ids, tags, cfg, reverse=False, y0=0.0, psi0=0.0, noise=None, weak=None):
    """move_to_tag(ids[-1]) along the lane `ids`. Returns a result dict."""
    c, p = H.make(tags[ids[0]][0] - CAM, y0, psi0, dict(tags), cfg)
    if noise:
        V.add_noise(p, noise[0], noise[1])
    if weak:
        weak_turns(p, *weak)
    direction = 'backward' if reverse else 'forward'
    for a, b in zip(ids, ids[1:]):
        c.map_mgr.edges[(a, b)] = {'type': 'move', 'direction': direction}
    c.map_mgr.get_tag_info = lambda t: {'x': tags[t][0], 'y': tags[t][1], 'zone': 'A'}
    c.map_mgr.path = list(ids)
    c.last_known_tag = ids[0]
    calls = []
    H.spy(c, calls)
    records = []
    real_rec = c._record_tag_offset

    def rec(tag_id, tag, stage, **kw):
        if stage == 'aligned':
            records.append(dict(tag=tag_id, yaw=kw.get('yaw_error_deg'), **(kw.get('extra') or {})))
        return real_rec(tag_id, tag, stage, **kw)
    c._record_tag_offset = rec
    t0 = CLK.t
    ok = c.move_to_tag(ids[-1])
    dur = CLK.t - t0
    for _ in range(20):
        Rate(20).sleep()
    return {'ok': ok, 'calls': calls, 'records': records, 'dur': dur, 'c': c, 'p': p,
            'yaw_deg': math.degrees(H.wrap(p.psi)),
            'final_log': [l for l in LOG if 'last tag of the command' in l],
            'missed_log': [l for l in LOG if 'not the final band' in l]}


def main():
    ids = [101, 102, 103, 104]
    lane = {t: (0.40 * i, 0.0) for i, t in enumerate(ids)}
    normal = float(H.CFG0['robot']['align_threshold_deg'])
    fa0 = H.CFG0['robot'].get('final_align') or {}
    tight = float(fa0.get('threshold_deg', 0.1))
    on = cfg_with(enabled=True)
    off = cfg_with(enabled=False)

    check('A0 robot.yaml: final_align on, band tighter than align_threshold_deg, work tags only',
          fa0.get('enabled') is True and tight < normal and fa0.get('tag_ranges') == [[100, 199]],
          f'{fa0} vs {normal}')

    # ---- A. forward lane, every tag aligned (via off): only the last one is tight
    r = run(ids, lane, on, y0=0.004, noise=(NOISE, 1))
    al = [x for x in r['records']]
    check('A1 forward 3 hops: every tag aligned, the command succeeds',
          r['ok'] and [x['tag'] for x in al] == [101, 102, 103, 104], str([x['tag'] for x in al]))
    check('A2 bands: first-hop and intermediate aligns use the normal band, the last tag the tight one',
          [x.get('align_band_deg') for x in al] == [normal, normal, normal, tight],
          str([x.get('align_band_deg') for x in al]))
    check('A3 one "last tag of the command" log line, for tag 104',
          len(r['final_log']) == 1 and '(104)' in r['final_log'][0], str(r['final_log']))
    check('A4 the base rests inside the tight band at the last tag (plant truth)',
          abs(r['yaw_deg']) < tight + TOL, f"{r['yaw_deg']:+.3f} deg")
    check('A5 the mark is dropped after the command', r['c']._final_align_tag is None)

    # ---- B. disabled: one band everywhere
    r = run(ids, lane, off, y0=0.004, noise=(NOISE, 1))
    check('B1 enabled false: every align on the normal band, no final log line',
          r['ok'] and all(x.get('align_band_deg') == normal for x in r['records'])
          and not r['final_log'], str([x.get('align_band_deg') for x in r['records']]))

    # ---- C. a base that executes 60 % of a turn command (the real base
    #         under-executes small turns): with one band the yaw left at
    #         the last tag spreads like the robot's records (sd 0.11 deg
    #         since 2026-09-29); the final band halves it
    def spread(cfg):
        out = []
        for seed in range(16):
            rng = np.random.RandomState(100 + seed)
            r = run(ids[-2:], lane, cfg, y0=rng.uniform(-0.006, 0.006),
                    psi0=math.radians(rng.uniform(-0.6, 0.6)), noise=(NOISE, seed),
                    weak=WEAK)
            if not r['ok']:
                return None
            out.append((r['yaw_deg'], r['records'][-1].get('align_passes'), r['dur']))
        return np.array(out)
    s_on, s_off = spread(on), spread(off)
    ok = s_on is not None and s_off is not None
    check('C1 16 single-hop arrivals with the weak base, each way, all succeed', ok)
    if ok:
        check('C2 final band on: every arrival rests inside 0.1 deg (+ noise); off: inside 0.2 but not all inside 0.1',
              np.abs(s_on[:, 0]).max() < tight + TOL and tight + TOL < np.abs(s_off[:, 0]).max() < normal + TOL,
              f"on max {np.abs(s_on[:, 0]).max():.3f}, off max {np.abs(s_off[:, 0]).max():.3f}")
        check('C3 the yaw spread at the last tag is at most 60 % of the one-band spread',
              s_on[:, 0].std() < 0.6 * s_off[:, 0].std(),
              f"sd on {s_on[:, 0].std():.3f} / off {s_off[:, 0].std():.3f} deg; passes mean "
              f"{s_on[:, 1].mean():.2f} / {s_off[:, 1].mean():.2f}; hop time mean "
              f"{s_on[:, 2].mean():.1f} / {s_off[:, 2].mean():.1f} s")

    # ---- D. reverse arrival: the align on the REV column stays normal, the
    #         one after the re-seat (where the base stays) is tight
    rids = [104, 103, 102]
    r = run(rids, lane, on, reverse=True, noise=(NOISE, 3))
    last = [x for x in r['records'] if x['tag'] == 102]
    check('D1 reverse 2 hops end with a re-seat: two aligns on the last tag',
          r['ok'] and len(last) == 2, str([(x['tag'], x.get('align_band_deg')) for x in r['records']]))
    check('D2 the align on the REV column is normal, the one after the re-seat tight',
          [x.get('align_band_deg') for x in last] == [normal, tight]
          and len(r['final_log']) == 1, str([x.get('align_band_deg') for x in last]))
    check('D3 the base rests inside the tight band after the re-seat',
          abs(r['yaw_deg']) < tight + TOL, f"{r['yaw_deg']:+.3f} deg")

    # ---- E. tag outside tag_ranges: not tight
    r = run(ids, lane, cfg_with(enabled=True, tag_ranges=[[100, 103]]), noise=(NOISE, 4))
    check('E1 last tag outside tag_ranges: the normal band',
          r['ok'] and r['records'][-1].get('align_band_deg') == normal and not r['final_log'])
    r = run(ids, lane, cfg_with(enabled=True, tag_ranges=[]), noise=(NOISE, 4))
    check('E2 empty tag_ranges = every tag', r['ok'] and r['records'][-1].get('align_band_deg') == tight)
    r = run(ids, lane, cfg_with(enabled=True, threshold_deg=0.3), noise=(NOISE, 4))
    check('E3 a final band wider than the normal one is ignored',
          r['ok'] and r['records'][-1].get('align_band_deg') == normal and not r['final_log'])

    # ---- F. a final band below the measurement noise: it is missed,
    #         the stop is accepted inside the normal band and says so
    r = run(ids[-2:], lane, cfg_with(enabled=True, threshold_deg=0.002, max_passes=4),
            psi0=math.radians(0.4), noise=(NOISE, 5), weak=WEAK)
    last = r['records'][-1]
    check('F1 unreachable final band: the command still succeeds',
          r['ok'], f"yaw {r['yaw_deg']:+.3f}, record {last}")
    check('F2 the record says the final band was missed, after max_passes, not "residual accepted"',
          last.get('align_final_band_missed') is True and last.get('align_passes') == 4
          and not last.get('align_residual_accepted') and len(r['missed_log']) == 1
          and abs(last['yaw']) < normal, str(last))

    # ---- G. with VIA tags on, the last tag is still stopped at and tight
    r = run(ids, lane, cfg_with(via=True, enabled=True), noise=(NOISE, 6))
    check('G1 via tags passed, the last tag aligned on the tight band',
          r['ok'] and r['records'][-1]['tag'] == 104
          and r['records'][-1].get('align_band_deg') == tight
          and abs(r['yaw_deg']) < tight + TOL,
          f"{[(x['tag'], x.get('align_band_deg')) for x in r['records']]} yaw {r['yaw_deg']:+.3f}")

    # ---- H. a failed command drops the mark too
    c, p = H.make(lane[101][0] - CAM, 0.0, 0.0, dict(lane), on)
    c.map_mgr.path = None
    c.map_mgr.find_path = lambda a, b: None
    c.last_known_tag = 101
    ok = c.move_to_tag(104)
    check('H1 no path: the command fails and the mark is dropped',
          ok is False and c._final_align_tag is None)

    n = sum(checks)
    print(f'\n{n}/{len(checks)} checks passed')
    return 0 if n == len(checks) else 1


if __name__ == '__main__':
    sys.exit(main())

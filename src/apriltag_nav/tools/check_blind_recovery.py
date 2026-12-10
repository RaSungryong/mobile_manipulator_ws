#!/usr/bin/env python3
"""Offline checks of the BLIND RECOVERY (robot.yaml `blind_recovery`,
2026-12-10): a command that starts with no tag in front_cam's view, after a
straight hop was interrupted between two tags, first drives the base back
onto the tag of that hop that lies toward the NEW destination, aligns
there, and only then plans its route.

    python3 src/apriltag_nav/tools/check_blind_recovery.py

Runs the real MobileController with the real robot.yaml against the 2-D
plant of check_nav_sequencing.py (0.55 s angular / 0.25 s linear command
delay, 0.1 s image latency, bumper occlusion). Exit status 1 on failure.
"""
import copy
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import check_nav_sequencing as H  # noqa: E402  (stubs rospy, loads the controller)

CAM, CLK, LOG, Rate = H.CAM, H.CLK, H.LOG, H.Rate
IDS = [101, 102, 103, 104, 105, 106]
TAGS = {t: (0.40 * i, 0.0) for i, t in enumerate(IDS)}
checks = []


def check(name, cond, detail=''):
    checks.append(bool(cond))
    print(('PASS ' if cond else 'FAIL ') + name + (f'  [{detail}]' if detail else ''))


def cfg_with(**rec):
    cfg = copy.deepcopy(H.CFG0)
    cfg['robot'].setdefault('blind_recovery', {})
    cfg['robot']['blind_recovery'].update(rec)
    return cfg


def settle(n=40):
    for _ in range(n):
        Rate(20).sleep()


def lane(start, cfg=None):
    """Controller + plant on the six-tag lane (x axis, 0.40 m apart), lens
    over tag `start` — where a forward arrival leaves it."""
    c, p = H.make(TAGS[start][0] - CAM, 0.0, 0.0, dict(TAGS), cfg)
    for a, b in zip(IDS, IDS[1:]):
        c.map_mgr.edges[(a, b)] = {'type': 'move', 'direction': 'forward'}
        c.map_mgr.edges[(b, a)] = {'type': 'move', 'direction': 'backward'}
    c.map_mgr.get_tag_info = lambda t: {'x': TAGS[t][0], 'y': TAGS[t][1], 'zone': 'A'}

    def find_path(a, b):
        i, j = IDS.index(a), IDS.index(b)
        return IDS[i:j + 1] if i <= j else IDS[j:i + 1][::-1]
    c.map_mgr.find_path = find_path
    c.last_known_tag = start
    calls = []
    H.spy(c, calls)
    return c, p, calls


def interrupted(start, dest, cond, cfg=None):
    """Drive start -> dest and preempt when cond(plant) first holds.
    Returns (c, p, calls) with the base at rest and the log / calls cleared."""
    c, p, calls = lane(start, cfg)
    step = H.STEP_HOOK[0]

    def hook(dt):
        step(dt)
        if cond(p) and not c.stop_requested:
            c.preempt_stop_robot()
    H.STEP_HOOK[0] = hook
    ok = c.move_to_tag(dest)
    H.STEP_HOOK[0] = step
    settle()
    assert not ok, 'the first command was supposed to be interrupted'
    del calls[:]
    LOG.clear()
    return c, p, calls


def lens_x(p):
    return p.x + CAM * math.cos(p.psi)


def at_tag(p, tag, tol_mm=5.0, tol_deg=0.25):
    lx, ly = p.lens()
    return (math.hypot(lx - TAGS[tag][0], ly - TAGS[tag][1]) * 1000.0 < tol_mm
            and abs(math.degrees(H.wrap(p.psi))) < tol_deg)


def recover_lines():
    return [l for l in LOG if l.startswith('[Recover]')]


# forward hop 102 -> 103 interrupted ~0.13 m past 102 (neither tag in view)
FWD_CUT = lambda p: lens_x(p) > TAGS[102][0] + 0.10          # noqa: E731
# reverse hop 104 -> 103 interrupted with the lens between the two
REV_CUT = lambda p: lens_x(p) < TAGS[104][0] - 0.25          # noqa: E731


def main():
    # ---- A. forward hop interrupted, new destination BEHIND ----------------
    c, p, calls = interrupted(101, 105, FWD_CUT)
    x0 = lens_x(p)
    check('A1 the interruption leaves the base between 102 and 103 with no tag in view',
          c.get_current_tag_id() is None and TAGS[102][0] + 0.05 < x0 < TAGS[103][0] - 0.21
          and c._hop_ctx is not None and (c._hop_ctx['start'], c._hop_ctx['target']) == (102, 103),
          f'lens x {x0:.3f}, ctx {c._hop_ctx and (c._hop_ctx["start"], c._hop_ctx["target"])}')
    xmax = [x0]
    step = H.STEP_HOOK[0]

    def hook(dt):
        step(dt)
        xmax[0] = max(xmax[0], lens_x(p))
    H.STEP_HOOK[0] = hook
    ok = c.move_to_tag(101)
    H.STEP_HOOK[0] = step
    settle()
    first = calls[0] if calls else None
    exp = 0.161 + (x0 - TAGS[102][0])
    check('A2 GOTO 101: the first drive is BACKWARD onto 102 (the destination side), '
          'distance = REV column + the odom travel past 102',
          bool(first) and first[:3] == ('pp', 102, 'backward') and abs(first[3] - exp) < 0.02,
          f'{first}, expected ~{exp:.3f}')
    check('A3 the base never moved further away from the destination',
          xmax[0] < x0 + 0.005, f'max lens x {xmax[0]:.3f} vs {x0:.3f}')
    check('A4 aligned on 102, then the normal route 102 -> 101, and the command ends on 101',
          ok and ('align', 102) in calls and any(x[:2] == ('pp', 101) for x in calls)
          and at_tag(p, 101) and c._hop_ctx is None and c.last_known_tag == 101,
          f'ok {ok}, lens {lens_x(p):.4f}, yaw {math.degrees(p.psi):+.2f}')
    check('A5 the log says what was done', any('Destination 101 lies on tag 102' in l
                                             for l in recover_lines()), str(recover_lines()[:1]))

    # ---- B. same interruption, new destination AHEAD: the hop is resumed ----
    c, p, calls = interrupted(101, 105, FWD_CUT)
    x0 = lens_x(p)
    xmin = [x0]
    step = H.STEP_HOOK[0]

    def hook(dt):
        step(dt)
        xmin[0] = min(xmin[0], lens_x(p))
    H.STEP_HOOK[0] = hook
    ok = c.move_to_tag(106)
    H.STEP_HOOK[0] = step
    settle()
    first = calls[0] if calls else None
    exp = TAGS[103][0] - x0
    check('B1 GOTO 106: the first drive is FORWARD onto 103, the remaining distance of the hop',
          bool(first) and first[:3] == ('pp', 103, 'forward') and abs(first[3] - exp) < 0.02,
          f'{first}, expected ~{exp:.3f}')
    check('B2 never backward, and the command ends on 106',
          ok and xmin[0] > x0 - 0.005 and at_tag(p, 106),
          f'ok {ok}, min lens x {xmin[0]:.3f}, lens {lens_x(p):.4f}')

    # ---- C. the destination is the hop's own start tag ----------------------
    c, p, calls = interrupted(101, 105, FWD_CUT)
    ok = c.move_to_tag(102)
    settle()
    check('C1 GOTO 102 from past 102: backward onto it, then the end-of-command re-seat '
          'puts it on the FWD column',
          ok and calls[0][:3] == ('pp', 102, 'backward')
          and any(x[:3] == ('pp', 102, 'forward') for x in calls[1:]) and at_tag(p, 102),
          f'ok {ok}, {[x[:3] for x in calls if x[0] == "pp"]}, lens {lens_x(p):.4f}')

    # ---- D. a REVERSE hop interrupted --------------------------------------
    c, p, calls = interrupted(105, 101, REV_CUT)
    x0 = lens_x(p)
    check('D1 reverse hop 104 -> 103 interrupted with no tag in view',
          c.get_current_tag_id() is None and (c._hop_ctx['start'], c._hop_ctx['target']) == (104, 103),
          f'lens x {x0:.3f}')
    ok = c.move_to_tag(105)
    settle()
    first = calls[0] if calls else None
    exp = TAGS[104][0] - x0
    check('D2 GOTO 105 (back where it came from): FORWARD onto 104, then on to 105',
          ok and bool(first) and first[:3] == ('pp', 104, 'forward')
          and abs(first[3] - exp) < 0.02 and at_tag(p, 105),
          f'ok {ok}, {first}, expected ~{exp:.3f}, lens {lens_x(p):.4f}')
    c, p, calls = interrupted(105, 101, REV_CUT)
    x0 = lens_x(p)
    ok = c.move_to_tag(101)
    settle()
    first = calls[0] if calls else None
    exp = x0 - (TAGS[103][0] - 0.161)
    check('D3 GOTO 101 (same way on): BACKWARD onto 103, then on to 101',
          ok and bool(first) and first[:3] == ('pp', 103, 'backward')
          and abs(first[3] - exp) < 0.02 and at_tag(p, 101),
          f'ok {ok}, {first}, expected ~{exp:.3f}, lens {lens_x(p):.4f}')

    # ---- E. a tag in view at the interruption: nothing new happens ----------
    c, p, calls = interrupted(101, 105, lambda q: lens_x(q) > TAGS[103][0] - 0.12)
    seen = c.get_current_tag_id()
    ok = c.move_to_tag(101)
    settle()
    check('E1 tag in view after the stop: no recovery drive, the route starts from that tag',
          ok and seen == 103 and not any('no tag in view' in l for l in recover_lines())
          and calls[0] == ('align', 103) and at_tag(p, 101),
          f'seen {seen}, first {calls[:1]}')

    # ---- F. the tag is not where odom says: bounded, then failure -----------
    c, p, calls = interrupted(101, 105, FWD_CUT)
    x0 = lens_x(p)
    del p.tags[102]                      # e.g. covered: it will never be seen
    ok = c.move_to_tag(101)
    settle()
    x1 = lens_x(p)
    settle(20)
    planned = calls[0][3] if calls else 0.0
    check('F1 the drive stops within the overrun limit and the command fails with the reason',
          (not ok) and abs(lens_x(p) - x1) < 1e-6
          and planned < (x0 - x1) < planned + 0.10 + 0.04
          and 'blind recovery' in str(c.last_refusal_reason)
          and len([x for x in calls if x[0] == 'pp']) == 1,
          f'ok {ok}, planned {planned:.3f}, driven {x0 - x1:.3f}, reason {c.last_refusal_reason}')

    # ---- G. the base is no longer on the hop's line: refused, no motion -----
    c, p, calls = interrupted(101, 105, FWD_CUT)
    p.odom_y += 0.08                     # e.g. pushed sideways by hand
    settle(2)
    x0 = lens_x(p)
    ok = c.move_to_tag(101)
    settle()
    check('G1 80 mm beside the line: refused with the reason, nothing driven',
          (not ok) and not calls and abs(lens_x(p) - x0) < 1e-6
          and 'off the hop line' in str(c.last_refusal_reason), f'{c.last_refusal_reason}')
    c, p, calls = interrupted(101, 105, FWD_CUT)
    c._hop_ctx['edge'] = 0.05            # tag further than the hop + max_extra_m
    ok = c.move_to_tag(101)
    check('G2 a tag further away than the hop + max_extra_m: refused, nothing driven',
          (not ok) and not calls and 'away by odom' in str(c.last_refusal_reason),
          f'{c.last_refusal_reason}')

    # ---- H. cancel during the recovery drive --------------------------------
    c, p, calls = interrupted(101, 105, FWD_CUT)
    step = H.STEP_HOOK[0]

    def hook(dt):
        step(dt)
        if abs(p.last_v) > 0.005 and not c.stop_requested:
            c.preempt_stop_robot()
    H.STEP_HOOK[0] = hook
    ok = c.move_to_tag(101)
    H.STEP_HOOK[0] = step
    settle()
    x1 = lens_x(p)
    settle(20)
    check('H1 preempt while recovering: False, at rest, not reported as a refusal, hop still on record',
          (not ok) and abs(lens_x(p) - x1) < 1e-6 and c.last_refusal_reason is None
          and c._hop_ctx is not None, f'reason {c.last_refusal_reason}')
    ok = c.move_to_tag(101)
    settle()
    check('H2 and the next command recovers from there', ok and at_tag(p, 101),
          f'ok {ok}, lens {lens_x(p):.4f}')

    # ---- I. switched off / nothing on record: the old behaviour -------------
    c, p, calls = interrupted(101, 105, FWD_CUT, cfg_with(enabled=False))
    t0 = CLK.t
    ok = c.move_to_tag(101)
    check('I1 enabled false: fallback to last_known_tag and the align timeout, as before',
          (not ok) and any('fallback to last_known_tag=102' in l for l in LOG)
          and not any(x[0] == 'pp' for x in calls) and CLK.t - t0 > 15.0,
          f'{CLK.t - t0:.1f} s')
    c, p, calls = lane(101)
    p.x += 0.13                          # parked between tags, no hop on record
    settle(5)
    ok = c.move_to_tag(103)
    check('I2 no interrupted hop on record: not used, fallback as before',
          (not ok) and any('not used' in l for l in recover_lines())
          and not any(x[0] == 'pp' for x in calls), str(recover_lines()))

    # ---- J. a normal lane leaves nothing behind -----------------------------
    c, p, calls = lane(101)
    ok = c.move_to_tag(104)
    check('J1 after an uninterrupted command no hop is on record and nothing was recovered',
          ok and c._hop_ctx is None and not recover_lines(), '')

    n_fail = len(checks) - sum(checks)
    print(f'\n{sum(checks)} ok, {n_fail} failed')
    return 1 if n_fail else 0


if __name__ == '__main__':
    sys.exit(main())

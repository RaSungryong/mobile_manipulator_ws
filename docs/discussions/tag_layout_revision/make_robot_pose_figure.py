#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""The DECIDED tag layout (08_layout_new.png) with the mobile robot drawn at a few stops.

Writes next to this file:
  11_layout_new_with_robot.png   the new layout + the robot's outline at one tag per zone (A, B, C, D, E)

08_layout_new.png is NOT touched: this script draws its own copy of that figure with the functions of
make_layout_figures.py and adds the robots on top.

What is drawn per robot (all DESIGN values, to scale):
  outline       chassis 0.90 m long x 0.70 m wide, centred on the stop pose, square to the lane
                (robot.yaml robot.length / robot.width; thick edge = front)
  centre mark   the stop pose = the base (rotation) centre, 0.55 m behind the tag (camera_offset)
  lens ring     front_cam's lens, 0.55 m ahead of the centre = 0.10 m ahead of the front bumper,
                i.e. straight above the tag the robot stopped on
  arm base ring arm base, 0.10 m to the robot's right (design mount)
Assumed, not measured: the rotation centre is the chassis' geometric centre.

Needs PyYAML, numpy, Pillow (no ROS).
Run:  python3 make_robot_pose_figure.py              (the five tags below)
      python3 make_robot_pose_figure.py 403 108 111 125 138
"""
import math, os, sys
from PIL import Image, ImageDraw

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
if not hasattr(ImageDraw.ImageDraw, 'textsize'):          # Pillow >= 10: make_layout_figures uses textsize
    def _textsize(self, s, font=None):
        b = self.textbbox((0, 0), s, font=font)
        return b[2], b[3]
    ImageDraw.ImageDraw.textsize = _textsize
import make_layout_figures as L                           # noqa: E402  (layout constants + drawing)

OUT = '11_layout_new_with_robot.png'
PICK = [401, 106, 114, 122, 135]      # one tag per zone A, B, C, D, E (an arbitrary choice)
HALF_L, HALF_W = 0.45, 0.35           # chassis 0.90 x 0.70 m
C_ROBOT = (16, 140, 108)              # not used by the layout figure (blue = tags, red / yellow = seams)
SIDE = {'A': 'N', 'B': 'W', 'C': 'W', 'D': 'E', 'E': 'E'}       # where the robot's label goes
FACING = {90: '북쪽', -90: '남쪽', 0: '동쪽', 180: '서쪽'}
SS = L.SS


def num(v, nd=2):
    return ('%+.*f' % (nd, v)).replace('-', '−')


def geom(t):
    """Stop pose -> chassis corners (front-left, front-right, rear-right, rear-left), all in world m."""
    sx, sy, h = L.stop_of(t)
    r = math.radians(h)
    f, l = (math.cos(r), math.sin(r)), (-math.sin(r), math.cos(r))
    pt = lambda a, b: (sx + a * f[0] + b * l[0], sy + a * f[1] + b * l[1])
    return dict(c=(sx, sy), h=h, f=f, l=l,
                corners=[pt(HALF_L, HALF_W), pt(HALF_L, -HALF_W), pt(-HALF_L, -HALF_W), pt(-HALF_L, HALF_W)],
                bumper=pt(HALF_L, 0.0), lens=pt(L.CAM, 0.0), arm=L.arm_base_of(t))


def bbox(g):
    xs, ys = [p[0] for p in g['corners']], [p[1] for p in g['corners']]
    return min(xs), min(ys), max(xs), max(ys)


def check(picked, new):
    assert len(picked) == 5, 'five tags, one per zone'
    zones = [new[i]['zone'] for i in picked]
    assert sorted(zones) == list('ABCDE'), 'one tag per zone A, B, C, D, E: got %s' % zones
    gs = {i: geom(new[i]) for i in picked}
    for i in picked:
        for j in picked:
            if i < j:
                a, b = bbox(gs[i]), bbox(gs[j])
                apart = a[2] <= b[0] or b[2] <= a[0] or a[3] <= b[1] or b[3] <= a[1]
                assert apart, 'the robots at tags %d and %d would overlap - pick stops further apart' % (i, j)
    return gs


def layout(d, new):
    """The new-layout branch of make_layout_figures.figure(), unchanged."""
    L.floor(d)
    f_id = L.font(21, True)
    for t in new.values():
        if t['type'] == 'WORK':
            L.base_leader(d, t, L.C_NEW)
    for i in sorted(new):
        t = new[i]
        ring = L.ring_for(t)
        L.tag_mark(d, t, L.C_NEW if t['status'] in ('new', 'moved') else L.C_SAME, True, ring)
        L.tag_label(d, t, f_id, L.INK, ring=bool(ring))
        if t['type'] == 'WORK':
            L.base_mark(d, t, L.C_NEW, True)


def robot_fill(img, gs):
    ov = Image.new('RGBA', img.size, (0, 0, 0, 0))
    do = ImageDraw.Draw(ov)
    for g in gs.values():
        do.polygon([L.P(*p) for p in g['corners']], fill=C_ROBOT + (46,))
    return Image.alpha_composite(img.convert('RGBA'), ov).convert('RGB')


def robot_lines(d, t, g):
    P = L.P
    c = [P(*p) for p in g['corners']]
    d.line(c + [c[0]], fill=C_ROBOT, width=3 * SS)
    d.line([c[0], c[1]], fill=C_ROBOT, width=9 * SS)                       # front bumper
    # heading arrow from the centre
    (sx, sy), f, l = g['c'], g['f'], g['l']
    tip = (sx + 0.30 * f[0], sy + 0.30 * f[1])
    d.line([P(sx, sy), P(*tip)], fill=C_ROBOT, width=4 * SS)
    for s in (+1, -1):
        w = (tip[0] - 0.07 * f[0] + s * 0.045 * l[0], tip[1] - 0.07 * f[1] + s * 0.045 * l[1])
        d.line([P(*tip), P(*w)], fill=C_ROBOT, width=4 * SS)
    # base centre
    (px, py), r = P(sx, sy), 11 * SS
    d.ellipse([px - r, py - r, px + r, py + r], fill=L.SURF, outline=C_ROBOT, width=3 * SS)
    d.line([(px - r, py), (px + r, py)], fill=C_ROBOT, width=3 * SS)
    d.line([(px, py - r), (px, py + r)], fill=C_ROBOT, width=3 * SS)
    # front_cam lens: a ring around the point under the lens, a stub from the bumper
    (bx, by), (lx, ly), r = P(*g['bumper']), P(*g['lens']), 0.085 * L.PPM
    d.line([(bx, by), (lx, ly)], fill=C_ROBOT, width=5 * SS)
    d.ellipse([lx - r, ly - r, lx + r, ly + r], outline=C_ROBOT, width=4 * SS)
    L.tag_mark(d, t, L.C_NEW if t['status'] in ('new', 'moved') else L.C_SAME, True)   # the tag back on top
    # arm base
    (ax, ay), r = P(*g['arm']), 16 * SS
    d.ellipse([ax - r, ay - r, ax + r, ay + r], outline=C_ROBOT, width=4 * SS)
    if t['type'] != 'WORK':                                               # scan tags already carry the dot
        d.ellipse([ax - 6 * SS, ay - 6 * SS, ax + 6 * SS, ay + 6 * SS], fill=C_ROBOT)


def robot_label(d, t, g):
    fb, fn = L.font(19, True), L.font(17)
    lines = [('로봇 — 태그 %d 에 정지' % t['id'], fb, C_ROBOT),
             ('중심 (%s, %s) m' % (num(g['c'][0]), num(g['c'][1])), fn, L.INK),
             ('방향 %s° (%s)' % (num(g['h'], 0), FACING[int(round(g['h']))]), fn, L.INK),
             ('암 베이스 (%s, %s) m' % (num(g['arm'][0]), num(g['arm'][1])), fn, L.INK)]
    lh, pad = 27 * SS, 9 * SS
    w = max(d.textsize(s, font=f)[0] for s, f, _ in lines) + 2 * pad
    h = lh * len(lines) + 2 * pad
    x0, y0, x1, y1 = bbox(g)
    gap = 0.04
    side = SIDE[t['zone']]
    if side == 'W':
        px, py = L.P(x0 - gap, (y0 + y1) / 2); bx, by = px - w, py - h / 2
    elif side == 'E':
        px, py = L.P(x1 + gap, (y0 + y1) / 2); bx, by = px, py - h / 2
    else:
        px, py = L.P((x0 + x1) / 2, y1 + gap); bx, by = px - w / 2, py - h
    d.rectangle([bx, by, bx + w, by + h], fill=L.SURF, outline=C_ROBOT, width=2 * SS)
    for k, (s, f, col) in enumerate(lines):
        L.text(d, (bx + pad, by + pad + lh * k + lh / 2), s, f, col, 'lm')


def legend(d, title, sub, picked):
    """make_layout_figures.legend() with four more keys.  That function skips a symbol it does not know
    but leaves its slot empty, so the robot's symbols are drawn into those slots afterwards."""
    keys = {'robot': '로봇 외곽 0.90 × 0.70 m (굵은 변 = 앞, 화살표 = 보는 방향)',
            'centre': '베이스 중심 = 정지 위치 (태그에서 0.55 m 뒤)',
            'lens': 'front_cam 렌즈 (앞 범퍼에서 0.10 m 앞, 태그 바로 위)',
            'arm': '암 베이스 (로봇 오른쪽으로 0.10 m, 설계값)'}
    items = [('sq', L.C_NEW, '새 배치의 태그 (스캔 40개, 통로 6개, 출구 506 / 508)'),
             ('sq', L.C_SAME, '그대로인 태그 (도크 500, 입구 501 ~ 504, B / D 출구 505 / 507)'),
             ('dot', L.C_NEW, '각 스캔 태그에 섰을 때 암 베이스 (설계값)')]
    items += [(k, None, v) for k, v in keys.items()]
    items += [('band', None, '상판 이음선과 ±150 mm'), ('dash', None, '확인 전 이음선 (도면에서 계산)'),
              ('plus', None, '회전하는 자리 (베이스 중심)'), ('ring', L.C_WARN, '예측 이음선에서 60 mm, 실측 필요 (501)')]
    notes = ['원점 = 정반 1 중심, 축척 그대로. 로봇은 구역마다 한 곳씩 임의로 고른 태그 %s 에 섰을 때의 모습이다.'
             % ' · '.join(str(i) for i in picked),
             '모두 설계값: 태그는 설계 위치, 로봇은 그 태그 0.55 m 뒤에 레인과 나란히 선 것으로 그렸다 (실제 도착은 ±2 mm, ±0.2° 안).',
             '회전 중심이 차체 한가운데라고 보고 그렸다 (실측한 값이 아님). 태그 판 113 mm 각, 실선 이음선은 사진에서 확인한 것.']
    seen, orig = [], L.text

    def rec(dd, xy, s, f, fill=L.INK, anchor='lm'):
        seen.append((xy, s))
        return orig(dd, xy, s, f, fill, anchor)
    L.text = rec
    try:
        L.legend(d, title, sub, items, notes)
    finally:
        L.text = orig
    s = 13 * SS
    for (x, y), label in seen:
        kind = next((k for k, v in keys.items() if v == label), None)
        if kind is None:
            continue
        a, cx = x - 10 * SS - 2 * s, x - 10 * SS - s                     # the empty slot left of the label
        if kind == 'robot':
            d.rectangle([a, y - 9 * SS, a + 2 * s, y + 9 * SS], fill=L.tint(C_ROBOT, 0.82), outline=C_ROBOT, width=2 * SS)
            d.line([(a + 2 * s, y - 9 * SS), (a + 2 * s, y + 9 * SS)], fill=C_ROBOT, width=6 * SS)
        elif kind == 'centre':
            r = 10 * SS
            d.ellipse([cx - r, y - r, cx + r, y + r], fill=L.SURF, outline=C_ROBOT, width=3 * SS)
            d.line([(cx - r, y), (cx + r, y)], fill=C_ROBOT, width=3 * SS)
            d.line([(cx, y - r), (cx, y + r)], fill=C_ROBOT, width=3 * SS)
        elif kind == 'lens':
            d.ellipse([cx - s, y - s, cx + s, y + s], outline=C_ROBOT, width=4 * SS)
            d.rectangle([cx - 6 * SS, y - 6 * SS, cx + 6 * SS, y + 6 * SS], fill=L.C_NEW)
        elif kind == 'arm':
            r = 11 * SS
            d.ellipse([cx - r, y - r, cx + r, y + r], outline=C_ROBOT, width=4 * SS)
            d.ellipse([cx - 5 * SS, y - 5 * SS, cx + 5 * SS, y + 5 * SS], fill=L.C_NEW)
    return max(xy[1] for xy, _ in seen)


def main():
    picked = [int(a) for a in sys.argv[1:]] or PICK
    cur, _ = L.load_current()
    new = L.new_layout(cur)
    gs = check(picked, new)
    title = '새 태그 배치 위에 그린 로봇 위치 (구역마다 한 곳, 다섯 곳)'
    sub = '새 배치(확정 D-10 ~ D-12, 아직 적용 전)는 08_layout_new.png 와 같다. 초록 = 태그 %s 에 정지한 로봇.' \
          % ', '.join(str(i) for i in picked)
    # the legend is taller than the layout figure's: measure it first, then set the top margin
    bottom = legend(ImageDraw.Draw(Image.new('RGB', (L.W, 2000 * SS))), title, sub, picked)
    L.MT = int(bottom + 46 * SS)
    H = L.MT + int((L.Y1 - L.Y0) * L.PPM) + L.MB
    img = Image.new('RGB', (L.W, H), L.SURF)
    layout(ImageDraw.Draw(img), new)
    img = robot_fill(img, gs)
    d = ImageDraw.Draw(img)
    for i in picked:
        robot_lines(d, new[i], gs[i])
    for i in picked:
        robot_label(d, new[i], gs[i])
    legend(d, title, sub, picked)
    img = img.resize((L.W // SS, H // SS), Image.LANCZOS)
    img.save(os.path.join(HERE, OUT), optimize=True)
    print('wrote %s  (%d x %d px, %d px per metre)' % (OUT, img.size[0], img.size[1], L.PPM // SS))
    for i in picked:
        t, g = new[i], gs[i]
        x0, y0, x1, y1 = bbox(g)
        print('  zone %s tag %d at (%.3f, %.3f): centre (%.3f, %.3f) heading %+.0f deg, outline x %.3f..%.3f y %.3f..%.3f,'
              ' lens (%.3f, %.3f), arm base (%.3f, %.3f)'
              % (t['zone'], i, t['x'], t['y'], g['c'][0], g['c'][1], g['h'], x0, x1, y0, y1,
                 g['lens'][0], g['lens'][1], g['arm'][0], g['arm'][1]))


if __name__ == '__main__':
    main()

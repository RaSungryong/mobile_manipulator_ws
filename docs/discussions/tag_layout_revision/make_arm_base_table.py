#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Arm base pose at every scan stop of the DECIDED tag layout (D-10), in the world frame.

Writes next to this file:
  09_arm_base_new_layout.csv   one row per scan stop (tags 100-139)
  09_arm_base_new_layout.png   the layout with the arm base positions and their coordinates

World frame: origin = centre of plate 1's TOP FACE, +x east, +y north, +z up, millimetres.
Arm base    : the FR10v6 URDF base_link origin and axes, lift at 0.
Pose        : p_world = Rz(yaw) . p_arm + (x, y, z)     (roll = pitch = 0 by design)

These are DESIGN values: the tag on its design position, the base stopped exactly 0.55 m behind
it, square to the lane, the floor 80 mm below the plate top.  Two mounts are given:
  design mount   T_ab2mb design  (arm base 100 mm to the robot's right, yaw 180)   -> x_mm ...
  applied mount  T_ab2mb of config/tf/tf_chain.yaml (calibrated x, y, yaw)         -> x_cal_mm ...
The values to plan with after the re-lay come from the plate calibration
(docs/plate<N>_calib_arm_base_poses.csv), not from this table.

Needs PyYAML, numpy, Pillow (no ROS).  Run:  python3 make_arm_base_table.py
"""
import csv, math, os, sys
import numpy as np
from PIL import Image, ImageDraw

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
if not hasattr(ImageDraw.ImageDraw, 'textsize'):          # Pillow >= 10: make_layout_figures uses textsize
    def _textsize(self, s, font=None):
        b = self.textbbox((0, 0), s, font=font)
        return b[2], b[3]
    ImageDraw.ImageDraw.textsize = _textsize
import make_layout_figures as L                           # noqa: E402  (layout constants + drawing)

sys.path.insert(0, os.path.join(L.WS, 'src', 'apriltag_nav', 'src'))
from apriltag_nav import tf_chain                         # noqa: E402  (pure numpy)

ARM_Z_FLOOR = 652.0          # arm base above the floor, lift at 0
PLATE_TOP = 80.0             # plate top above the floor (design; measured 64-66 at tags 104-106)
T_DESIGN = np.array([[-1.0, 0.0, 0.0, 0.0], [0.0, -1.0, 0.0, -100.0], [0.0, 0.0, 1.0, ARM_Z_FLOOR],
                     [0.0, 0.0, 0.0, 1.0]])               # arm base in the mobile base frame, mm


def applied_mount():
    T = np.linalg.inv(tf_chain.load_transform('T_ab2mb'))
    T[:3, 3] *= 1000.0
    return T


def wrap(a):
    return (a + 180.0) % 360.0 - 180.0


def arm_base_world(sx, sy, heading_deg, T_mb_ab):
    """Stop pose (m, deg) + arm base in mb (mm) -> x, y, z (mm, plate-top datum), yaw (deg)."""
    h = math.radians(heading_deg)
    c, s = math.cos(h), math.sin(h)
    ax, ay = T_mb_ab[0, 3], T_mb_ab[1, 3]
    yaw_m = math.degrees(math.atan2(T_mb_ab[1, 0], T_mb_ab[0, 0]))
    return (sx * 1000.0 + c * ax - s * ay, sy * 1000.0 + s * ax + c * ay,
            T_mb_ab[2, 3] - PLATE_TOP, wrap(heading_deg + yaw_m))


def rows(tags):
    T_cal = applied_mount()
    out = []
    for i in sorted(tags):
        t = tags[i]
        if t['type'] != 'WORK':
            continue
        sx, sy, h = L.stop_of(t)
        plate = 1 if t['zone'] in 'BC' else 2
        x, y, z, yaw = arm_base_world(sx, sy, h, T_DESIGN)
        xc, yc, _, yawc = arm_base_world(sx, sy, h, T_cal)
        out.append(dict(tag=i, zone=t['zone'], plate=plate, tx=t['x'] * 1000, ty=t['y'] * 1000,
                        sx=sx * 1000, sy=sy * 1000, h=h, x=x, y=y, z=z, yaw=yaw, xc=xc, yc=yc, yawc=yawc,
                        xp=x - L.PLATES[plate] * 1000, cross=t.get('cross', '')))
    return out


def write_csv(rs):
    cols = ['tag_id', 'zone', 'plate', 'x_mm', 'y_mm', 'z_mm', 'yaw_deg', 'roll_deg', 'pitch_deg',
            'x_cal_mm', 'y_cal_mm', 'yaw_cal_deg', 'x_in_own_plate_mm',
            'base_stop_x_mm', 'base_stop_y_mm', 'base_heading_deg', 'tag_x_mm', 'tag_y_mm']
    head = ['# arm base (FR10v6 base_link, lift 0) at each scan stop of the tag layout decided 2026-12-15 (D-10)',
            '# frame: origin = centre of plate 1 TOP FACE; +x east, +y north, +z up; mm, deg',
            '# pose: p_world = Rz(yaw) * p_arm + (x, y, z); roll = pitch = 0',
            '# x_mm .. yaw_deg         : DESIGN mount (arm base 100 mm to the robot right, yaw 180)',
            '# x_cal_mm .. yaw_cal_deg : mount applied on the robot today (tf_chain.yaml T_ab2mb); z is the same',
            '# x_in_own_plate_mm       : x_mm seen from the centre of the stop own plate (plate 2 centre = +3900)',
            '# DESIGN values (tag on its design position, base 0.55 m behind it and square, plate top 80 mm above',
            '# the floor). Measured values come from the plate calibration after the tags are re-laid.',
            '# made by make_arm_base_table.py']
    with open(os.path.join(HERE, '09_arm_base_new_layout.csv'), 'w', newline='', encoding='utf-8') as f:
        f.write('\n'.join(head) + '\n')
        w = csv.writer(f)
        w.writerow(cols)
        for r in rs:
            w.writerow([r['tag'], r['zone'], r['plate'], '%.1f' % r['x'], '%.1f' % r['y'], '%.1f' % r['z'],
                        '%.3f' % r['yaw'], '0.000', '0.000', '%.1f' % r['xc'], '%.1f' % r['yc'],
                        '%.3f' % r['yawc'], '%.1f' % r['xp'], '%.1f' % r['sx'], '%.1f' % r['sy'],
                        '%.0f' % r['h'], '%.1f' % r['tx'], '%.1f' % r['ty']])


def figure(tags, rs):
    SS = L.SS
    img = Image.new('RGB', (L.W, L.H), L.SURF)
    d = ImageDraw.Draw(img)
    L.floor(d)
    by = {r['tag']: r for r in rs}
    f_id, f_xy, f_small = L.font(19, True), L.font(18), L.font(17)
    # world origin and axes
    (ox, oy), a = L.P(0, 0), 0.22 * L.PPM
    d.line([(ox, oy), (ox + a, oy)], fill=L.C_CRIT, width=3 * SS)
    d.line([(ox, oy), (ox, oy - a)], fill=L.C_CRIT, width=3 * SS)
    d.polygon([(ox + a, oy - 6 * SS), (ox + a + 14 * SS, oy), (ox + a, oy + 6 * SS)], fill=L.C_CRIT)
    d.polygon([(ox - 6 * SS, oy - a), (ox, oy - a - 14 * SS), (ox + 6 * SS, oy - a)], fill=L.C_CRIT)
    d.ellipse([ox - 6 * SS, oy - 6 * SS, ox + 6 * SS, oy + 6 * SS], fill=L.C_CRIT)
    L.text(d, (ox + a + 20 * SS, oy), 'x', f_small, L.C_CRIT, 'lm')
    L.text(d, (ox + 10 * SS, oy - a - 4 * SS), 'y', f_small, L.C_CRIT, 'lm')
    L.text(d, (ox + 10 * SS, oy + 20 * SS), '원점 (0, 0)', f_small, L.C_CRIT, 'lm')
    for i in sorted(tags):
        t = tags[i]
        if t['type'] == 'WORK':
            r = by[i]
            d.line([L.P(t['x'], t['y']), L.P(r['x'] / 1000, r['y'] / 1000)], fill=L.tint(L.C_NEW), width=2 * SS)
    for i in sorted(tags):
        t = tags[i]
        if t['type'] == 'WORK':
            L.tag_mark(d, t, L.tint(L.C_NEW, 0.35), True)
        else:
            L.tag_mark(d, t, L.C_SAME, True)
            L.tag_label(d, t, f_small, L.INK2)
    for r in rs:
        (px, py), k = L.P(r['x'] / 1000, r['y'] / 1000), 9 * SS
        d.ellipse([px - k - 2 * SS, py - k - 2 * SS, px + k + 2 * SS, py + k + 2 * SS], fill=L.SURF)
        d.ellipse([px - k, py - k, px + k, py + k], fill=L.INK)
        east = r['zone'] in 'BD'                              # the plate is to the east: label on the plate
        g = 16 * SS
        if east:
            w = L.text(d, (px + g, py), str(r['tag']), f_id, L.INK, 'lm')
            L.text(d, (px + g + w + 8 * SS, py), '(%+.0f, %+.0f)' % (r['x'], r['y']), f_xy, L.INK, 'lm')
        else:
            s = '(%+.0f, %+.0f)' % (r['x'], r['y'])
            w = d.textsize(s, font=f_xy)[0]
            L.text(d, (px - g, py), s, f_xy, L.INK, 'rm')
            L.text(d, (px - g - w - 8 * SS, py), str(r['tag']), f_id, L.INK, 'rm')
    items = [('dot', L.INK, '암 베이스 (base_link 원점): 번호 = 정지 태그, 괄호 = 월드 (x, y) mm'),
             ('sq', L.tint(L.C_NEW, 0.35), '그 정지 위치의 주행 태그 (가는 선으로 이음)'),
             ('sq', L.C_SAME, '도크, 입구 / 출구, 통로 태그'),
             ('band', None, '상판 이음선과 ±150 mm'),
             ('plus', None, '회전하는 자리')]
    zc = ARM_Z_FLOOR - PLATE_TOP
    notes = ['월드 좌표계: 원점 = 정반 1 윗면 중심, +x 동, +y 북, +z 위. 암 베이스 z = %+.0f mm (바닥에서 %.0f, 정반 윗면은 바닥에서 %.0f), 리프트 0.'
             % (zc, ARM_Z_FLOOR, PLATE_TOP),
             '암 베이스 yaw: zone B / D −90°, zone C / E +90° (p_월드 = Rz(yaw)·p_암 + t). 설계값이다: 태그가 설계 위치, 베이스가 태그 0.55 m 뒤에 똑바로 섬.',
             '암 베이스 x: B −1610, C +1610, D +2280, E +5500. y = 정지 y (−2250 … +2250, 500 간격). 로봇에 적용 중인 마운트로 계산한 값은 CSV 의 x_cal / y_cal / yaw_cal 열.']
    L.legend(d, '새 태그 배치의 암 베이스 좌표 (정지 위치 40곳, 설계값)',
             '2026-12-15 확정 배치 (D-10). 공인시험 뒤 적용. 표: 09_arm_base_new_layout.csv', items, notes)
    img = img.resize((L.W // SS, L.H // SS), Image.LANCZOS)
    img.save(os.path.join(HERE, '09_arm_base_new_layout.png'), optimize=True)


def main():
    cur, _ = L.load_current()
    tags = L.new_layout(cur)
    rs = rows(tags)
    assert len(rs) == 40
    for r in rs:                                              # against the layout script's own design figure
        bx, by_ = L.arm_base_of(tags[r['tag']])
        assert abs(bx * 1000 - r['x']) < 1e-6 and abs(by_ * 1000 - r['y']) < 1e-6, r['tag']
        assert abs(abs(r['yaw']) - 90.0) < 1e-9
    write_csv(rs)
    figure(tags, rs)
    d = max(math.hypot(r['xc'] - r['x'], r['yc'] - r['y']) for r in rs)
    print('40 stops; design x per zone: ' + ', '.join(
        '%s %+.0f' % (z, next(r['x'] for r in rs if r['zone'] == z)) for z in 'BCDE'))
    print('applied mount vs design mount: up to %.1f mm in xy, yaw %+.3f deg' % (d, rs[0]['yawc'] - rs[0]['yaw']))


if __name__ == '__main__':
    main()

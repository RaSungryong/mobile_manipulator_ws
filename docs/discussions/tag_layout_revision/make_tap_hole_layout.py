#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Absolute positions of the M6 tap holes for fixing the floor tags (for a machining quotation).

Request (user, 2026-12-21): a drawing to send with a quotation inquiry for tapping the
drive-area top plates (8 mm), two M6 holes per tag, at the positions of the two holes of
the 3D-printed tag plate.

Inputs
  07_new_layout_tags.csv        the decided layout (D-10 ... D-12, D-18, D-19), 53 tags
  make_tap_hole_check.py        frame members under the plates, strip outlines (drawing values)

Hole positions: tag centre +- HOLE_MM in x and in y, NW + SE at lane tags and NE + SW at the ten corridor / entry tags (D-24)
(the same assumption as make_tap_hole_check.py; the real hole pitch of the printed tag
plate has NOT been given yet - change --hole-mm when it is).

Coordinates
  X, Y   world frame: origin = centre of plate 1's top face, +X east, +Y north (mm)
  a, b   on the steel itself: from the WEST edge / SOUTH end of the strip the hole is on
         (strip outlines are drawing values: x assumed +-15 mm, y tied to a measured seam)

Output: 12_tap_hole_layout.csv, 12_tap_hole_layout.pdf (2 pages), 12_tap_hole_layout.png (page 1)
Run:    python3 make_tap_hole_layout.py [--hole-mm 67.5] [--exclude 500,501]
"""
import argparse
import csv
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.patches import Rectangle

import make_tap_hole_check as chk

HERE = os.path.dirname(os.path.abspath(__file__))
FONT = '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
PLATE1 = (-1250.0, 1250.0, -2500.0, 2500.0)          # x0, x1, y0, y1
PLATE2 = (3900.0 - 1250.0, 3900.0 + 1250.0, -2500.0, 2500.0)
STRIP_NAME = {'B': '서측 띠', 'CD': '가운데 띠', 'E': '동측 띠', 'top': '상단 통로'}
PROVISIONAL = {400, 401, 402, 403, 404, 405, 500}    # x waits for the seam measurement (V-01, O-16)


def strip_origin(plate):
    """SW corner (world mm) of the strip a hole is on."""
    if plate == 'top':
        return chk.TOP_X[0], chk.TOP_Y[0]
    return chk.STRIPS[plate][0], chk.SIDE_Y[0]


def build(hole_mm, exclude):
    rects, _, _ = chk.load_members()
    tags = [t for t in csv.DictReader(open(chk.TAGS, encoding='utf-8')) if int(t['id']) not in exclude]
    rows, n = [], 0
    for t in tags:
        tid = int(t['id'])
        x, y = float(t['tag_x_m']) * 1000.0, float(t['tag_y_m']) * 1000.0
        plate = chk.on_plate(x, y)
        assert plate is not None, tid
        for name, sx, sy in chk.hole_corners(tid):
            n += 1
            hx, hy = x + sx * hole_mm, y + sy * hole_mm
            assert chk.on_plate(hx, hy) == plate, (tid, name)
            ox, oy = strip_origin(plate)
            c = chk.clearance(hx, hy, rects)
            note = []
            if c < 0:
                note.append('프레임 위, 막힌 탭')
            elif c < chk.NEAR_MM:
                note.append('프레임 %.0f mm' % c)
            if tid in PROVISIONAL:
                note.append('X 잠정')
            rows.append({'no': n, 'tag': tid, 'zone': t['zone'], 'strip': plate, 'hole': name,
                         'tag_x': x, 'tag_y': y, 'X': hx, 'Y': hy, 'a': hx - ox, 'b': hy - oy,
                         'frame_clear': round(c, 1), 'verdict': chk.verdict(c), 'note': ', '.join(note)})
    return rows, rects


def write_csv(rows, path):
    cols = ['no', 'tag_id', 'zone', 'strip', 'hole', 'X_mm', 'Y_mm', 'a_from_strip_west_edge_mm',
            'b_from_strip_south_end_mm', 'tag_centre_X_mm', 'tag_centre_Y_mm', 'frame_clear_mm', 'note']
    with open(path, 'w', newline='', encoding='utf-8-sig') as f:
        w = csv.writer(f)
        w.writerow(cols)
        for r in rows:
            w.writerow([r['no'], r['tag'], r['zone'], STRIP_NAME[r['strip']], r['hole'], '%.1f' % r['X'], '%.1f' % r['Y'],
                        '%.1f' % r['a'], '%.1f' % r['b'], '%.1f' % r['tag_x'], '%.1f' % r['tag_y'],
                        r['frame_clear'], r['note']])


def page_plan(rows, rects, hole_mm, fp):
    fig = plt.figure(figsize=(16.54, 11.69))             # A3 landscape
    ax = fig.add_axes([0.05, 0.05, 0.69, 0.86])
    col = {'ok': 'black', 'near': '#e08000', 'HIT': '#d00000'}
    # plates and strips
    for (x0, x1, y0, y1), name in ((PLATE1, '정반 1'), (PLATE2, '정반 2')):
        ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fc='#efefef', ec='#999999', lw=0.8))
        ax.text((x0 + x1) / 2, (y0 + y1) / 2 - 1500, name, ha='center', va='center', fontproperties=fp, fontsize=13, color='#888888')
    for x0, x1, y0, y1, _ in rects:
        ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fc='#dde3ee', ec='none'))
    outlines = [(chk.TOP_X[0], chk.TOP_X[1], chk.TOP_Y[0], chk.TOP_Y[1], 'top')]
    outlines += [(x0, x1, chk.SIDE_Y[0], chk.SIDE_Y[1], k) for k, (x0, x1) in chk.STRIPS.items()]
    for x0, x1, y0, y1, k in outlines:
        ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fc='none', ec='#1f4e9c', lw=1.3))
        ax.plot([x0], [y0], marker='s', ms=7, color='#1f4e9c')
        if k == 'top':
            ax.text(x0 + 40, y1 + 40, '%s (%.0f × %.0f)   ■ = 띠 기준점 (a, b 의 원점: 서쪽 가장자리, 남쪽 끝)' % (
                STRIP_NAME[k], x1 - x0, y1 - y0), fontproperties=fp, fontsize=9, color='#1f4e9c', va='bottom')
        else:
            ax.text((x0 + x1) / 2, y0 - 60, '%s (%.0f × %.0f)' % (STRIP_NAME[k], x1 - x0, y1 - y0),
                    fontproperties=fp, fontsize=9, color='#1f4e9c', ha='center', va='top')
    # world origin
    ax.plot([0], [0], marker='+', ms=22, mew=1.6, color='#008000')
    ax.annotate('', xy=(500, 0), xytext=(0, 0), arrowprops=dict(arrowstyle='->', color='#008000', lw=1.4))
    ax.annotate('', xy=(0, 500), xytext=(0, 0), arrowprops=dict(arrowstyle='->', color='#008000', lw=1.4))
    ax.text(520, 0, '+X (동)', fontproperties=fp, fontsize=9, color='#008000', va='center')
    ax.text(0, 540, '+Y (북)', fontproperties=fp, fontsize=9, color='#008000', ha='center')
    ax.text(40, -110, '원점 (0, 0)\n정반 1 상면 중심', fontproperties=fp, fontsize=8.5, color='#008000', va='top')
    # tags and holes
    seen = set()
    for r in rows:
        x, y = r['tag_x'], r['tag_y']
        if r['tag'] not in seen:
            seen.add(r['tag'])
            ax.add_patch(Rectangle((x - chk.TAG_PLATE / 2, y - chk.TAG_PLATE / 2), chk.TAG_PLATE, chk.TAG_PLATE,
                                   fc='white', ec='#555555', lw=0.6, zorder=3))
            ax.add_patch(Rectangle((x - chk.TAG_BLACK / 2, y - chk.TAG_BLACK / 2), chk.TAG_BLACK, chk.TAG_BLACK,
                                   fc='#bbbbbb', ec='none', zorder=3))
            top = r['strip'] == 'top'
            if top and r['zone'] in ('A', 'DOCK'):
                # the dock tag 500 and the entry tag 501 are 202 mm apart: one label above, one below
                up = True
                ax.text(x, y + (95 if up else -95), '%d' % r['tag'], fontsize=7.5, ha='center',
                        va='bottom' if up else 'top', zorder=5)
            else:
                west = r['zone'] in ('C', 'E')            # label on the side away from the plate
                ax.text(x + (-95 if west else 95), y, '%d' % r['tag'], fontsize=7.5, va='center',
                        ha='right' if west else 'left', zorder=5)
        ax.plot([r['X']], [r['Y']], marker='o', ms=3.2, color=col[r['verdict']], zorder=6)
    ax.set_xlim(chk.TOP_X[0] - 250, chk.TOP_X[1] + 250)
    ax.set_ylim(chk.SIDE_Y[0] - 300, chk.TOP_Y[1] + 300)
    ax.set_aspect('equal')
    ax.set_xlabel('X [mm]', fontsize=9)
    ax.set_ylabel('Y [mm]', fontsize=9)
    ax.tick_params(labelsize=8)
    ax.grid(True, color='#e6e6e6', lw=0.4)
    ax.set_axisbelow(True)

    n_tag = len(seen)
    fig.text(0.035, 0.955, '주행영역 상판(8T) AprilTag 고정용 M6 탭 구멍 절대위치 배치도',
             fontproperties=fp, fontsize=17, weight='bold')
    fig.text(0.035, 0.928, '태그 %d개 × 구멍 2개 = %d개   |   좌표 원점: 정반 1 상면 중심, +X 동 / +Y 북, 단위 mm   |   구멍별 좌표는 2쪽 표'
             % (n_tag, len(rows)), fontproperties=fp, fontsize=10)

    # detail: one tag
    dx = fig.add_axes([0.765, 0.56, 0.21, 0.30])
    P, B, h = chk.TAG_PLATE, chk.TAG_BLACK, hole_mm
    dx.add_patch(Rectangle((-P / 2, -P / 2), P, P, fc='white', ec='black', lw=1.0))
    dx.add_patch(Rectangle((-B / 2, -B / 2), B, B, fc='#bbbbbb', ec='none'))
    dx.text(0, -22, 'AprilTag\n(검은 사각 %.0f)' % B, fontproperties=fp, fontsize=8, ha='center', va='center')
    for sx, sy, lab in ((-1, 1, '①'), (1, -1, '②')):
        dx.plot([sx * h], [sy * h], marker='o', ms=6, color='black')
        dx.text(sx * h - sx * 13, sy * h, lab, fontproperties=fp, fontsize=10, ha='center', va='center')
    for sx, sy, lab in ((1, 1, '①'), (-1, -1, '②')):
        dx.plot([sx * h], [sy * h], marker='o', ms=6, mfc='white', mec='black')
        dx.text(sx * h - sx * 13, sy * h, lab, fontproperties=fp, fontsize=10, ha='center', va='center', color='#666666')
    dx.plot([0], [0], marker='+', ms=12, color='#008000')
    yb = -P / 2 - 16
    dx.annotate('', xy=(h, yb), xytext=(-h, yb), arrowprops=dict(arrowstyle='<->', lw=0.8))
    dx.text(0, yb - 5, '%.0f' % (2 * h), fontsize=9, ha='center', va='top')
    xb = P / 2 + 16
    dx.annotate('', xy=(xb, h), xytext=(xb, -h), arrowprops=dict(arrowstyle='<->', lw=0.8))
    dx.text(xb + 4, 0, '%.0f' % (2 * h), fontsize=9, ha='left', va='center')
    dx.annotate('', xy=(P / 2, P / 2 + 14), xytext=(-P / 2, P / 2 + 14), arrowprops=dict(arrowstyle='<->', lw=0.8))
    dx.text(0, P / 2 + 17, '태그 판 %.0f' % P, fontproperties=fp, fontsize=8.5, ha='center', va='bottom')
    dx.text(-93, -124, '↑ 북 (+Y).  ● 레인 태그 (북서 + 남동)\n○ 통로·입구 태그 400~405, 500~503 (북동 + 남서)', fontproperties=fp, fontsize=8, ha='left', va='top')
    dx.set_xlim(-95, 100)
    dx.set_ylim(-150, 95)
    dx.set_aspect('equal')
    dx.axis('off')
    fig.text(0.765, 0.875, '태그 1개의 구멍 배치 (상세)', fontproperties=fp, fontsize=11, weight='bold')

    n_hit = sum(1 for r in rows if r['verdict'] == 'HIT')
    n_near = sum(1 for r in rows if r['verdict'] == 'near')
    diag = (2 * (2 * h) ** 2) ** 0.5
    notes = [
        '■ 가공 사양',
        '  · 모재: S41C 철판 8T, 인산염 코팅',
        '  · M6 탭 %d개 (태그 %d개 × 2)' % (len(rows), n_tag),
        '    관통 %d개 (검정, 주황) / 막힌 탭 %d개 (빨강)' % (len(rows) - n_hit, n_hit),
        '    막힌 탭: 유효 나사 4 mm 이상, 하공 6 mm 이하',
        '  · 레인 태그: ① (−%.1f, +%.1f), ② (+%.1f, −%.1f)' % (h, h, h, h),
        '    통로·입구 태그 (400~405, 500~503):',
        '    ① (+%.1f, +%.1f), ② (−%.1f, −%.1f)  [태그 중심 기준]' % (h, h, h, h),
        '    두 구멍 사이 거리(대각) %.1f mm' % diag,
        '',
        '■ 범례',
        '  ● 검정: 탭 구멍 (관통)',
        '  ● 빨강: 프레임 부재 위, 막힌 탭 (%d개)' % n_hit,
        '  ● 주황: 프레임에서 15 mm 이내, 관통 (%d개)' % n_near,
        '  연한 파랑 띠: 상판 밑 프레임 (□60×60×3.2 파이프)',
        '  파란 테두리: 주행영역 상판 띠 외곽',
        '',
        '■ 유의 사항',
        '  · 구멍 간격 가로 %.0f, 세로 %.0f mm (확정).' % (2 * h, 2 * h),
        '    태그 판 구멍은 지름 6.6 mm 관통.',
        '  · 띠 외곽과 프레임 위치는 설계 도면 값이며',
        '    현장 실측 전 (X 방향 ±15 mm 정도).',
        '  · 태그 400 ~ 405, 500 의 X 는 잠정값',
        '    (상단 통로 이음선 실측 후 확정).',
        '  · 2쪽 표의 a, b = 구멍이 있는 띠의 서쪽 가장자리,',
        '    남쪽 끝(■)에서 잰 거리.',
    ]
    fig.text(0.765, 0.515, '\n'.join(notes), fontproperties=fp, fontsize=9, va='top', linespacing=1.45)
    fig.text(0.975, 0.02, '12_tap_hole_layout  ·  1 / 2', fontsize=7, ha='right', color='#777777')
    return fig


def page_table(rows, fp):
    fig = plt.figure(figsize=(16.54, 11.69))
    fig.text(0.035, 0.955, 'M6 탭 구멍 좌표표 (단위 mm)', fontproperties=fp, fontsize=15, weight='bold')
    fig.text(0.035, 0.932, 'X, Y: 정반 1 상면 중심 기준 (+X 동, +Y 북).   a, b: 구멍이 있는 상판 띠의 서쪽 가장자리 / 남쪽 끝에서 잰 거리.   '
                           '구멍 ① = 북쪽 구멍, ② = 남쪽 구멍 (레인 태그 북서 + 남동, 통로·입구 태그 400~405 / 500~503 북동 + 남서).', fontproperties=fp, fontsize=9)
    ncol = 3
    per = (len(rows) + ncol - 1) // ncol
    per += per % 2                                        # keep the two holes of a tag in one column
    heads = ('No', '태그', '구멍', '띠', 'X', 'Y', 'a', 'b', '비고')
    offs = (0.000, 0.020, 0.040, 0.054, 0.125, 0.158, 0.188, 0.220, 0.228)
    align = ('right', 'right', 'center', 'left', 'right', 'right', 'right', 'right', 'left')
    top, step = 0.905, 0.868 / (per + 1)
    for c in range(ncol):
        x0 = 0.045 + c * 0.318
        for o, hd, al in zip(offs, heads, align):
            fig.text(x0 + o, top, hd, fontproperties=fp, fontsize=8, weight='bold', ha=al, va='center')
        fig.add_artist(plt.Line2D([x0 - 0.012, x0 + 0.300], [top - step * 0.5] * 2, color='black', lw=0.6))
        for i, r in enumerate(rows[c * per:(c + 1) * per]):
            y = top - step * (i + 1)
            if (i // 2) % 2 == 0:
                fig.add_artist(Rectangle((x0 - 0.012, y - step / 2), 0.312, step, fc='#f3f5f8', ec='none', zorder=0))
            cells = ('%d' % r['no'], '%d' % r['tag'], '①' if r['hole'] in ('NW', 'NE') else '②', STRIP_NAME[r['strip']],
                     '%.0f' % r['X'], '%.0f' % r['Y'], '%.0f' % r['a'], '%.0f' % r['b'], r['note'])
            colr = '#d00000' if r['verdict'] == 'HIT' else ('#b06000' if r['verdict'] == 'near' else 'black')
            for o, s, al in zip(offs, cells, align):
                fig.text(x0 + o, y, s, fontproperties=fp, fontsize=7.2, ha=al, va='center',
                         color=colr if o == offs[-1] else 'black')
    fig.text(0.975, 0.02, '12_tap_hole_layout  ·  2 / 2', fontsize=7, ha='right', color='#777777')
    return fig


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--hole-mm', type=float, default=67.5, help='hole offset from the tag centre in x and in y')
    ap.add_argument('--exclude', default='', help='comma-separated tag ids to leave out')
    args = ap.parse_args()
    exclude = {int(s) for s in args.exclude.split(',') if s.strip()}
    rows, rects = build(args.hole_mm, exclude)
    fp = font_manager.FontProperties(fname=FONT)

    out = os.path.join(HERE, '12_tap_hole_layout')
    write_csv(rows, out + '.csv')
    f1, f2 = page_plan(rows, rects, args.hole_mm, fp), page_table(rows, fp)
    with PdfPages(out + '.pdf') as pdf:
        pdf.savefig(f1)
        pdf.savefig(f2)
    f1.savefig(out + '.png', dpi=150)
    n_tag = len({r['tag'] for r in rows})
    print('%d tags, %d holes; over a frame member %d, within %.0f mm %d' % (
        n_tag, len(rows), sum(r['verdict'] == 'HIT' for r in rows), chk.NEAR_MM, sum(r['verdict'] == 'near' for r in rows)))
    print('wrote', out + '.csv / .pdf / .png')


if __name__ == '__main__':
    main()

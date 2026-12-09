#!/usr/bin/env python3
"""Draw the nominal measurement plan (06_measurement_plan_kr.md) as a layout figure.

    python3 plot_measurement_plan.py        # writes 06_plan_layout.png
"""
import math
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import Circle, Rectangle, Wedge

import make_measurement_plan as mp

HERE = os.path.dirname(os.path.abspath(__file__))
import glob
for path in glob.glob('/usr/share/fonts/**/NotoSansCJK-Regular.ttc', recursive=True) + \
        glob.glob('/usr/share/fonts/**/NanumGothic.ttf', recursive=True):
    font_manager.fontManager.addfont(path)
    plt.rcParams['font.family'] = font_manager.FontProperties(fname=path).get_name()
    break
plt.rcParams['axes.unicode_minus'] = False

GROOVE, LAND, SURF, YAW, YFEAT, EDGE, ARM = '#9aa7b5', '#eceff2', '#1b7f4b', '#d1495b', '#2b6cb0', '#b7791f', '#333333'


def draw_plate(ax, tags=False):     # cross tags are removed for the calibration (D-25)
    ax.add_patch(Rectangle((-1250, -2500), 2500, 5000, fc=LAND, ec='k', lw=1.0, zorder=0))
    for x in mp.NS_GROOVES:
        ax.add_patch(Rectangle((x - 15, -2500), 30, 5000, fc=GROOVE, ec='none', zorder=1))
    for y in mp.EW_GROOVES:
        ax.add_patch(Rectangle((-1250, y - 15), 2500, 30, fc=GROOVE, ec='none', zorder=1))
    for cx, cy in mp.RECESS:
        ax.add_patch(Circle((cx, cy), 70, fc=GROOVE, ec='none', zorder=1))
    for sx in (-1, 1):
        for sy in (-1, 1):
            ax.add_patch(Rectangle((sx * 1250 - (185 if sx > 0 else 0), sy * 2500 - (235 if sy > 0 else 0)),
                                   185, 235, fc='white', ec='k', lw=0.6, zorder=2))
    if tags:
        for x in (-600, 600):
            for y in mp.EW_GROOVES:
                ax.add_patch(Rectangle((x - 60, y - 60), 120, 120, fc='white', ec='k', lw=0.8, zorder=3))


def stop_items(sy, side):
    """side = -1 (zone B, robot on the west) or +1 (zone C)."""
    X = lambda xa: side * xa
    y1, y2 = mp.yaw_crossings(sy)
    yaw = [((X(650), y), (X(550), y)) for y in (y1, y2)]
    feats = []
    for kind, yv, u in mp.y_feature(sy):
        xa = mp.ARM_FROM_PLATE_CENTRE - u
        if kind == 'groove':
            feats.append((kind, (X(xa), yv - 50), (X(xa), yv + 50)))
        else:
            s = math.copysign(1, yv)
            feats.append((kind, (X(xa), yv - s * 50), (X(xa), yv + s * 30)))
    pts = [(X(p['xa']), p['y']) for p in mp.surface_points(sy)]
    return yaw, feats, pts


def draw_stop(ax, sy, side, lw=2.5, ms=4, label=False):
    yaw, feats, pts = stop_items(sy, side)
    ax.plot([p[0] for p in pts], [p[1] for p in pts], 'o', color=SURF, ms=ms, zorder=5)
    for a, b in yaw:
        ax.plot([a[0], b[0]], [a[1], b[1]], color=YAW, lw=lw, solid_capstyle='butt', zorder=6)
    for kind, a, b in feats:
        ax.plot([a[0], b[0]], [a[1], b[1]], color=YFEAT if kind == 'groove' else EDGE, lw=lw,
                solid_capstyle='butt', zorder=6)
    ax.plot(side * mp.ARM_FROM_PLATE_CENTRE, sy, 's', color=ARM, ms=ms + 2, zorder=6)
    return yaw, feats, pts


def detail(ax, sy, tag_b, tag_c, title):
    side = -1
    draw_plate(ax)
    clip = Rectangle((-1250, -2500), 2500, 5000, transform=ax.transData)
    ax_x = side * mp.ARM_FROM_PLATE_CENTRE
    # reachable band of the TIP: flange annulus shifted 252 mm into the plate
    cx = ax_x + mp.TIP_AHEAD
    w = ax.add_patch(Wedge((cx, sy), 1150, -90, 90, width=500, fc='#ffd166', ec='none', alpha=0.28, zorder=2))
    w.set_clip_path(clip)
    for r in mp.REACHES:
        ax.add_patch(Wedge((cx, sy), r, -60, 60, width=0.1, fc='none', ec='#c9a227', lw=0.7, ls=':', zorder=3))
        ax.text(cx + r * math.cos(math.radians(58)), sy + r * math.sin(math.radians(58)) + 15, '%.2f' % (r / 1000),
                fontsize=6.5, color='#8a6d12', ha='center')
    yaw, feats, pts = draw_stop(ax, sy, side, lw=4, ms=6)
    for i, (x, y) in enumerate(pts, 1):
        ax.text(x + 18, y + 12, str(i), fontsize=6.5, color=SURF, zorder=7)
    for k, (a, b) in enumerate(yaw):
        ax.annotate('yaw 가로지르기 %d\ny = %+.0f' % (k + 1, a[1]), xy=(-600, a[1]), xytext=(-330, a[1] + (90 if (k or sy < -2000) else -90)),
                    fontsize=7, color=YAW, va='center', arrowprops=dict(arrowstyle='-', color=YAW, lw=0.6), zorder=8)
    for kind, a, b in feats:
        ym = (a[1] + b[1]) / 2
        txt = ('동서 홈 y = %+.0f' % ym) if kind == 'groove' else '짧은 변 가장자리'
        ax.annotate(txt, xy=(a[0], ym), xytext=(a[0] + 150, ym - 110) if kind == 'groove' else (a[0] + 200, -2590), fontsize=7,
                    color=YFEAT if kind == 'groove' else EDGE,
                    arrowprops=dict(arrowstyle='-', color=YFEAT if kind == 'groove' else EDGE, lw=0.6), zorder=8)
    ax.annotate('암 베이스', xy=(ax_x, sy), xytext=(ax_x - 30, sy - 170), fontsize=7.5, ha='center')
    ax.plot([-1710, -1710], [sy - 1300, sy + 1300], color='#2f855a', ls='--', lw=0.8)
    ax.text(-1730, sy + 560, '주행 레인', fontsize=7, color='#2f855a', rotation=90, ha='right', va='center')
    ax.set_xlim(-1900, 50)
    lo = max(sy - 1150, -2650)
    ax.set_ylim(lo, lo + 2300) if sy < -1500 else ax.set_ylim(sy - 1150, sy + 1150)
    yd = sy + 330
    ax.annotate('', xy=(-1250, yd), xytext=(ax_x, yd), arrowprops=dict(arrowstyle='<->', lw=0.7))
    ax.text((ax_x - 1250) / 2, yd + 25, '360', fontsize=6.5, ha='center')
    ax.set_aspect('equal')
    ax.set_title(title, fontsize=9.5, loc='left')
    ax.set_xlabel('월드 x [mm]', fontsize=8)
    ax.tick_params(labelsize=7)


def main():
    fig = plt.figure(figsize=(17, 8.2))
    gs = fig.add_gridspec(1, 3, width_ratios=[1.0, 1.05, 1.05], wspace=0.16)
    ax = fig.add_subplot(gs[0])
    draw_plate(ax)
    for i, sy in enumerate(mp.STOPS):
        for side, tag in ((-1, mp.TAGS_B[i]), (1, mp.TAGS_C[i])):
            draw_stop(ax, sy, side, lw=2.2, ms=2.2)
            ax.text(side * 1790, sy, str(tag), fontsize=7, ha='right' if side < 0 else 'left', va='center')
    for side, name in ((-1, 'B 구역'), (1, 'C 구역')):
        ax.plot([side * 1710] * 2, [-2600, 2600], color='#2f855a', ls='--', lw=0.8, zorder=1)
        ax.text(side * 1710, 2680, name + '\n레인', fontsize=8, ha='center', color='#2f855a')
    ax.annotate('북', xy=(0, 3080), xytext=(0, 2800), ha='center', fontsize=9, arrowprops=dict(arrowstyle='->'))
    ax.set_xlim(-2250, 2250)
    ax.set_ylim(-2850, 3150)
    ax.set_aspect('equal')
    ax.set_title('정반 1 전체: 26개 정지 위치의 측정 위치 (공칭)', fontsize=9.5, loc='left')
    ax.set_xlabel('월드 x [mm]', fontsize=8)
    ax.set_ylabel('월드 y [mm]', fontsize=8)
    ax.tick_params(labelsize=7)
    h = [plt.Line2D([], [], marker='s', ls='', color=ARM, label='암 베이스 (숫자는 태그)'),
         plt.Line2D([], [], marker='o', ls='', color=SURF, label='면 측정점 (z, roll, pitch, 높이 지도)'),
         plt.Line2D([], [], color=YAW, lw=3, label='남북 홈 가로지르기 2곳 (yaw, 가로 위치)'),
         plt.Line2D([], [], color=YFEAT, lw=3, label='동서 홈 가로지르기 (레인 방향 위치)'),
         plt.Line2D([], [], color=EDGE, lw=3, label='짧은 변 가장자리 (양 끝과 그 옆 정지 위치)'),
         Rectangle((0, 0), 1, 1, fc='#ffd166', alpha=0.4, ec='none', label='팁이 닿는 범위 (플랜지 리치 0.65~1.15 m)')]
    ax.legend(handles=h, loc='upper center', bbox_to_anchor=(0.5, -0.06), fontsize=7.5, ncol=1, frameon=False)
    detail(fig.add_subplot(gs[1]), 0.0, 106, 119, '가운데 정지 위치 예: 태그 106 (정지 y = 0), 16점')
    detail(fig.add_subplot(gs[2]), -2400.0, 100, 125, '끝 정지 위치 예: 태그 100 (정지 y = −2.4 m), 10점')
    fig.suptitle('정반 직접 측정 캘리브레이션: 태그별 측정 계획 레이아웃 (초안, 2026-12-08)   홈: 폭 30 / 깊이 20 mm',
                 fontsize=11, x=0.5, y=0.96)
    out = os.path.join(HERE, '06_plan_layout.png')
    fig.savefig(out, dpi=120, bbox_inches='tight')
    print(out)


if __name__ == '__main__':
    main()

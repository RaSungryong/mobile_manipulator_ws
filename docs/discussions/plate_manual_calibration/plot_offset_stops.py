#!/usr/bin/env python3
"""Layout of stops that are NOT in line with an E-W groove, with the laser direction drawn.

    python3 plot_offset_stops.py        # writes 06_plan_layout_offset_stops.png
"""
import os

import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

import make_measurement_plan as mp
import plot_measurement_plan as pm

HERE = os.path.dirname(os.path.abspath(__file__))
BEAM = '#7b2cbf'
ADV = 20.0 * 0.756          # beam advance over the 20 mm groove depth [mm]


def beams(ax, sy, side=-1, length=110):
    """Laser direction (ground projection) at every measurement of this stop: always arm +y."""
    yaw, feats, pts = pm.stop_items(sy, side)
    spots = list(pts) + [((a[0] + b[0]) / 2, (a[1] + b[1]) / 2) for a, b in yaw] \
        + [((a[0] + b[0]) / 2, (a[1] + b[1]) / 2) for _, a, b in feats]
    for x, y in spots:
        ax.annotate('', xy=(x - side * length, y), xytext=(x, y),
                    arrowprops=dict(arrowstyle='->', color=BEAM, lw=1.0), zorder=9)


def stop_panel(ax, sy, tag, note):
    pm.detail(ax, sy, tag, None, '태그 %d (정지 y = %+.1f m): %s' % (tag, sy / 1000, note))
    beams(ax, sy)
    ax.plot([-1610, -1250], [sy, sy], color='#999', lw=0.6, ls=':')


def zoom(ax, kind):
    ax.set_aspect('equal')
    ax.tick_params(labelsize=7)
    if kind == 'ew':        # groove along x at y = 0, crossed by moving in y at x = -450
        ax.add_patch(Rectangle((-520, -60), 160, 120, fc=pm.LAND, ec='none'))
        ax.add_patch(Rectangle((-520, -15), 160, 30, fc=pm.GROOVE, ec='none'))
        ax.plot([-450, -450], [-50, 50], color=pm.YFEAT, lw=2)
        for y in (-40, -28, -16, -8, 0, 8, 16, 28, 40):
            inside = abs(y) < 15
            ax.plot(-450, y, 'o', color=pm.YFEAT, ms=4)
            ax.annotate('', xy=(-450 + ADV, y), xytext=(-450, y),
                        arrowprops=dict(arrowstyle='->', color=BEAM if inside else '#bbb', lw=1.2))
        ax.text(-515, 38, '정반 면', fontsize=7)
        ax.text(-515, -3, '홈 (폭 30)', fontsize=7)
        ax.text(-430, 3, '빔이 홈을 따라 15 mm 나아가\n바닥에 닿음 → 범위 밖', fontsize=7, color=BEAM, va='center')
        ax.text(-448, -56, 'TCP 이동 방향 (y)', fontsize=7, color=pm.YFEAT)
        ax.set_xlim(-520, -360); ax.set_ylim(-60, 60)
        ax.set_title('확대: 동서 홈 가로지르기\n빔이 홈과 나란함 → 양쪽 모서리 모두 바로 끊김', fontsize=8.5, loc='left')
    else:                   # groove along y at x = -600, crossed by moving in +x
        ax.add_patch(Rectangle((-680, -60), 160, 120, fc=pm.LAND, ec='none'))
        ax.add_patch(Rectangle((-615, -60), 30, 120, fc=pm.GROOVE, ec='none'))
        ax.plot([-650, -550], [0, 0], color=pm.YAW, lw=2, zorder=1)
        for k, x in enumerate((-640, -625, -612, -606, -600, -594, -588, -575, -560)):
            y = (k % 3 - 1) * 16      # stagger rows so the arrows do not overlap
            ax.plot([x, x], [0, y], color='#ccc', lw=0.5, zorder=1)
            ax.plot(x, y, 'o', color=pm.YAW, ms=4, zorder=3)
            if -615 < x < -585:
                hit_wall = x + ADV > -585
                ax.annotate('', xy=(min(x + ADV, -585), y), xytext=(x, y),
                            arrowprops=dict(arrowstyle='->', color='#e07a00' if hit_wall else BEAM, lw=1.2), zorder=4)
        ax.text(-678, 48, '로봇 쪽', fontsize=7)
        ax.text(-560, 48, '정반 안쪽', fontsize=7)
        ax.text(-678, -40, '가까운 쪽 모서리:\n바로 끊김', fontsize=7, color=BEAM)
        ax.text(-578, -40, '먼 쪽 벽에 맞음 (주황):\n값이 서서히 올라와\n모서리에서 꺾임', fontsize=7, color='#e07a00')
        ax.set_xlim(-680, -520); ax.set_ylim(-60, 60)
        ax.set_title('확대: 남북 홈 가로지르기\n빔이 홈을 가로지름 → 양쪽 파형이 다름', fontsize=8.5, loc='left')
    ax.set_xlabel('월드 x [mm]', fontsize=7.5)


def main():
    fig = plt.figure(figsize=(17, 8.6))
    gs = fig.add_gridspec(2, 3, width_ratios=[1.05, 1.05, 0.8], wspace=0.18, hspace=0.42)
    stop_panel(fig.add_subplot(gs[:, 0]), 400.0, 107, '동서 홈이 레인 방향으로 0.4 m 옆')
    stop_panel(fig.add_subplot(gs[:, 1]), -2000.0, 101, '동서 홈이 0.8 m 옆, 가장자리도 측정')
    zoom(fig.add_subplot(gs[0, 2]), 'ew')
    zoom(fig.add_subplot(gs[1, 2]), 'ns')
    fig.suptitle('동서 홈과 일직선이 아닌 정지 위치의 레이아웃   보라 화살표 = 레이저가 기운 방향 (길이는 과장, 실제 15 mm)\n'
                 '툴 자세를 암 좌표계에서 고정하므로 레이저 방향은 TCP 가 어디에 있든 항상 정반 안쪽(월드 x)이다',
                 fontsize=10.5, y=0.99)
    out = os.path.join(HERE, '06_plan_layout_offset_stops.png')
    fig.savefig(out, dpi=120, bbox_inches='tight')
    print(out)


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
KTL item 1 — repeatability of the arm's tool after a transfer
(docs/ktl_mobilerobot_test, method of 2026-12-14: 05 D-11, D-12).

The base alternates between two stops, TAG_FIRST and TAG_SECOND. At every
stop the arm goes home pose -> (right-angle via pose) -> P1 -> P2 -> home,
and at each point hand_cam reads where the tag fixed on the plate under
that point sits in its image (mm, median of FRAMES frames at rest; one
frame is saved). COUNT visits per stop, so each point collects 2 x COUNT
values. Per point: the mean distance of those values from their mean
position (both stops pooled). PASS when the mean of the points' deviations
is <= 10 mm. Each stop's own deviation and the distance between the two
stops' mean positions are reported beside it.

P1 and P2 are TAUGHT poses (world poses of the flange, replayed through
each arrival's /robot_pose like a pose-mode scan):
    jog the arm to the pose with the base standing on TAG_FIRST or
    TAG_SECOND, then
        source devel/setup.bash
        python3 src/robot_ui/tools/ktl_teach_point.py P1      (and P2)

The first drive (to TAG_SECOND) only positions the robot. A visit where a
tag was not seen is written as invalid and the visit is repeated; an arm
move that fails, a target out of bounds or a Stop ends the test with the
arm left where it is.

Record: log/apriltag_nav/ktl_test/<time>_tcp_repeatability/ (runs.csv,
summary.csv, summary.yaml, session.yaml); frames in
results/ktl_test/<same name>/. The sequence is in robot_ui/ktl_test.py;
this file is the settings.

DRY_RUN = True (as shipped) moves nothing: it lists the taught points, the
arm targets at both stops with the reach check, and what hand_cam sees now.
"""
import importlib

import robot_ui.ktl_test as ktl_test

TAG_FIRST = 106             # first measured stop
TAG_SECOND = 105            # the other stop (the robot is positioned here first)
COUNT = 5                   # visits per stop -> 2 x COUNT values per point
POINTS = ('P1', 'P2')       # taught poses, in the order the arm visits them
MARKERS = {'P1': 25, 'P2': 26}   # tag id fixed on the plate under each point
TAG_SIZE_M = 0.060          # side of those tags (the hand_cam detector assumes 0.09)
FRAMES = 15                 # hand_cam frames per value (median), arm at rest
SETTLE_S = 1.0              # wait after the arm stopped, before measuring
APPROACH_ABOVE_M = 0.05     # every point is entered straight down from this far above (0 = direct)
UNDOCK_IF_CHARGING = True   # send UNDOCK first when the robot is charging
DRY_RUN = True              # True: plan + reach check + current hand_cam view, nothing moves


def run(ctx):
    importlib.reload(ktl_test)          # pick up edits without a node restart
    ktl_test.run_tcp_repeatability(ctx, ktl_test.TcpRepeatSettings(
        tag_first=TAG_FIRST, tag_second=TAG_SECOND, count=COUNT, points=POINTS,
        markers=MARKERS, tag_size_m=TAG_SIZE_M, frames=FRAMES, settle_s=SETTLE_S,
        approach_above_m=APPROACH_ABOVE_M, undock_if_charging=UNDOCK_IF_CHARGING,
        dry_run=DRY_RUN))

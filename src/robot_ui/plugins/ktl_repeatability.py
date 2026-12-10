#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
KTL item 1 — position repeatability (docs/ktl_mobilerobot_test, 2026-12-10).

Drives TAG_A <-> TAG_B back and forth. At every arrival (the GOTO has
finished: arrived, aligned, re-seated) it reads front_cam's at-rest offset
of the tag centre from the crosshair — the `offset: (x mm, y mm)` of the
overlay — until each tag has COUNT values. Per tag: the mean distance of
its stops from their mean position; PASS when that is <= 10 mm on both.

The first drive to TAG_A only puts the robot there and is not counted. A
failed arrival is written as invalid, the robot goes back to where that
leg started, and the same leg is repeated.

Record: log/apriltag_nav/ktl_test/<time>_repeatability/ (runs.csv,
summary.csv, summary.yaml, session.yaml). The sequence is in
robot_ui/ktl_test.py; this file is the settings.

Edit the constants and press RUN again — the file reloads every run.
Stop: honoured between drives (the drive in progress finishes; STOP ALL
stops the base at once).
"""
import importlib

import robot_ui.ktl_test as ktl_test

TAG_A = 105                 # the two tags of the round trip
TAG_B = 106
COUNT = 10                  # arrivals per tag
FRAMES = 15                 # front_cam frames per value (median), at rest
SETTLE_S = 1.0              # wait after the GOTO finished, before measuring
UNDOCK_IF_CHARGING = True   # send UNDOCK first when the robot is charging
DRY_RUN = False             # True: read the current view once, move nothing


def run(ctx):
    importlib.reload(ktl_test)          # pick up edits without a node restart
    ktl_test.run_repeatability(ctx, ktl_test.RepeatSettings(
        tag_a=TAG_A, tag_b=TAG_B, count=COUNT, frames=FRAMES, settle_s=SETTLE_S,
        undock_if_charging=UNDOCK_IF_CHARGING, dry_run=DRY_RUN))

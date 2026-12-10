#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
KTL item 2 — localization error (docs/ktl_mobilerobot_test, 2026-12-10).

Visits the ten tags of TAGS once each, in this order. When the GOTO has
finished (arrived and aligned) it records which tag the robot recognises
itself to be on (the tag front_cam sees at the crosshair) and the at-rest
offset of that tag's centre from the crosshair — the `offset: (x mm,
y mm)` of the overlay. PASS when the mean distance over the ten tags is
<= 10 mm and every recognised tag is the commanded one.

Record: log/apriltag_nav/ktl_test/<time>_localization/ (runs.csv,
summary.csv, summary.yaml, session.yaml). The sequence is in
robot_ui/ktl_test.py; this file is the settings.

Edit the constants and press RUN again — the file reloads every run.
Stop: honoured between drives (STOP ALL stops the base at once).
"""
import importlib

import robot_ui.ktl_test as ktl_test

# Ten tags, any ten of map.yaml. This default takes five of the zone B lane
# and five of the zone C lane (plate 1), in driving order.
TAGS = [102, 105, 107, 109, 111, 114, 116, 119, 122, 124]
FRAMES = 15                 # front_cam frames per value (median), at rest
SETTLE_S = 1.0              # wait after the GOTO finished, before measuring
UNDOCK_IF_CHARGING = True   # send UNDOCK first when the robot is charging
DRY_RUN = False             # True: read the current view once, move nothing


def run(ctx):
    importlib.reload(ktl_test)          # pick up edits without a node restart
    ktl_test.run_localization(ctx, ktl_test.LocalizeSettings(
        tags=TAGS, frames=FRAMES, settle_s=SETTLE_S,
        undock_if_charging=UNDOCK_IF_CHARGING, dry_run=DRY_RUN))

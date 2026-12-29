#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Operator script: PLATE MANUAL CALIBRATION of the chosen drive tags
(docs/discussions/plate_manual_calibration/, HANDOVER.md).

Per tag in TAGS: GOTO <tag> -> the arm measures the plate itself with the
displacement sensor (first point by a stepped descent, 10-16 surface points,
2 crossings of the N-S groove, 1 of an E-W groove or the short edge, a
re-read) -> arm home -> next tag.  About 15 minutes per tag.

BEFORE RUNNING (the script cannot see these):
  * the mould is OFF the plate and all six cross tags are taken off (D-11, D-25)
  * the lift is at 0 (origin)
  * then set PLATE_IS_CLEAR = True below

Records, one pair per tag (another tag's files are never touched):
  log/apriltag_nav/plate_calib/<SESSION>/tag<id>_raw.csv, tag<id>.yaml
Nothing is applied automatically.  Afterwards, on the robot PC:
  python3 src/apriltag_nav/tools/plate_calib_tool.py show  <SESSION>
  python3 src/apriltag_nav/tools/plate_calib_tool.py diff  <SESSION> <tag>
  python3 src/apriltag_nav/tools/plate_calib_tool.py apply <SESSION> <tag>

Stopping: the Scripts tab's Stop (or STOP ALL) ends the run and leaves the arm
where it is.  Running the script again continues an unfinished tag where it
stopped - only if front_cam still sees the drive tag in the same place
(the base has not moved); otherwise that tag starts over (D-32).

FIRST RUN: set STOP_AFTER = 's00' (only the first point: watch the stepped
descent), then 's15' (all surface points), then None (crossings too).  Each
run continues the previous one.
"""

import importlib

DRY_RUN = True                  # True: print the plan through the chain, nothing moves
PLATE_IS_CLEAR = False          # set True once the mould and the six cross tags are off the plate

TAGS = [105, 106]                    # drive tags, in driving order (plate 1: 100..125, plate 2: 126..150 on the layout laid until 2026-12; NEW layout: plate 1 100..119, plate 2 120..138). TAGS = [100, 101, 102, ...]처럼 나열하면 순서대로 이동하며 잼
SESSION = None                  # None = today's date (YYYYMMDD); name it to keep sessions apart
RESUME = True                   # continue an unfinished tag (see above); False = always start over
STOP_AFTER = 's00'              # a step id to stop after ('s00', 's15', 'x_ns_lo', ...), None = whole tag

UNDOCK_IF_CHARGING = True
CONFIG = {}                     # procedure.Config overrides, e.g. {'descent_step': 5.0}
RIG = {}                        # plate_calib_rig.RigOptions overrides, e.g. {'vel_travel': 20.0}


def run(ctx):
    # The plugin runner reloads only this file; reload the modules behind it so
    # an edit to them needs no node restart.
    for name in ('apriltag_nav.paths', 'apriltag_nav.plate_calib.geometry', 'apriltag_nav.plate_calib.sensor',
                 'apriltag_nav.plate_calib.store', 'apriltag_nav.plate_calib.solve',
                 'apriltag_nav.plate_calib.plan', 'apriltag_nav.plate_calib.procedure',
                 'apriltag_nav.plate_calib.probe', 'robot_ui.tip_check'):
        importlib.reload(importlib.import_module(name))
    rg = importlib.reload(importlib.import_module('robot_ui.plate_calib_rig'))
    rg.run_calibration(ctx, rg.Options(
        tags=TAGS, session=SESSION, resume=RESUME, stop_after=STOP_AFTER,
        plate_is_clear=PLATE_IS_CLEAR, dry_run=DRY_RUN, undock_if_charging=UNDOCK_IF_CHARGING,
        config=CONFIG, rig=RIG))

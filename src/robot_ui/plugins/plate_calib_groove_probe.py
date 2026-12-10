#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Operator script: GROOVE WAVEFORM PROBE on one drive tag (V-05) - run this
BEFORE the first plate calibration.

What it answers: what does the displacement sensor really read while the
beam crosses a groove?  The calibration's edge finder was written from the
geometry alone (37.1 deg beam, 30 x 20 mm square groove).  This run measures
the tag's surface points, then crosses one N-S groove and the tag's E-W
groove (or the short edge) in dense steps, forward and then backward, and
reports per pass the groove width (CAD 30.0 mm), how each edge was found, and
whether the backward pass finds the same centre as the forward one.

BEFORE RUNNING: the mould and all six cross tags are off the plate, lift 0,
then set PLATE_IS_CLEAR = True.  About 15 minutes at the default step.

Records: log/apriltag_nav/plate_calib/probe_<stamp>/
  tag<id>_raw.csv    every reading (phase 'probe'; note = the individual sensor
                     values behind it: count, in range / far / near, min, max,
                     the out-of-range value the sensor sent)
  tag<id>.yaml       the report        tag<id>_probe.png   reading vs position
This is NOT a calibration: nothing here goes into the applied file.
"""

import importlib

DRY_RUN = True                   # True: print the plan, nothing moves
PLATE_IS_CLEAR = False        # set True once the mould and the six cross tags are off the plate

TAG = 103
CROSSINGS = None                # None = ['x_ns_lo', the tag's 'x_ew' / 'x_edge']; or e.g. ['x_ns_lo']
STEP_MM = 0.5                   # distance between readings (0.2 = finer edges, 2.5x the time)
HALF_MM = 30.0                  # a groove pass covers the groove centre +- this
SURFACE_POINTS = None           # None = all of the tag's surface points; a number = only the first N (>= 6)
SESSION = None                  # None = probe_<date>_<time>

UNDOCK_IF_CHARGING = True
CONFIG = {}                     # procedure.Config overrides
RIG = {}                        # plate_calib_rig.RigOptions overrides


def run(ctx):
    for name in ('apriltag_nav.paths', 'apriltag_nav.plate_calib.geometry', 'apriltag_nav.plate_calib.sensor',
                 'apriltag_nav.plate_calib.store', 'apriltag_nav.plate_calib.solve',
                 'apriltag_nav.plate_calib.plan', 'apriltag_nav.plate_calib.procedure',
                 'apriltag_nav.plate_calib.probe', 'robot_ui.tip_check'):
        importlib.reload(importlib.import_module(name))
    rg = importlib.reload(importlib.import_module('robot_ui.plate_calib_rig'))
    rg.run_groove_probe(ctx, rg.Options(
        tags=[TAG], session=SESSION, plate_is_clear=PLATE_IS_CLEAR, dry_run=DRY_RUN,
        undock_if_charging=UNDOCK_IF_CHARGING, config=CONFIG, rig=RIG,
        probe_crossings=CROSSINGS, probe_step_mm=STEP_MM, probe_half_mm=HALF_MM,
        probe_surface_points=SURFACE_POINTS))

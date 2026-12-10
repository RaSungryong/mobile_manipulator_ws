#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
KTL item 3 — top speed (docs/ktl_mobilerobot_test, 2026-12-10).

⚠️ The base had never run faster than 0.1 m/s before these runs. One person
stands at the e-stop for every run.

What it does: you put the robot at the start by hand, pointing along a free
straight floor. RUN -> a 5 s countdown -> the base accelerates straight
ahead, starts decelerating the moment its MEASURED speed (odometry distance
/ time) reaches TARGET_SPEED_MPS — or, with HOLD_S > 0, keeps that speed for
HOLD_S seconds first — and stops. Result and time series go to
log/apriltag_nav/ktl_test/speed/.

Procedure for each run
  1. Put the robot at the start. Arm at its home pose, lift at the origin.
  2. Measure the free straight floor ahead of the robot's FRONT and enter
     it as FREE_STRAIGHT_M. The run may use that minus 2 m.
  3. RUN with ARMED = False: prints the plan and checks everything, moves
     nothing.
  4. Clear the path (nobody within 1 m of it or beyond its end), set
     ARMED = True, RUN.
  5. Tape-measure the travelled distance and write it into tape_distance_m
     of the run's row in speed_runs.csv.

Speed steps (user rule: start low, raise only while nothing goes wrong):
0.3 (one clean run) -> 0.5 -> 0.7 -> 0.85 (two clean runs each) -> 1.0.
(2026-12-10: the user skipped 0.85 — see LADDER below.) A target above a step that is not complete is refused. "Clean" = reached,
within 100 mm of its line, stopped no more than 0.3 m beyond the predicted
distance.
If a run LOOKED wrong (shaking, a sound, the arm swinging), put its run id
into REJECT_RUNS — it then no longer counts.

Stopping a run: the Stop button here, STOP ALL, or the e-stop. All three
send a zero command at once.

The motion itself is mobile_node's (apriltag_nav/speed_test.py, limits in
robot.yaml `speed_test`); the sequence around it is robot_ui/ktl_test.py.
Edit the constants and press RUN again — the file reloads every run.
"""
import importlib

import robot_ui.ktl_test as ktl_test

TARGET_SPEED_MPS = 1.0      # this run's top speed
ACCEL_MPS2 = 0.3            # acceleration and deceleration
HOLD_S = 1.0                # seconds to HOLD the speed once the target is reached
                            # (0 = decelerate at once; at most 3). Adds
                            # TARGET x HOLD_S of travel: at 1.0 m/s and 1 s the
                            # free straight needed is 7.4 m instead of 6.4
FREE_STRAIGHT_M = 0.0       # measured free straight floor ahead of the robot [m]
                            # needed: 0.3 m/s 2.6 m | 0.5 m/s 3.4 m | 0.7 m/s 4.4 m
                            #         0.85 m/s 5.3 m | 1.0 m/s 6.4 m  (at 0.3 m/s^2)
ARMED = False               # False: plan + checks only, nothing moves
REJECT_RUNS = []            # run ids (e.g. '20261211_101500') that looked wrong
# Speed steps as (speed, clean runs needed). User decision 2026-12-10 20:27,
# after two clean runs each at 0.5 and 0.7 m/s: skip the 0.85 m/s step and go
# straight to 1.0 (D-09). None = ktl_test.LADDER, which still has 0.85.
LADDER = [(0.3, 1), (0.5, 2), (0.7, 2)]


def run(ctx):
    importlib.reload(ktl_test)          # pick up edits without a node restart
    ktl_test.run_speed(ctx, ktl_test.SpeedSettings(
        target_mps=TARGET_SPEED_MPS, free_straight_m=FREE_STRAIGHT_M,
        accel_mps2=ACCEL_MPS2, hold_s=HOLD_S, armed=ARMED, reject_runs=REJECT_RUNS,
        ladder=LADDER))

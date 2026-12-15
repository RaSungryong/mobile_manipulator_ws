# -*- coding: utf-8 -*-
"""
Plate manual calibration: the arm measures the polishing plate itself with the
Keyence displacement sensor, per drive tag, and the result is the arm base
pose in the PLATE frame (x, y, z, yaw, roll, pitch) plus a reach-dependent
height map.  Design record: docs/discussions/plate_manual_calibration/.

Everything in this sub-package is pure Python / numpy (no ROS), so it runs and
is checked offline (tools/check_plate_calib.py):

    geometry   the plate: lands, grooves, recesses, chamfer (docs/plate_cad)
    plan       what to measure at a tag: surface points, groove crossings
    sensor     joints + sensor reading -> a 3-D point in the arm base frame
    solve      plane fit, groove edge detection, the pose
    store      raw CSV per tag, result YAML, the applied file, planner CSV
    procedure  the measurement sequence against an abstract Rig
    sim        a simulated Rig (plate + arm + sensor) for the offline check

What the result rests on (D-04): the JOINT ANGLES (through the planner URDF's
FK plus the joint zero offsets of config/tf/arm_joint_offsets.yaml - user
decision 2026-12-15, see sensor.py), the SENSOR reading and the plate's flatness.  The tf
chain is used only to get near a point (Rig.to_arm); it never enters a result.

Units: mm and degrees everywhere in this sub-package.
Frames: "plate" = origin at the plate top centre, +x east, +y north, +z up
(plate 1 = the world frame; plate 2 = world shifted by x 3900 mm);
"arm" = the arm base frame (ab), z up.
"""

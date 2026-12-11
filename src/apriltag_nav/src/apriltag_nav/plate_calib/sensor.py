# -*- coding: utf-8 -*-
"""Joints + sensor reading -> a point in the arm base frame (mm).

The sensor's zero point is the vision tip (T_ee2tip).  The beam leaves the
tool tilted `beam_angle_deg` off the flange z axis, leaning toward flange -y
(user, 2026-12-09), and the reading is a distance ALONG the beam: 0 at the
tip, positive = the surface is closer than the tip, negative = further
(robot.yaml keyence).  So the lit point is

    spot = tip - raw * beam        (all in the arm base frame)

FK is the planner URDF's with NO joint offsets: the planner builds its joint
paths with the same model, so a result expressed through it is what the
planner needs (repeatability, not absolute accuracy - D-01).

`dq_deg` (default None = the rule above) adds joint ZERO offsets, FK(q + dq):
an ANALYSIS switch, added 2026-12-11 after tags 104-106 showed the URDF alone
puts the along-lane position 10 mm apart across two stops where the
September offsets (config/tf/arm_joint_offsets.yaml) agree with the drive
record to 1-3 mm (O-22).  Nothing on the robot uses it.
"""
import math

import numpy as np

SIDE_OK, SIDE_FAR, SIDE_NEAR = 'ok', 'far', 'near'


class SensorModel(object):
    def __init__(self, beam_angle_deg=37.1, tip_mm=(0.12, -251.96, 223.0), chain=None, dq_deg=None):
        self.beam_angle_deg = float(beam_angle_deg)
        self.tip_mm = np.asarray(tip_mm, dtype=float)
        a = math.radians(self.beam_angle_deg)
        self.beam_ee = np.array([0.0, -math.sin(a), math.cos(a)])   # unit, flange frame
        self.cos_beam = math.cos(a)
        self._chain = chain
        self.dq_deg = None if dq_deg is None else np.asarray(dq_deg, dtype=float).reshape(6)

    @classmethod
    def from_config(cls, chain=None, dq_deg=None):
        """Beam angle from robot.yaml, tip from tf_chain.yaml (the applied T_ee2tip)."""
        from apriltag_nav import paths, tf_chain
        cfg = paths.load_config()
        beam = float((cfg.get('keyence') or {}).get('beam_angle_deg', 37.1))
        return cls(beam_angle_deg=beam, tip_mm=tf_chain.tip_offset_mm(), chain=chain, dq_deg=dq_deg)

    @property
    def chain(self):
        if self._chain is None:
            from apriltag_nav.arm_fk import ArmChain
            self._chain = ArmChain()
        return self._chain

    def flange(self, joints_deg):
        """(R 3x3, p mm) of the flange in the arm base frame."""
        T = self.chain.fk_flange(joints_deg) if self.dq_deg is None else self.chain.fk_flange(joints_deg, dq_deg=self.dq_deg)
        return T[:3, :3], T[:3, 3] * 1000.0

    def tip(self, joints_deg):
        R, p = self.flange(joints_deg)
        return p + R @ self.tip_mm

    def beam(self, joints_deg):
        R, _ = self.flange(joints_deg)
        return R @ self.beam_ee

    def spot(self, joints_deg, raw):
        """The lit surface point for an in-range reading."""
        R, p = self.flange(joints_deg)
        return p + R @ self.tip_mm - float(raw) * (R @ self.beam_ee)

    def plane_hit(self, joints_deg, normal, c):
        """Where the beam crosses the plane normal . p = c (also for a reading
        that is out of range: this is where the beam enters the plate top)."""
        R, p = self.flange(joints_deg)
        tip = p + R @ self.tip_mm
        d = R @ self.beam_ee
        s = (c - float(np.dot(normal, tip))) / float(np.dot(normal, d))
        return tip + s * d

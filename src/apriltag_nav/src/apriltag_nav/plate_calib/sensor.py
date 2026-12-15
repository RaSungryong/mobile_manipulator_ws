# -*- coding: utf-8 -*-
"""Joints + sensor reading -> a point in the arm base frame (mm).

The sensor's zero point is the vision tip (T_ee2tip).  The beam leaves the
tool tilted `beam_angle_deg` off the flange z axis, leaning toward flange -y
(user, 2026-12-09), and the reading is a distance ALONG the beam: 0 at the
tip, positive = the surface is closer than the tip, negative = further
(robot.yaml keyence).  So the lit point is

    spot = tip - raw * beam        (all in the arm base frame)

ARM MODEL (user decision 2026-12-15, O-22): FK(q + dq) with the joint ZERO
offsets of config/tf/arm_joint_offsets.yaml (the September set).  Three
independent records point at it: the September A0-sheet sessions, the
stop-to-stop distances of the 2026-12-11 plate calibrations (URDF alone
410.1 / 395.4 mm against 399 / 401 driven, with the offsets 400.5 / 400.7)
and the 2026-12-14 KTL TCP record at mould height (two stops place one fixed
tag 5 mm apart along the lane with the URDF alone, 0.2 mm with the offsets).
`from_config()` therefore loads them; `from_config(dq_deg=None)` and the
bare constructor are the planner URDF with nominal zeros (analysis, checks).

Two consequences that are easy to get wrong:

  * A result is only meaningful WITH its arm model.  `describe()` goes into
    every solved result (`arm_model`), the applied file and the planner
    table; the planner must build its joint paths with the SAME offsets
    (joint row = IK_urdf(target) - dq, because joint mode replays the rows
    with no correction).
  * The robot is COMMANDED in the controller's frame, which is FK(q) with
    nominal zeros.  Anything that predicts where to send the tip during a
    run (the plate plane a crossing rides on) must use `command_model()`,
    not this model - the two differ by ~10 mm at the tip.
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
        if self.dq_deg is not None and not np.any(np.abs(self.dq_deg) > 1e-9):
            self.dq_deg = None             # all zero IS the nominal model

    @classmethod
    def from_config(cls, chain=None, dq_deg='config'):
        """Beam angle from robot.yaml, tip from tf_chain.yaml (the applied
        T_ee2tip), joint zero offsets from config/tf/arm_joint_offsets.yaml
        (none when that file is absent or `enabled: false`).  dq_deg=None =
        the planner URDF's nominal zeros; six numbers = those offsets."""
        from apriltag_nav import paths, tf_chain
        cfg = paths.load_config()
        beam = float((cfg.get('keyence') or {}).get('beam_angle_deg', 37.1))
        if isinstance(dq_deg, str):
            if dq_deg != 'config':
                raise ValueError("dq_deg: 'config', None or six degrees")
            dq_deg = tf_chain.load_joint_offsets()
        return cls(beam_angle_deg=beam, tip_mm=tf_chain.tip_offset_mm(), chain=chain, dq_deg=dq_deg)

    def command_model(self):
        """The same sensor on the CONTROLLER's arm model (nominal zeros): the
        frame move targets are sent in.  self when this model has no offsets."""
        if self.dq_deg is None:
            return self
        return SensorModel(beam_angle_deg=self.beam_angle_deg, tip_mm=self.tip_mm, chain=self.chain)

    def describe(self):
        """What a result solved with this model must carry (yaml-safe)."""
        if self.dq_deg is None:
            return dict(name='urdf', joint_offsets_deg=[0.0] * 6)
        return dict(name='urdf+joint_offsets', joint_offsets_deg=[round(float(v), 6) for v in self.dq_deg])

    def label(self):
        d = self.describe()
        if d['name'] == 'urdf':
            return 'planner URDF, nominal joint zeros'
        return 'URDF + joint zero offsets %s deg' % [round(v, 3) for v in d['joint_offsets_deg']]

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

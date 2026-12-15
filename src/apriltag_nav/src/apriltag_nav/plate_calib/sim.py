# -*- coding: utf-8 -*-
"""A simulated Rig: the plate (geometry.height), the arm (URDF FK + a numeric
IK) and the oblique displacement sensor.  For tools/check_plate_calib.py and
for dry runs of the procedure; nothing here is a model fitted to the robot.

What can be made wrong on purpose, to see what the calibration does with it:

    T_true        where the arm base really is in the plate frame
    chain_err     the tf chain's error (what Rig.to_arm gets wrong)
    dq_deg        joint zero errors: the arm is physically at q + dq
    sag_mm_per_m2 the tip drops by this times (flange reach in m)^2
    noise_mm      sensor noise (1 sigma)
    sensor_dead / blind    no fresh values / always out of range
"""
import math

import numpy as np

from . import geometry as g
from .sensor import SIDE_FAR, SIDE_NEAR, SIDE_OK

R_TOOL_DOWN = np.diag([1.0, -1.0, -1.0])       # arm rpy (180, 0, 0)
HOME_DEG = (-90.0, -90.0, 90.0, -90.0, -90.0, 0.0)


def pose_T(x, y, z, yaw_deg=0.0, roll_deg=0.0, pitch_deg=0.0):
    """4x4 with R = Rz(yaw) Ry(pitch) Rx(roll), translation mm."""
    cy, sy = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    cp, sp = math.cos(math.radians(pitch_deg)), math.sin(math.radians(pitch_deg))
    cr, sr = math.cos(math.radians(roll_deg)), math.sin(math.radians(roll_deg))
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1.0]])
    Ry = np.array([[cp, 0, sp], [0, 1.0, 0], [-sp, 0, cp]])
    Rx = np.array([[1.0, 0, 0], [0, cr, -sr], [0, sr, cr]])
    T = np.eye(4)
    T[:3, :3] = Rz @ Ry @ Rx
    T[:3, 3] = [x, y, z]
    return T


def _rotvec(R):
    c = max(-1.0, min(1.0, (np.trace(R) - 1.0) / 2.0))
    a = math.acos(c)
    if a < 1e-9:
        return np.zeros(3)
    w = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]) / (2.0 * math.sin(a))
    return w * a


class SimRig(object):
    def __init__(self, T_true, model, chain_err=None, dq_deg=None, sag_mm_per_m2=0.0, noise_mm=0.0,
                 range_far=13.0, range_near=13.0, seed=0, case_mm=16.5, view=None, beam_true_deg=None):
        self.T_true = np.asarray(T_true, dtype=float)             # plate <- arm
        self.T_inv = np.linalg.inv(self.T_true)
        self.model = model
        self.chain_err = np.eye(4) if chain_err is None else np.asarray(chain_err, dtype=float)
        self.dq = np.zeros(6) if dq_deg is None else np.asarray(dq_deg, dtype=float)
        self.sag = float(sag_mm_per_m2)
        self.noise = float(noise_mm)
        self.range_far, self.range_near = float(range_far), float(range_near)
        self.rng = np.random.RandomState(seed)
        self.case_mm = float(case_mm)
        self.view = view if view is not None else dict(fore_mm=1.2, lateral_mm=-0.8, angle_deg=0.05)
        # the sensor's REAL beam angle when it differs from the model's (robot.yaml keyence.beam_angle_deg)
        ang = math.radians(model.beam_angle_deg if beam_true_deg is None else float(beam_true_deg))
        self.beam_true_ee = np.array([0.0, -math.sin(ang), math.cos(ang)])
        self.q = np.array(HOME_DEG)
        self.sensor_dead = False
        self.blind = False
        self.cancel_after_reads = None
        self.fail_move_after = None
        self.n_reads = 0
        self.n_moves = 0
        self.min_case_clearance = float('inf')     # lowest the case bottom ever was above the real surface
        self.lowest_commanded = []                 # (arm xyz) of every commanded tip target
        self.logs = []

    # ---- the Rig contract
    def to_arm(self, plate_xyz):
        p = self.T_inv[:3, :3] @ np.asarray(plate_xyz, dtype=float) + self.T_inv[:3, 3]
        return self.chain_err[:3, :3] @ p + self.chain_err[:3, 3]

    def move_tip(self, arm_xyz):
        if self.fail_move_after is not None and self.n_moves >= self.fail_move_after:
            return False
        target = np.eye(4)
        target[:3, :3] = R_TOOL_DOWN
        target[:3, 3] = (np.asarray(arm_xyz, dtype=float) - R_TOOL_DOWN @ self.model.tip_mm) / 1000.0
        q, ok = self._ik(target, self.q)
        if not ok:
            return False
        self.q = q
        self.n_moves += 1
        self.lowest_commanded.append([float(v) for v in arm_xyz])
        tip, _ = self._physical()
        tp = self.T_true[:3, :3] @ tip + self.T_true[:3, 3]
        h = float(g.height(tp[0], tp[1]))
        if np.isfinite(h):
            self.min_case_clearance = min(self.min_case_clearance, tp[2] + self.case_mm - h)
        return True

    def read(self):
        self.n_reads += 1
        raw, side = self._sense()
        return [float(v) for v in self.q], raw, side

    def sensor_alive(self):
        return not self.sensor_dead

    def front_cam_view(self):
        return dict(self.view) if self.view else None

    def wait(self, seconds):
        pass                                   # nothing to wait for in a simulation

    def cancelled(self):
        return self.cancel_after_reads is not None and self.n_reads >= self.cancel_after_reads

    def log(self, text):
        self.logs.append(text)

    # ---- physics
    def _ik(self, T_target, seed_deg, iters=60):
        chain = self.model.chain
        q = np.radians(np.asarray(seed_deg, dtype=float))

        def err(qr):
            T = chain.fk_flange(np.degrees(qr))
            return np.concatenate([T_target[:3, 3] - T[:3, 3], _rotvec(T_target[:3, :3] @ T[:3, :3].T)])
        for _ in range(iters):
            e = err(q)
            if np.linalg.norm(e[:3]) < 1e-7 and np.linalg.norm(e[3:]) < 1e-8:
                return np.degrees(q), True
            J = np.zeros((6, 6))
            for k in range(6):
                d = np.zeros(6)
                d[k] = 1e-6
                J[:, k] = (e - err(q + d)) / 1e-6
            step = np.linalg.solve(J.T @ J + 1e-8 * np.eye(6), J.T @ e)
            nrm = np.linalg.norm(step)
            if nrm > 0.3:
                step *= 0.3 / nrm
            q = q + step
        e = err(q)
        return np.degrees(q), bool(np.linalg.norm(e[:3]) < 1e-6 and np.linalg.norm(e[3:]) < 1e-7)

    def _physical(self):
        """(tip mm, beam unit) in the arm frame, where the arm PHYSICALLY is."""
        T = self.model.chain.fk_flange(self.q + self.dq)
        R, p = T[:3, :3], T[:3, 3] * 1000.0
        tip = p + R @ self.model.tip_mm
        reach_m = math.hypot(p[0], p[1]) / 1000.0
        tip = tip - np.array([0.0, 0.0, self.sag * reach_m * reach_m])
        return tip, R @ self.beam_true_ee

    def _sense(self):
        if self.blind:
            return None, SIDE_FAR
        tip, beam = self._physical()
        o = self.T_true[:3, :3] @ tip + self.T_true[:3, 3]
        d = self.T_true[:3, :3] @ beam
        s = np.arange(-40.0, 60.0, 0.01)                 # along the beam, 0 = the zero point
        P = o[None, :] + s[:, None] * d[None, :]
        hit = np.nonzero(P[:, 2] <= g.height(P[:, 0], P[:, 1]))[0]
        if len(hit) == 0:
            return None, SIDE_FAR
        i = hit[0]
        if i == 0:
            return None, SIDE_NEAR
        # linear refinement between the last free sample and the first one inside
        f0 = P[i - 1, 2] - g.height(P[i - 1, 0], P[i - 1, 1])
        f1 = P[i, 2] - g.height(P[i, 0], P[i, 1])
        sh = s[i] if not np.isfinite(f0) or f0 == f1 else s[i - 1] + (s[i] - s[i - 1]) * f0 / (f0 - f1)
        raw = -sh + (self.rng.randn() * self.noise if self.noise else 0.0)
        if raw < -self.range_far:
            return None, SIDE_FAR
        if raw > self.range_near:
            return None, SIDE_NEAR
        return float(raw), SIDE_OK

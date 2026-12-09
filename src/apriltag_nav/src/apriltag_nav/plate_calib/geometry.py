# -*- coding: utf-8 -*-
"""The plate's top side as a height field (plate frame, mm).

Numbers measured from docs/plate_cad/POLISHING_SYSTEM_TABLE.stl (see
docs/plate_cad/README.md).  Plate 2 has the same shape (D-17).
"""
import numpy as np

X_EDGE, Y_EDGE = 1250.0, 2500.0          # half extents of the top slab
CHAMFER = 10.0                           # 45 deg chamfer around the top face
NS_GROOVES = (-600.0, -300.0, 0.0, 300.0, 600.0)   # x of the grooves along y
EW_GROOVES = (-1200.0, 0.0, 1200.0)                # y of the grooves along x
GROOVE_HALF_W = 15.0
GROOVE_DEPTH = 20.0
RECESSES = tuple((sx * 420.0, sy * 820.0) for sx in (-1, 1) for sy in (-1, 1))
RECESS_R = 70.0
NOTCH_X, NOTCH_Y = 185.0, 235.0          # corner notches
EDGE_TO_GROOVE = Y_EDGE - CHAMFER - 1200.0   # 1290: chamfer start to the y = +-1200 groove centre

PLATE_X0_MM = {1: 0.0, 2: 3900.0}        # world x of the plate centre (user: 390 cm)
_HOLE = -np.inf


def height(x, y):
    """Height of the top side at plate (x, y): 0 on a land, -20 in a groove,
    the chamfer's slope near the rim, -inf where there is nothing to read
    (recess, corner notch, beyond the plate).  Arrays or scalars."""
    x = np.asarray(x, dtype=float)
    y = np.asarray(y, dtype=float)
    x, y = np.broadcast_arrays(x, y)
    h = np.zeros(x.shape)
    g = np.zeros(x.shape, dtype=bool)
    for xg in NS_GROOVES:
        g |= np.abs(x - xg) < GROOVE_HALF_W
    for yg in EW_GROOVES:
        g |= np.abs(y - yg) < GROOVE_HALF_W
    h[g] = -GROOVE_DEPTH
    for cx, cy in RECESSES:
        h[np.hypot(x - cx, y - cy) < RECESS_R] = _HOLE
    d = np.maximum(np.abs(x) - (X_EDGE - CHAMFER), np.abs(y) - (Y_EDGE - CHAMFER))
    rim = d > 0
    h[rim] = np.minimum(h[rim], -d[rim])
    h[d > CHAMFER] = _HOLE
    h[(np.abs(x) > X_EDGE - NOTCH_X) & (np.abs(y) > Y_EDGE - NOTCH_Y)] = _HOLE
    return h


def on_land(x, y, margin=0.0):
    """True when (x, y) is on a flat land at least `margin` mm from every
    groove wall, recess, notch and the chamfer."""
    if abs(x) > X_EDGE - CHAMFER - margin or abs(y) > Y_EDGE - CHAMFER - margin:
        return False
    if abs(x) > X_EDGE - NOTCH_X - margin and abs(y) > Y_EDGE - NOTCH_Y - margin:
        return False
    if any(abs(x - g) < GROOVE_HALF_W + margin for g in NS_GROOVES):
        return False
    if any(abs(y - g) < GROOVE_HALF_W + margin for g in EW_GROOVES):
        return False
    if any(np.hypot(x - cx, y - cy) < RECESS_R + margin for cx, cy in RECESSES):
        return False
    return True

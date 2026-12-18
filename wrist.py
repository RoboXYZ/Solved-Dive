# SPDX-License-Identifier: GPL-3.0-only
"""Map a selected ray and signed roll to a wrist orientation in world space."""

import numpy as np
from scipy.spatial.transform import Rotation


def aim_target(current, position, spec, roll_limit=90):
    if not isinstance(spec, dict):
        raise ValueError("Invalid aim")
    point = np.asarray(spec.get("point"), dtype=float)
    roll = float(spec.get("roll", 0))
    if (
        point.shape != (3,)
        or not np.isfinite(point).all()
        or not abs(roll) <= roll_limit
    ):
        raise ValueError("Invalid aim")
    origin = np.asarray(spec.get("origin", position), dtype=float)
    if origin.shape != (3,) or not np.isfinite(origin).all():
        raise ValueError("Invalid origin")
    v = point - origin
    length = np.linalg.norm(v)
    if not 0.001 <= length <= 2:
        raise ValueError("Invalid aim")
    key = spec.get("axis", "z")
    if key not in ("x", "y", "z"):
        raise ValueError("Invalid aim axis")
    z = current.as_matrix()[:, "xyz".index(key)]
    v /= length
    axis = np.cross(z, v)
    angle = np.arctan2(np.linalg.norm(axis), z @ v)
    if angle > np.deg2rad(100) and "origin" not in spec:
        raise ValueError("Aim too far")
    if angle > np.pi / 2 and np.linalg.norm(axis) < 1e-10:
        axis = current.as_matrix()[:, ("xyz".index(key) + 1) % 3]
    swing = Rotation.from_rotvec(axis * angle / max(np.linalg.norm(axis), 1e-12))
    twist = Rotation.from_rotvec(v * np.deg2rad(roll))
    return twist * swing * current

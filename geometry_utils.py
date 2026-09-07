"""Small numpy-only geometry helpers matching URDF's <origin xyz rpy> convention.

URDF's rpy is a *fixed-axis* (extrinsic) roll-pitch-yaw: rotate about the
ORIGINAL world/parent X axis by roll, then the ORIGINAL Y axis by pitch, then
the ORIGINAL Z axis by yaw. As a matrix acting on a column vector this is:

    R = Rz(yaw) @ Ry(pitch) @ Rx(roll)

and the full <origin> homogeneous transform (translate-after-rotate, i.e. the
translation is the position of the child frame's origin in the parent frame)
is:

    T = Translate(xyz) @ R
"""
from __future__ import annotations
import numpy as np


def rotx(a: float) -> np.ndarray:
    c, s = np.cos(a), np.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]], dtype=float)


def roty(a: float) -> np.ndarray:
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]], dtype=float)


def rotz(a: float) -> np.ndarray:
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]], dtype=float)


def rpy_to_R(roll: float, pitch: float, yaw: float) -> np.ndarray:
    return rotz(yaw) @ roty(pitch) @ rotx(roll)


def R_to_rpy(R: np.ndarray) -> tuple[float, float, float]:
    """Inverse of rpy_to_R (fixed-axis XYZ / extrinsic), standard closed form.

    Matches ROS's tf convention (euler_from_matrix with axes='sxyz' would be
    the intrinsic version; this is derived directly for R = Rz*Ry*Rx).
    """
    sy = -R[2, 0]
    sy = max(-1.0, min(1.0, sy))
    pitch = np.arcsin(sy)
    cp = np.cos(pitch)
    if abs(cp) > 1e-8:
        roll = np.arctan2(R[2, 1], R[2, 2])
        yaw = np.arctan2(R[1, 0], R[0, 0])
    else:
        # gimbal lock: pitch = +-90deg, roll/yaw degenerate; pick yaw=0
        roll = np.arctan2(-R[1, 2], R[1, 1])
        yaw = 0.0
    return float(roll), float(pitch), float(yaw)


def origin_to_matrix(xyz, rpy) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = rpy_to_R(*rpy)
    T[:3, 3] = xyz
    return T


def matrix_to_origin(T: np.ndarray) -> tuple[tuple, tuple]:
    xyz = tuple(T[:3, 3].tolist())
    rpy = R_to_rpy(T[:3, :3])
    return xyz, rpy


def normalize(v) -> np.ndarray:
    v = np.array(v, dtype=float)
    n = np.linalg.norm(v)
    if n < 1e-12:
        return np.array([0.0, 0.0, 1.0])
    return v / n


def axis_angle_matrix(axis, angle: float) -> np.ndarray:
    """3x3 rotation matrix, Rodrigues formula, for rotating `angle` rad about `axis`."""
    a = normalize(axis)
    x, y, z = a
    c, s = np.cos(angle), np.sin(angle)
    C = 1 - c
    return np.array([
        [x*x*C + c,   x*y*C - z*s, x*z*C + y*s],
        [y*x*C + z*s, y*y*C + c,   y*z*C - x*s],
        [z*x*C - y*s, z*y*C + x*s, z*z*C + c],
    ])

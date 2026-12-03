"""Rigid transforms for demo labels and Franka EE targets (metres, radians)."""

import numpy as np
from scipy.spatial.transform import Rotation


def validate_transform(transform):
    matrix = np.asarray(transform)
    if matrix.shape != (4, 4) or matrix.dtype.kind not in "fiu":
        raise ValueError("pose transform must be a real 4x4 matrix")
    matrix = matrix.astype(np.float64, copy=False)
    rotation = matrix[:3, :3]
    if (not np.isfinite(matrix).all()
            or not np.allclose(matrix[3], [0, 0, 0, 1], rtol=0, atol=1e-8)
            or not np.allclose(rotation.T @ rotation, np.eye(3), rtol=0, atol=1e-6)
            or not np.isclose(np.linalg.det(rotation), 1, rtol=0, atol=1e-6)):
        raise ValueError("pose transform must be a finite rigid SE(3) matrix")
    return matrix


def pose6_to_matrix(pose6):
    pose = np.asarray(pose6)
    if pose.shape != (6,) or pose.dtype.kind not in "fiu" or not np.isfinite(pose).all():
        raise ValueError("pose6 must contain six finite numbers")
    if np.linalg.norm(pose[3:].astype(np.float64)) > np.pi + 1e-6:
        raise ValueError("pose6 must use a principal rotation vector")
    matrix = np.eye(4)
    matrix[:3, :3] = Rotation.from_rotvec(pose[3:]).as_matrix()
    matrix[:3, 3] = pose[:3]
    return matrix


def matrix_to_pose6(transform):
    matrix = validate_transform(transform)
    return np.r_[matrix[:3, 3], Rotation.from_matrix(matrix[:3, :3]).as_rotvec()]


def encode_delta_action(observed_transform, future_transform, future_width_m):
    """Return observed_EE_T_future_EE and the future absolute total pad opening."""
    anchor = validate_transform(observed_transform)
    future = validate_transform(future_transform)
    width = np.asarray(future_width_m)
    if width.ndim != 0 or width.dtype.kind not in "fiu" or not np.isfinite(width) or width < 0:
        raise ValueError("future width must be a finite nonnegative opening in metres")
    delta = np.linalg.solve(anchor, future)
    with np.errstate(over="ignore"):
        action = np.r_[matrix_to_pose6(delta), width].astype(np.float32)
    if not np.isfinite(action).all():
        raise ValueError("future action exceeds float32 encoding range")
    return action

"""Quaternion and pose helpers used by G2 teleoperation.

Quaternion ordering is consistently ``[qx, qy, qz, qw]`` in this module,
matching both PICO poses and the GDK Python API.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

EPS = 1e-9


@dataclass
class Pose:
    position: np.ndarray
    orientation: np.ndarray

    def copy(self) -> "Pose":
        return Pose(self.position.copy(), self.orientation.copy())


def normalize_quaternion(quaternion: np.ndarray) -> np.ndarray:
    q = np.asarray(quaternion, dtype=float)
    if q.shape != (4,) or not np.all(np.isfinite(q)):
        raise ValueError("quaternion must contain four finite values")
    norm = float(np.linalg.norm(q))
    if norm < EPS:
        raise ValueError("quaternion has zero length")
    return q / norm


def pose_from_xr(values: np.ndarray) -> Pose:
    pose = np.asarray(values, dtype=float)
    if pose.shape != (7,) or not np.all(np.isfinite(pose)):
        raise ValueError("XR pose must contain seven finite values")
    return Pose(pose[:3].copy(), normalize_quaternion(pose[3:]))


def is_valid_xr_pose(values: np.ndarray) -> bool:
    try:
        pose_from_xr(values)
    except ValueError:
        return False
    return True


def quaternion_conjugate(quaternion: np.ndarray) -> np.ndarray:
    x, y, z, w = normalize_quaternion(quaternion)
    return np.array([-x, -y, -z, w], dtype=float)


def quaternion_multiply(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    ax, ay, az, aw = normalize_quaternion(a)
    bx, by, bz, bw = normalize_quaternion(b)
    return normalize_quaternion(
        np.array(
            [
                aw * bx + ax * bw + ay * bz - az * by,
                aw * by - ax * bz + ay * bw + az * bx,
                aw * bz + ax * by - ay * bx + az * bw,
                aw * bw - ax * bx - ay * by - az * bz,
            ],
            dtype=float,
        )
    )


def quaternion_to_matrix(quaternion: np.ndarray) -> np.ndarray:
    x, y, z, w = normalize_quaternion(quaternion)
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ],
        dtype=float,
    )


def matrix_to_quaternion(matrix: np.ndarray) -> np.ndarray:
    m = np.asarray(matrix, dtype=float)
    if m.shape != (3, 3):
        raise ValueError("rotation matrix must be 3x3")
    trace = float(np.trace(m))
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        q = np.array(
            [(m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s, 0.25 * s]
        )
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2.0
        q = np.array([0.25 * s, (m[0, 1] + m[1, 0]) / s, (m[0, 2] + m[2, 0]) / s, (m[2, 1] - m[1, 2]) / s])
    elif m[1, 1] > m[2, 2]:
        s = math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2.0
        q = np.array([(m[0, 1] + m[1, 0]) / s, 0.25 * s, (m[1, 2] + m[2, 1]) / s, (m[0, 2] - m[2, 0]) / s])
    else:
        s = math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2.0
        q = np.array([(m[0, 2] + m[2, 0]) / s, (m[1, 2] + m[2, 1]) / s, 0.25 * s, (m[1, 0] - m[0, 1]) / s])
    return normalize_quaternion(q)


def transform_pose(pose: Pose, position_matrix: np.ndarray, orientation_matrix: np.ndarray) -> Pose:
    rotation = quaternion_to_matrix(pose.orientation)
    transformed_rotation = orientation_matrix @ rotation @ orientation_matrix.T
    return Pose(position_matrix @ pose.position, matrix_to_quaternion(transformed_rotation))


def scale_rotation(quaternion: np.ndarray, scale: float, max_angle: float) -> np.ndarray:
    q = normalize_quaternion(quaternion)
    if q[3] < 0.0:
        q = -q
    angle = 2.0 * math.acos(float(np.clip(q[3], -1.0, 1.0)))
    vector_norm = float(np.linalg.norm(q[:3]))
    if vector_norm < EPS or angle < EPS:
        return np.array([0.0, 0.0, 0.0, 1.0])
    angle = min(angle * scale, max_angle)
    return np.r_[q[:3] / vector_norm * math.sin(angle / 2.0), math.cos(angle / 2.0)]


def clamp_norm(vector: np.ndarray, maximum: float) -> np.ndarray:
    norm = float(np.linalg.norm(vector))
    if norm <= maximum or norm < EPS:
        return vector
    return vector * (maximum / norm)


def rate_limit_pose(previous: Pose, requested: Pose, dt: float, linear_speed: float, angular_speed: float) -> Pose:
    position = previous.position + clamp_norm(requested.position - previous.position, max(0.0, linear_speed * dt))
    delta = quaternion_multiply(requested.orientation, quaternion_conjugate(previous.orientation))
    limited_delta = scale_rotation(delta, 1.0, max(0.0, angular_speed * dt))
    return Pose(position, quaternion_multiply(limited_delta, previous.orientation))

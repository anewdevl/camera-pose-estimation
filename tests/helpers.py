"""Synthetic data shared by the tests."""
from __future__ import annotations

import numpy as np
from scipy.spatial.transform import Rotation


def random_pose(rng: np.random.Generator, angle_deg: float = 20.0, shift: float = 0.5) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = Rotation.from_rotvec(np.deg2rad(angle_deg) * rng.uniform(-1, 1, 3)).as_matrix()
    T[:3, 3] = shift * rng.uniform(-1, 1, 3)
    return T


def smooth_trajectory(n: int, turn_deg: float = 20.0, length: float = 1.0) -> np.ndarray:
    """Camera-to-world poses moving along a gentle arc, starting at the identity."""
    T = np.repeat(np.eye(4)[None], n, axis=0)
    s = np.linspace(0.0, 1.0, n)
    T[:, :3, :3] = Rotation.from_rotvec(np.deg2rad(turn_deg) * s[:, None] * [0.0, 1.0, 0.0]).as_matrix()
    T[:, :3, 3] = np.stack([length * s, 0.1 * np.sin(3 * s), 0.3 * length * s ** 2], axis=1)
    return T


def world_to_camera(T_wc: np.ndarray, X_w: np.ndarray) -> np.ndarray:
    """World points (P,3) in the camera frame of pose T_wc."""
    return (X_w - T_wc[:3, 3]) @ T_wc[:3, :3]

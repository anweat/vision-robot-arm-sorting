"""dofbot_kinematics on arrays: many poses at once, the same numbers (rounding included) as one at a time.

`q` is (..., 4) or wider, servo degrees; everything returned has the same leading shape. Looking for a view tries tens
of thousands of poses; pose by pose that took 1.3 s a look (2026-12-10)."""
from __future__ import annotations

import numpy as np

import dofbot_kinematics as kin


def _planar(q: np.ndarray):
    """(p2, p3, p4) forward-from-vertical angles of upper arm, forearm, wrist link; yaw. Radians."""
    p2 = np.radians(90 - q[..., 1])
    p3 = p2 + np.radians(90 - q[..., 2])
    p4 = p3 + np.radians(90 - q[..., 3])
    return p2, p3, p4, np.radians(q[..., 0] - 90)


def forward(q) -> dict[str, np.ndarray]:
    """servo5 and tip (..., 3) in metres, tip_pitch_deg (...): kin.forward."""
    q = np.asarray(q, float)
    p2, p3, p4, yaw = _planar(q)
    r = kin.UPPER_ARM * np.sin(p2) + kin.FOREARM * np.sin(p3) + kin.WRIST_TO_SERVO5 * np.sin(p4)
    z = kin.BASE_TO_SHOULDER + kin.UPPER_ARM * np.cos(p2) + kin.FOREARM * np.cos(p3) + kin.WRIST_TO_SERVO5 * np.cos(p4)

    def at(r, z):
        return np.round(np.stack([-r * np.sin(yaw), r * np.cos(yaw), z], axis=-1), 4)
    return dict(servo5=at(r, z), tip=at(r + kin.GRIPPER * np.sin(p4), z + kin.GRIPPER * np.cos(p4)),
                tip_pitch_deg=np.round(np.degrees(p4), 1))


def mount_pose(q) -> np.ndarray:
    """(..., 4, 4): kin.camera_mount_pose, the servo-5 frame with J5 held at 90."""
    q = np.asarray(q, float)
    _, _, p4, yaw = _planar(q)
    cy, sy, c4, s4, zero = np.cos(yaw), np.sin(yaw), np.cos(p4), np.sin(p4), np.zeros_like(yaw)
    out = np.zeros(q.shape[:-1] + (4, 4))
    out[..., :3, 0] = np.stack([cy, sy, zero], axis=-1)                  # x: the pitch-joint axis
    out[..., :3, 1] = np.stack([-sy * c4, cy * c4, -s4], axis=-1)        # y = z cross x, turned by the base
    out[..., :3, 2] = np.stack([-sy * s4, cy * s4, c4], axis=-1)         # z: along the last link
    out[..., :3, 3] = forward(q)["servo5"]
    out[..., 3, 3] = 1.0
    return out

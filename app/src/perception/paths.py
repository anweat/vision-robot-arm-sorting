"""May the arm go straight from one pose to another while it looks around: the platform, the table, the things on it.

The rules are console_grasp.check_path's (the fingers as points along the last link), on arrays: planning the views
for stacked blocks checks hundreds of moves past some thirty boxes, 40 ms each point by point. Grasping and placing
go by planning/checks.py, with the gripper's real shape."""
from __future__ import annotations

import json
import math
from dataclasses import dataclass, field, replace
from pathlib import Path

import numpy as np

import dofbot_kinematics as kin
import fk_batch
import platform_model
import workspace
from params import compute

ROOT = Path(__file__).resolve().parents[2]
_P = compute.perception("paths")   # doc 55 参5: config/perception.json, site file overrides
HIGH_LEG = [90, 125, 0, 0]       # raised and leaning forward (the first field-scan view): the way over the bins
OBSTACLE_MARGIN = _P["obstacle_margin"]   # the fingers keep this far from a bin wall; a bin standing 1-2 mm off its seat is nothing next to it
FINGER_POINTS = _P["finger_points"]       # the fingers start this far past the servo-5 axis (a gripper-servo housing is higher still)


def _finger_points() -> np.ndarray:
    """(P, 3) in the servo-5 frame: along the last link, +-1.5 cm across it both ways (J5 is not known here)."""
    out = []
    for a in range(9):
        along = FINGER_POINTS + (kin.GRIPPER - FINGER_POINTS) * a / 8
        out += [(0, 0, along)] + [(u, 0, along) for u in (-0.015, 0.015)] + [(0, u, along) for u in (-0.015, 0.015)]
    return np.array(out)


_FINGERS = _finger_points()


def _line(a, b, samples: int) -> np.ndarray:
    a, b = np.asarray(a[:4], float), np.asarray(b[:4], float)
    return a + (b - a) * np.arange(samples + 1)[:, None] / samples


@dataclass(frozen=True)
class Refusal:
    kind: str           # "platform" | "obstacle" | "table"
    reason: str


@dataclass(frozen=True)
class Guard:
    """What a move must keep clear of. `obstacles`: oriented boxes in the base frame, (2x2 rotation, centre xyz, half
    size xyz)."""
    table_z: float
    keep_out: dict
    obstacles: list = field(default_factory=list)

    @classmethod
    def from_limits(cls, limits: dict | None = None, obstacles=()) -> "Guard":
        limits = limits or json.loads((ROOT / "config" / "arm_limits.json").read_text(encoding="utf-8"))
        return cls(limits["keep_out"]["table_surface_z_m"], workspace.load_keep_out(limits), list(obstacles))

    def plus(self, obstacles) -> "Guard":
        return replace(self, obstacles=list(self.obstacles) + list(obstacles))

    def platform_clearance(self, q) -> np.ndarray:
        """(...) metres out of the platform for poses (..., 4), less its margin: workspace.platform_clearance."""
        cfg, q = self.keep_out, np.asarray(q, float)
        fk = fk_batch.forward(q)
        pitch = np.radians(fk["tip_pitch_deg"])[..., None, None]
        r5, z5 = np.hypot(fk["servo5"][..., 0], fk["servo5"][..., 1])[..., None, None], fk["servo5"][..., 2][..., None, None]
        back = cfg["servo_back_m"]
        a = (-back + (kin.GRIPPER + back) * np.arange(41) / 40)[:, None]
        w = np.where(a <= cfg["servo_length_m"], cfg["servo_half_width_m"], cfg["finger_half_width_m"])
        across = w * np.array([-1.0, 0.0, 1.0])
        r = r5 + a * np.sin(pitch) + across * np.cos(pitch)
        z = z5 + a * np.cos(pitch) - across * np.sin(pitch)
        dr, dz = r - cfg["platform_radius_m"], z - cfg["platform_min_z_m"]
        worst = np.where((dr > 0) & (dz > 0), np.hypot(dr, dz), np.maximum(dr, dz)).min(axis=(-1, -2))
        square = cfg.get("platform_square") if cfg["platform_shape"] == "rounded_square" else None
        if square is not None:
            square = dict(square, top_z_m=cfg["platform_min_z_m"])
            yaw = np.radians(q[..., 0] - 90.0)[..., None, None]
            depth = platform_model.depth(-r * np.sin(yaw), r * np.cos(yaw), z, square)
            worst = np.minimum(worst, -depth.max(axis=(-1, -2)))
        return worst - cfg["platform_margin_m"]

    def obstacle_depth(self, q) -> np.ndarray:
        """(...) metres the fingers' deepest point is inside an obstacle grown by OBSTACLE_MARGIN; 0 when clear."""
        q = np.asarray(q, float)
        if not self.obstacles:
            return np.zeros(q.shape[:-1])
        pose = fk_batch.mount_pose(q)
        p = np.einsum("...ij,pj->...pi", pose[..., :3, :3], _FINGERS) + pose[..., None, :3, 3]
        rot = np.array([np.asarray(o[0], float) for o in self.obstacles])
        d = p[..., None, :] - np.array([o[1] for o in self.obstacles], float)
        half = np.array([o[2] for o in self.obstacles], float)
        local = np.stack([rot[:, 0, 0] * d[..., 0] + rot[:, 1, 0] * d[..., 1],
                          rot[:, 0, 1] * d[..., 0] + rot[:, 1, 1] * d[..., 1], d[..., 2]], axis=-1)
        return np.maximum((half + OBSTACLE_MARGIN - np.abs(local)).min(axis=-1).max(axis=(-1, -2)), 0.0)

    def refusal(self, a, b) -> Refusal | None:
        """Why the arm may not go straight from a to b (J1-J4), or None. The tip may not dip below both ends by more
        than 5 mm, nor come within 1 cm of the table; the gripper may not enter the platform or an obstacle (a start
        already inside may only move out)."""
        plat = self.platform_clearance(_line(a, b, 30))
        if plat.min() < 0 and plat.min() < plat[0] - 1e-9:
            return Refusal("platform", f"path enters the platform keep-out by {-plat.min()*100:.1f} cm; refused")
        if self.obstacles:
            depth = self.obstacle_depth(_line(a, b, 20))
            if depth.max() > 0 and depth.max() > depth[0] + 1e-9:
                return Refusal("obstacle", f"path puts the fingers {depth.max()*100:.1f} cm into a bin's keep-out; refused")
        z = fk_batch.forward(_line(a, b, 40))["tip"][:, 2]
        low, ends = z.min(), min(z[0], z[-1])
        # a path may start or end low (a grip pose is 1-2 cm above the table); it may not dip in between
        # the destination may not be at or below the table; the start may (after a sag or a power cycle)
        if z[-1] < self.table_z + 0.005 or low < ends - 0.005 or (low < self.table_z + 0.01 and low < ends - 0.001):
            return Refusal("table", f"path dips to tip z {low*100:.1f} cm; refused (ends {z[0]*100:.1f} / {z[-1]*100:.1f})")
        return None

    def passable(self, a, b) -> bool:
        """Straight, or round over HIGH_LEG as move_to takes it when something on the table is in the way."""
        why = self.refusal(a, b)
        if why is None or why.kind != "obstacle":
            return why is None
        here = a
        for leg in ([a[0], *HIGH_LEG[1:]], [b[0], *HIGH_LEG[1:]], list(b)):
            if self.refusal(here, leg) is not None:
                return False
            here = leg
        return True


def bearing_deg(x: float, y: float) -> float:
    """J1 that points the arm at (x, y)."""
    return 90 + math.degrees(math.atan2(-x, y))

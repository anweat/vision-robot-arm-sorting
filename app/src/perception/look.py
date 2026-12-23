"""The pose that shows one block whole, for the silhouette fit (from console_grasp.look_pose, 2026-12-10)."""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np

import fk_batch
from camera_model import ArmCamera
from map_registration import load_intrinsics
from params import compute

from .paths import Guard, bearing_deg

ROOT = Path(__file__).resolve().parents[2]
BLOCK = compute.block_side_m()   # doc 55 参4: one definition, motion_planning.json block_side_m
_P = compute.perception("look")   # doc 55 参5: config/perception.json, site file overrides
MARGIN_PX = _P["margin_px"]       # the whole cube (all 8 corners) inside the frame by this much
SIZE_PX = (110, 420)    # its projected box diagonal: big enough for the outline (the frame rule keeps it whole)
TIP_ABOVE_M = _P["tip_above_m"]   # the closed-finger tip stays this high over the table at a look pose (block top + 1 cm)
CAM_ABOVE_M = _P["cam_above_m"]   # and the camera this high
LOWEST_DEG = _P["lowest_deg"]     # J3/J4 as low as the console's limits (arm_limits.json, doc 32 §1.1); a block ~13 cm
                        # from the base is only seen whole with J4 at -5 to -10, so below 0 costs 8 px a degree


def ranked(x: float, y: float, current, table_z: float, j1_limits=None) -> np.ndarray:
    """(N, 4) whole-degree J1-J4 that show the whole block at base (x, y), best first; moves not checked.

    Before 2026-11-20 only J1 and J2 (95-125, J3 = J4 = 5 as in observe_v1) were searched with the block's top
    centre kept 80 px off the border: a block near the base then stayed cut by the bottom of the frame (the
    camera sits 5.7 cm off the tool axis), and the ROI fit, which needs the whole outline, had nothing (doc 39
    §7). Now J2-J4 are searched too; every cube corner must be in frame, the cube a usable size, the fingers and
    the camera well above the table, J3/J4 below 0 only when nothing else shows it."""
    if j1_limits is None:
        j1_limits = json.loads((ROOT / "config" / "arm_limits.json").read_text(encoding="utf-8"))["soft_limits_deg"]["1"]
    k, _ = load_intrinsics()
    cam = ArmCamera().cam2grip
    bearing = round(bearing_deg(x, y))
    j1 = [j for j in range(bearing - 12, bearing + 13, 3) if j1_limits[0] <= j <= j1_limits[1]]
    low = np.arange(LOWEST_DEG, 61, 5)
    q = np.stack(np.meshgrid(j1, np.arange(70, 131, 5), low, low, indexing="ij"), axis=-1).reshape(-1, 4)
    if not len(q):
        return q
    tip_z = fk_batch.forward(q)["tip"][:, 2]
    pose = fk_batch.mount_pose(q) @ cam
    keep = (tip_z >= table_z + TIP_ABOVE_M) & (pose[:, 2, 3] >= table_z + CAM_ABOVE_M)
    q, pose = q[keep], pose[keep]
    h = BLOCK / 2
    points = np.array([[x + sx * h, y + sy * h, table_z + sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (0.0, BLOCK)]
                      + [[x, y, table_z + BLOCK]])                      # the cube's corners, then its top's middle
    p = np.einsum("nji,npj->npi", pose[:, :3, :3], points - pose[:, None, :3, 3])
    z = np.where(p[..., 2] > 0.05, p[..., 2], np.nan)
    with np.errstate(invalid="ignore"):
        u, v = k[0, 0] * p[..., 0] / z + k[0, 2], k[1, 1] * p[..., 1] / z + k[1, 2]
        u0, u1, v0, v1 = u[:, :8].min(1), u[:, :8].max(1), v[:, :8].min(1), v[:, :8].max(1)
        size = np.hypot(u1 - u0, v1 - v0)
        ok = ((u0 >= MARGIN_PX) & (v0 >= MARGIN_PX) & (u1 <= 640 - MARGIN_PX) & (v1 <= 480 - MARGIN_PX)
              & (size >= SIZE_PX[0]) & (size <= SIZE_PX[1]))
    q, u, v = q[ok], u[ok, 8], v[ok, 8]
    cost = (np.hypot(u - 320, v - 240) + 0.2 * np.abs(q - np.asarray(current[:4], float)).sum(1)
            + 8 * np.maximum(0, -q[:, 1:]).sum(1))          # under 0: allowed by the console, used only when needed
    return q[np.argsort(cost, kind="stable")]


def look_pose(x: float, y: float, current, guard: Guard, j1_limits=None) -> list[int] | None:
    """The best pose the arm can go straight to from `current`, or None."""
    for q in ranked(x, y, current, guard.table_z, j1_limits):
        if guard.refusal(current, q) is None:
            return [int(v) for v in q]
    return None

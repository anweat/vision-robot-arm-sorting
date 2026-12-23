"""From the views of a scan to a scene: map registration, orthophotos, cubes.

Map registration: each view that sees >= 3 markers gives base_T_map = (FK + hand-eye camera) @ (marker
PnP); the median over views is the map placement for this run (no touching needed: camera-only positions
matched the touch calibration to 1.4 mm, docs/05 2026-09-25). Each view's camera pose in the map comes
from its own markers when it sees >= 2, else from FK + hand-eye + the registered placement.

Orthophotos: the views resampled onto a horizontal plane in map coordinates at 1 mm/px, blended with
weights that fall to zero at the image border. On the plane of the block tops (z = 3 cm) a top face is
an undistorted 30 x 30 mm square wherever it was seen; the table plane (z = 0) is compared with the
rendered map to find what is not paper.

    python3 -m perception.scan data/runs/pipeline/<run>     # writes ortho_*.png and scene.json there
"""
from __future__ import annotations

import collections
import hashlib
import json
import math
import sys
import threading
from pathlib import Path

import cv2
import numpy as np

from camera_model import ArmCamera  # noqa: E402
from map_registration import CameraPose, TableMap, detect_markers, load_intrinsics, solve_camera_pose  # noqa: E402
from params import compute  # noqa: E402

MM = 0.001
X_RANGE = (-0.16, 0.16)       # map metres covered by the orthophotos (the A4 map is +-0.1485 x 0..0.21)
Y_RANGE = (-0.01, 0.22)
BLOCK = compute.block_side_m()   # doc 55 参4: one definition, motion_planning.json block_side_m
# How each view's camera pose is found (doc 34 §9): "bundle" -- the map placement and all views solved together
# from every code corner, the servo pose as a prior (spatial/view_bundle.py); "pnp" -- the median of per-view
# placements, then each view from its own codes when >= 2, else forward kinematics (before 2026-11-20).
POSES = "bundle"
_P = compute.perception("scan")   # doc 55 参5: config/perception.json, site file overrides
FALSE_CODE_PX = _P["false_code_px"]     # a code this far from where the servos say it should show, next to one that is in its place, is
                        # a pattern on a block read as a code. Real codes were within 70 px in 28 scans; a false 37 on a
                        # block's sticker was 260-290 px off and moved its view by 12 cm (simulator, 2026-12-10)
FK_VIEW_WEIGHT = _P["fk_view_weight"]   # blending weight of a view placed by forward kinematics alone (~4 mm off) next to one
                        # placed by its codes (~0.4-1.3 mm): it still fills what no other view sees


def to_matrix(r: np.ndarray, t: np.ndarray) -> np.ndarray:
    m = np.eye(4)
    m[:3, :3], m[:3, 3] = r, t
    return m


class Memory:
    """The last results by what they were made from. One round asks for the same scan's scene up to four times (after
    the field views, after the close views, at locate, for the height views), each a second or more on the computer and
    several on the board. Only complete inputs go into a key (picture contents, readbacks, map, settings), so a hit is
    the same computation, not a guess."""

    def __init__(self, size: int):
        self.size, self._kept, self._lock = size, collections.OrderedDict(), threading.Lock()

    def get(self, key, make):
        with self._lock:
            if key in self._kept:
                self._kept.move_to_end(key)
                return self._kept[key]
        value = make()
        with self._lock:
            self._kept[key] = value
            while len(self._kept) > self.size:
                self._kept.popitem(last=False)
        return value


PICTURES = Memory(400)       # codes and detector boxes, per picture
SCANS = Memory(8)            # registrations and scenes, per set of views


class Scan:
    """`run`: a folder with views.json and its pictures; or `views` ({image: BGR array, readback, ...}) themselves.
    `table`: the printed map, else the one this run works on (params.compute, doc 55 参2)."""

    def __init__(self, run: Path | None = None, views: list[dict] | None = None, table: TableMap | None = None):
        if views is None:
            self.run = Path(run)
            self.views = json.loads((self.run / "views.json").read_text())
            self.images = [cv2.imread(str(self.run / v["image"])) for v in self.views]
        else:
            self.run = None
            self.images = [v["image"] for v in views]
            self.views = [dict(v, image=v.get("name", f"view_{i:02d}")) for i, v in enumerate(views)]
        self.table = table or TableMap()
        self.k, self.dist = load_intrinsics()
        self.cam = ArmCamera()
        sheet = json.dumps([{i: c.tolist() for i, c in self.table.layout.items()}, self.table.offset.tolist()])
        self.pictures = [hashlib.sha1(img.tobytes()).hexdigest() for img in self.images]
        self.key = hashlib.sha1(json.dumps([self.pictures, self.views, sheet, POSES], sort_keys=True,
                                           default=str).encode()).hexdigest()
        self.markers = [PICTURES.get(("markers", sheet, key), lambda img=img: detect_markers(img, self.table.layout))
                        for key, img in zip(self.pictures, self.images)]

    # ------------------------------------------------------------------ registration
    def register(self) -> dict:
        """Where the map lies: `base_T_map` and `registration`, from all views together."""
        self.registration, self.base_T_map, self._bundle = SCANS.get(("register", self.key), self._register)
        return self.registration

    def _register(self) -> tuple:
        self._bundle = None
        self._register_views()
        return self.registration, self.base_T_map, self._bundle

    def _register_views(self) -> dict:
        """base_T_map per view (>= 3 markers), and their median. Map v3 leaves out the codes under two bins,
        and blocks stand on others: when no view shows 3 codes, views with 2 are used (two codes give 8
        coplanar points, which the pose solves; it is only less well conditioned)."""
        base_T_map0 = to_matrix(np.eye(3), self.table.offset)
        per_view = []
        for need in (3, 2):
            for v, m in zip(self.views, self.markers):
                if len(m) < need:
                    continue
                base_T_cam = self.cam.base_T_cam(v["readback"])
                prior = (np.linalg.inv(base_T_map0) @ base_T_cam)[:3, 3]
                pose = solve_camera_pose(m, self.table, self.k, self.dist, prior_centre=prior)
                if pose is None or pose.reprojection_px > 2.5:
                    continue
                per_view.append(dict(image=v["image"], markers=sorted(m), reproj_px=round(pose.reprojection_px, 2),
                                     base_T_map=base_T_cam @ to_matrix(pose.R, pose.t)))
            if per_view:
                break
        if not per_view and POSES == "bundle" and any(self.markers):
            per_view = []                    # the bundle needs no view with 2 codes: start from the calibrated map
        elif not per_view:
            raise RuntimeError("no view sees 2 markers: cannot register the map")
        if not per_view:
            return self._bundle_register(base_T_map0)
        t = np.array([p["base_T_map"][:3, 3] for p in per_view])
        yaw = np.array([math.atan2(p["base_T_map"][1, 0], p["base_T_map"][0, 0]) for p in per_view])
        median_t, median_yaw = np.median(t, axis=0), float(np.median(yaw))
        self.base_T_map = to_matrix(np.array([[math.cos(median_yaw), -math.sin(median_yaw), 0],
                                              [math.sin(median_yaw), math.cos(median_yaw), 0], [0, 0, 1]]), median_t)
        self.registration = dict(
            views=len(per_view), map_origin_base_cm=(median_t * 100).round(2).tolist(),
            yaw_deg=round(math.degrees(median_yaw), 2),
            spread_cm=(t.std(axis=0) * 100).round(2).tolist(),
            per_view=[dict(image=p["image"], markers=p["markers"], reproj_px=p["reproj_px"],
                           origin_cm=(p["base_T_map"][:3, 3] * 100).round(2).tolist()) for p in per_view])
        if POSES == "bundle":
            return self._bundle_register(self.base_T_map)
        return self.registration

    def _bundle_register(self, start: np.ndarray) -> dict:
        """Every view's pose in the map solved together (spatial/view_bundle.py), from `start`.

        The map placement in the base frame stays the median of `register` (or the calibrated one): it is the
        placement forward kinematics agrees with on average, which is what a grasp computed through forward
        kinematics needs; the bundle's own placement and shared bias are recorded for the record only."""
        import view_bundle
        res = view_bundle.solve([self.cam.base_T_cam(v["readback"]) for v in self.views], self._true_codes(start), self.table,
                                self.k, self.dist, start)
        self._bundle = res
        self.base_T_map = start
        t, yaw = start[:3, 3], math.atan2(start[1, 0], start[0, 0])
        bt = res.base_T_map[:3, 3]
        before = getattr(self, "registration", None) or {}
        self.registration = dict(
            method="bundle", views=before.get("views", 0), map_origin_base_cm=(t * 100).round(2).tolist(),
            yaw_deg=round(math.degrees(yaw), 2), spread_cm=before.get("spread_cm", [0.0, 0.0, 0.0]),
            bundle=dict(res.stats, origin_cm=(bt * 100).round(2).tolist(),
                        yaw_deg=round(math.degrees(math.atan2(res.base_T_map[1, 0], res.base_T_map[0, 0])), 2)),
            per_view=[dict(image=v["image"], markers=u, reproj_px=None if math.isnan(r) else round(r, 2), correction=c)
                      for v, u, r, c in zip(self.views, res.used, res.reprojection_px, res.corrections)])
        return self.registration

    def _true_codes(self, base_T_map: np.ndarray) -> list[dict]:
        """The codes of each view without the false ones (FALSE_CODE_PX). A view with every code out of place has a
        wrong readback, not false codes (2026-11-06, one view in each of 4 scans): its codes stay."""
        out = []
        for v, m in zip(self.views, self.markers):
            cam_T_map = np.linalg.inv(self.cam.base_T_cam(v["readback"])) @ base_T_map
            off = {}
            for i, seen in m.items():
                at = cam_T_map @ np.append(self.table.layout[i].mean(axis=0), [0.0, 1.0])
                uv = cv2.projectPoints(at[:3].reshape(1, 1, 3), np.zeros(3), np.zeros(3), self.k, self.dist)[0].ravel()
                off[i] = math.inf if at[2] <= 0 else float(np.linalg.norm(uv - seen.mean(axis=0)))
            true = {i: c for i, c in m.items() if off[i] <= FALSE_CODE_PX}
            out.append(true or m)
        return out

    def camera_poses(self) -> list[CameraPose]:
        """map -> camera for each view: from the bundle (POSES "bundle"), else its own markers when >= 2, else
        FK + hand-eye + registration."""
        if getattr(self, "_bundle", None) is not None:
            # views with codes from the bundle (held-out codes on the real scans: 1 code 3.9 -> 1.3 mm, 2 codes
            # 0.7 -> 0.4 mm median, doc 34 §9); views without from forward kinematics on the median placement,
            # which did better for them than the bundle's shared bias (3.8 vs 4.0 mm)
            self.poses, self.view_weight = [], []
            for v, used, pose in zip(self.views, self._bundle.used, self._bundle.poses):
                if used:
                    self.poses.append(pose)
                    self.view_weight.append(1.0)
                else:
                    fk = np.linalg.inv(self.cam.base_T_cam(v["readback"])) @ self.base_T_map
                    self.poses.append(CameraPose(fk[:3, :3], fk[:3, 3], [], float("nan")))
                    self.view_weight.append(FK_VIEW_WEIGHT)
            return self.poses
        poses = []
        for v, m in zip(self.views, self.markers):
            fk = np.linalg.inv(self.cam.base_T_cam(v["readback"])) @ self.base_T_map   # cam_T_map
            pose = None
            if len(m) >= 2:
                pose = solve_camera_pose(m, self.table, self.k, self.dist, prior_centre=-fk[:3, :3].T @ fk[:3, 3])
                if pose is not None and pose.reprojection_px > 2.5:
                    pose = None
            poses.append(pose if pose is not None else CameraPose(fk[:3, :3], fk[:3, 3], [], float("nan")))
        self.poses = poses
        self.view_weight = [1.0] * len(poses)
        return poses

    # ------------------------------------------------------------------ orthophotos
    def ortho(self, z: float, margin_px: int = 20) -> tuple[np.ndarray, np.ndarray]:
        """(image, weight) of all views resampled on the plane Z = z (map metres) at 1 mm/px.
        Row 0 is the far edge (largest y), so the image looks like the map seen from above."""
        xs = np.arange(X_RANGE[0], X_RANGE[1], MM)
        ys = np.arange(Y_RANGE[1], Y_RANGE[0], -MM)
        gx, gy = np.meshgrid(xs, ys)
        pts = np.column_stack([gx.ravel(), gy.ravel(), np.full(gx.size, z)])
        acc = np.zeros(gx.shape + (3,), np.float64)
        wsum = np.zeros(gx.shape, np.float64)        # coverage: how well the point was seen at all
        bsum = np.zeros(gx.shape, np.float64)        # blending: a view placed by forward kinematics counts less
        for img, pose, vw in zip(self.images, self.poses, getattr(self, "view_weight", None) or [1.0] * len(self.poses)):
            cam_pts = pts @ pose.R.T + pose.t
            front = cam_pts[:, 2] > 0.02
            uv = pose.project(pts, self.k, self.dist).astype(np.float32)
            u, v = uv[:, 0].reshape(gx.shape), uv[:, 1].reshape(gx.shape)
            h, w = img.shape[:2]
            edge = np.minimum.reduce([u, v, w - 1 - u, h - 1 - v])
            weight = np.clip((edge - margin_px) / 60.0, 0, 1) * front.reshape(gx.shape)
            sample = cv2.remap(img, u, v, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT)
            acc += sample.astype(np.float64) * (weight * vw)[..., None]
            wsum += weight
            bsum += weight * vw
        out = (acc / np.maximum(bsum, 1e-6)[..., None]).clip(0, 255).astype(np.uint8)
        return out, wsum

    def foreground(self, z: float, margin_px: int = 20) -> np.ndarray:
        """0..1 on the plane Z = z: the weighted share of views in which the point is not paper (the
        class-agnostic map-difference mask of each view, map_difference.object_mask)."""
        import map_difference as md
        xs = np.arange(X_RANGE[0], X_RANGE[1], MM)
        ys = np.arange(Y_RANGE[1], Y_RANGE[0], -MM)
        gx, gy = np.meshgrid(xs, ys)
        pts = np.column_stack([gx.ravel(), gy.ravel(), np.full(gx.size, z)])
        acc = np.zeros(gx.shape)
        wsum = np.zeros(gx.shape)
        for img, pose, vw in zip(self.images, self.poses, getattr(self, "view_weight", None) or [1.0] * len(self.poses)):
            mask, _, _ = md.object_mask(img, pose, self.k, self.dist, self.table.layout)
            uv = pose.project(pts, self.k, np.zeros(5)).astype(np.float32)      # the mask is undistorted
            u, v = uv[:, 0].reshape(gx.shape), uv[:, 1].reshape(gx.shape)
            h, w = img.shape[:2]
            edge = np.minimum.reduce([u, v, w - 1 - u, h - 1 - v])
            front = ((pts @ pose.R.T + pose.t)[:, 2] > 0.02).reshape(gx.shape)
            weight = np.clip((edge - margin_px) / 60.0, 0, 1) * front * vw
            acc += cv2.remap(mask.astype(np.float32) / 255, u, v, cv2.INTER_LINEAR, borderValue=0) * weight
            wsum += weight
        return acc / np.maximum(wsum, 1e-6)       # a share: the weights cancel where only one kind of view saw it

    @staticmethod
    def to_px(x: float, y: float) -> tuple[float, float]:
        return (x - X_RANGE[0]) / MM, (Y_RANGE[1] - y) / MM

    @staticmethod
    def to_map(col: float, row: float) -> tuple[float, float]:
        return X_RANGE[0] + col * MM, Y_RANGE[1] - row * MM


def main() -> None:
    run = Path(sys.argv[1])
    scan = Scan(run)
    reg = scan.register()
    print("registration:", json.dumps({k: v for k, v in reg.items() if k != "per_view"}))
    for p in reg["per_view"]:
        print("  ", p)
    scan.camera_poses()
    for name, z in (("table", 0.0), ("top", BLOCK)):
        img, w = scan.ortho(z)
        img[w < 1e-3] = (40, 40, 40)
        cv2.imwrite(str(run / f"ortho_{name}.png"), img)
    print("wrote", run / "ortho_table.png", run / "ortho_top.png")


if __name__ == "__main__":
    main()

"""Camera-only sorting pipeline: scan -> register the map -> find cubes -> classify -> grasp and place.

    python3 src/pipeline/run.py                      # scan now, plan, sort (moves the arm; operator watching)
    python3 src/pipeline/run.py --scan <run_dir>     # reuse a scan
    python3 src/pipeline/run.py --dry-run            # scan + plan only; writes scene.json and scene.png

The map is registered from this scan (no touching, no phone). Cube centre and yaw come from the top-plane
orthophoto (src/pipeline/cubes.py); category from the official 3-class model (its detections from the scan
views, projected onto the top plane) when confident and consistent with the top colour, else the colour
(src/tasks/sort_blocks.resolve). The motion reuses the verified console stages (hover, grasp, put) with
the plan made from the scan instead of a close look.

With --bins the targets are the physical acrylic bins (config/bins_acrylic_v1.json) instead of map codes: each
bin is found from its own stickers in extra views (field_scan.scan_bins), a block is carried over its bin's
opening and let go from above the rim, into the next free slot (config/sorting.json "bins").
"""
from __future__ import annotations

import argparse
import json
import math
import os
import random
import sys
import time
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
for sub in ("pipeline", "tasks", "tools", "spatial", "vision"):
    sys.path.insert(0, str(ROOT / "src" / sub))

import console_grasp as G  # noqa: E402
import cubes as C  # noqa: E402
import bins as B  # noqa: E402
import scene as S  # noqa: E402
import scramble as SCR  # noqa: E402
import sort_blocks as SB  # noqa: E402
from block_detector import hue_label  # noqa: E402

sys.path.insert(0, str(ROOT / "src" / "adapters"))
try:                                        # 声光只在板上有；没有 Arm_Lib 时静默降级
    import feedback as FB
    FEEDBACK = FB.Feedback()
except Exception:                           # noqa: BLE001
    FB, FEEDBACK = None, None


COLOURS = ("red", "green", "blue", "yellow")
DET_MERGE_CM = 2.5       # detections of one block from different views land within this on the mid plane
DET_MIN_CONF = 0.4
# 2026-12-04：类别改为按视角投票。领先类至少占这么多视角、且有这么多视角看过，才算定论；
# 达不到就判“类别不确定”（不再兜底成 other），避免 0.22 的弱判直接进桶。
CLASS_VOTE_SHARE = 0.6
CLASS_VOTE_MIN_VIEWS = 2
CLASS_MIN_CONF = 0.35
DET_STRONG_SHARE = 0.6   # the leading category's share of the summed confidences
DET_STRONG_SUM = 0.8
DET_CUT_MERGE_CM = 3.5   # a box cut by the image border casts its centre off the block's
DET_SAME_BLOCK_CM = 3.0  # a cluster this near an outline-found block is that block
DET_SINGLE_VIEW_CONF = 0.75
ORTHO_AGREE_CM = 1.2     # else the orthophoto square latched onto a side face (blue, 2.1 cm off, 2026-09-25)
MIN_SEPARATION_CM = 3.2  # two 3 cm blocks cannot be nearer; a nearer pair is one block smeared on the plane
SMEAR_CM = 5.0           # an outline with no detection this near a detected block is that block's own side


def top_colour(top: np.ndarray, cube: dict) -> tuple[str | None, float]:
    """Dominant saturated hue inside the inner 60 % of the top face, or None for a white/sticker top."""
    mask = np.zeros(top.shape[:2], np.uint8)
    k = C.square_kernel(cube["yaw_deg"], C.SIDE_PX * 0.6)
    h = k.shape[0] // 2
    r0, c0 = cube["row"] - h, cube["col"] - h
    if r0 < 0 or c0 < 0 or r0 + k.shape[0] > mask.shape[0] or c0 + k.shape[1] > mask.shape[1]:
        return None, 0.0
    mask[r0:r0 + k.shape[0], c0:c0 + k.shape[1]] = (k > 0).astype(np.uint8)
    hsv = cv2.cvtColor(top, cv2.COLOR_BGR2HSV)
    inside = hsv[mask > 0]
    # V > 35: the green top reads V ~50 in the folded near views (2026-09-25); paper and shadows stay out on S
    saturated = inside[(inside[:, 1] > 90) & (inside[:, 2] > 35)]
    share = len(saturated) / max(1, len(inside))
    if share < 0.4:
        # 2026-12-04 实机：贴纸贴在顶面中心时，中心 60% 全是贴纸（share 0.0–0.2），块自己的颜色在
        # 贴纸外围那一圈。这里回退到 0.62–0.95 的环形区域再判一次。
        ring = (C.square_kernel(cube["yaw_deg"], C.SIDE_PX * 0.95)
                - C.square_kernel(cube["yaw_deg"], C.SIDE_PX * 0.62))
        if ring.shape == k.shape:
            rm = np.zeros(top.shape[:2], np.uint8)
            rm[r0:r0 + ring.shape[0], c0:c0 + ring.shape[1]] = (ring > 0).astype(np.uint8)
            ring_px = hsv[rm > 0]
            ring_sat = ring_px[(ring_px[:, 1] > 90) & (ring_px[:, 2] > 35)]
            ring_share = len(ring_sat) / max(1, len(ring_px))
            if ring_share >= 0.4:
                inside, share = ring_px, ring_share
                saturated = ring_sat
        if share < 0.4:
            # 贴纸几乎盖满整个顶面时（2026-12-04 蓝色块：share 0.0–0.2），仍可读“少而一致”的块体颜色：
            # 饱和像素占比 ≥12% 且色相集中（IQR ≤ 20°）就采信，否则放弃。
            if share >= 0.12 and len(saturated) >= 8:
                h = np.sort(saturated[:, 0].astype(float))
                q1, q3 = h[int(0.25 * (len(h) - 1))], h[int(0.75 * (len(h) - 1))]
                if q3 - q1 > 20:
                    return None, round(share, 2)
            else:
                return None, round(share, 2)
    hues = saturated[:, 0].astype(float)
    if np.mean((hues < 12) | (hues > 165)) > 0.5:
        hues = np.where(hues < 90, hues + 180, hues)
    label = hue_label(float(np.median(hues)) % 180)
    return (label if label in COLOURS else None), round(share, 2)


def side_colour(scan: S.Scan, cube: dict) -> tuple[str | None, float]:
    """The block body colour from the detection boxes' side bands, voted over the views.

    A block whose top is covered by its sticker shows no colour on the top face at all, but the body is
    visible around the sticker. Sampling the whole border ring pulls in the table and neighbouring blocks
    (2026-12-04: hue IQR 85 deg), so only the four side bands are used -- no corners -- and the colour is the
    dominant saturated hue cluster: it must hold at least half of the saturated pixels and 40 pixels.
    """
    votes: dict[str, float] = {}
    for b in (cube.get("detector") or {}).get("boxes") or []:
        vi = b.get("view")
        if not isinstance(vi, int) or vi >= len(scan.images):
            continue
        img = scan.images[vi]
        if img is None:
            continue
        x0, y0, x1, y1 = (int(round(v)) for v in b["bbox"])
        crop = img[max(0, y0):y1, max(0, x0):x1]
        h, w = crop.shape[:2]
        if crop.size == 0 or min(h, w) < 12:
            continue
        # 中环：离框中心 0.30–0.50（归一化）的一圈。中心是贴纸、四边是背景与邻块，
        # 只有这一圈稳定落在块体上（2026-12-04 蓝色块：边带串到绿块，中环是蓝的）。
        yy, xx = np.mgrid[0:h, 0:w]
        nx = (xx - (w - 1) / 2) / max(1.0, w / 2)
        ny = (yy - (h - 1) / 2) / max(1.0, h / 2)
        rad = np.sqrt(nx * nx + ny * ny)
        mask = ((rad >= 0.30) & (rad <= 0.50)).astype(np.uint8)
        if mask.sum() < 30:
            continue
        hsv = cv2.cvtColor(crop, cv2.COLOR_BGR2HSV)
        px = hsv[mask > 0]
        sat = px[(px[:, 1] > 90) & (px[:, 2] > 35)]
        if len(sat) < 60:
            continue
        hues = sat[:, 0].astype(float)
        hist, edges = np.histogram(hues, bins=36, range=(0, 180))
        best = int(np.argmax(hist))
        if hist[best] < 40 or hist[best] / max(1, len(hues)) < 0.5:
            continue
        centre = (edges[best] + edges[best + 1]) / 2
        label = hue_label(float(centre))
        if label in COLOURS:
            votes[label] = votes.get(label, 0.0) + hist[best]
    if not votes:
        return None, 0.0
    label = max(votes, key=votes.get)
    return label, round(votes[label] / sum(votes.values()), 2)


def official_on_cubes(scan: S.Scan, cubes: list[dict]) -> None:
    """Attach the official 3-class sticker, voted over the views (2026-12-04: one view often misses it).

    A detection counts for the cube whose centre its box centre lands within 2.5 cm of (projected onto the
    top plane; background detections land nowhere near a cube). The label seen from most views wins, ties go
    to the higher summed confidence: the same block shows its sticker in only some views, and a single view
    used to decide the class of the whole block.
    """
    for c in cubes:
        c["sticker"] = None
        c["sticker_votes"] = {}
    per_cube: dict[int, list[dict]] = {id(c): [] for c in cubes}
    for view, pose in zip(scan.views, scan.poses):
        for d in view.get("official") or []:
            if "bbox" not in d or d.get("conf", 0) < SB.SORTING["model_min_conf"]:
                continue
            x0, y0, x1, y1 = d["bbox"]
            try:
                p = pose.pixel_to_plane(((x0 + x1) / 2, (y0 + y1) / 2), scan.k, scan.dist, z=S.BLOCK)
            except ValueError:      # the box centre's ray never meets the table (above the horizon): not a cube
                continue
            near = min(cubes, key=lambda c: math.dist(c["map_cm"], (p[0] * 100, p[1] * 100)), default=None)
            if near is None or math.dist(near["map_cm"], (p[0] * 100, p[1] * 100)) > 2.5:
                continue
            per_cube[id(near)].append(dict(label=d["label"], category=d["category"], conf=float(d["conf"]),
                                           view=view["image"]))
    for c in cubes:
        seen = per_cube[id(c)]
        if not seen:
            continue
        by_label: dict[str, list[dict]] = {}
        for d in seen:
            by_label.setdefault(d["label"], []).append(d)
        # most views first, then summed confidence
        label, hits = max(by_label.items(), key=lambda kv: (len(kv[1]), sum(h["conf"] for h in kv[1])))
        best = max(hits, key=lambda h: h["conf"])
        c["sticker"] = dict(label=label, category=best["category"], conf=round(best["conf"], 3),
                            view=best["view"], views=len(hits))
        c["sticker_votes"] = {k: len(v) for k, v in sorted(by_label.items(), key=lambda kv: -len(kv[1]))}


def detector_clusters(scan: S.Scan) -> list[dict]:
    """The 4-class block detector (src/vision/blocks_detector.py) on every view; each box centre is cast
    onto the plane of the block centres (z = 1.5 cm), and the casts within DET_MERGE_CM are one block,
    with confidence votes per category. Boxes cut by the image border are left out: their centre is not
    the block's. [] when no detector can run here."""
    try:
        from blocks_detector import BlocksDetector
        det = BlocksDetector()
    except Exception as e:          # no model file, no onnxruntime / ais_bench
        print("block detector unavailable:", e)
        return []
    casts, cut = [], []
    for v, (img, pose) in enumerate(zip(scan.images, scan.poses)):
        h, w = img.shape[:2]
        for d in det.detect(img, conf=DET_MIN_CONF):
            x0, y0, x1, y1 = d["bbox"]
            try:
                p = pose.pixel_to_plane(((x0 + x1) / 2, (y0 + y1) / 2), scan.k, scan.dist, z=S.BLOCK / 2)
            except ValueError:
                # 2026-12-03 hardware (hw1203pm_ht09): a tilted close-look view, the .om detector boxed something
                # above the horizon; the cast raised and threw away the whole 5-minute scan. Such a box is no block.
                continue
            c = dict(xy=[p[0] * 100, p[1] * 100], category=d["category"], conf=d["conf"], view=v,
                     bbox=[round(float(b), 1) for b in d["bbox"]])
            if x0 <= 2 or y0 <= 2 or x1 >= w - 3 or y1 >= h - 3:
                c["cut"] = True
                cut.append(c)
            else:
                casts.append(c)
    clusters: list[dict] = []
    for c in sorted(casts, key=lambda c: -c["conf"]):
        near = [k for k in clusters if math.dist(k["xy"], c["xy"]) <= DET_MERGE_CM]
        if near:
            k = near[0]
            k["members"].append(c)
            wsum = sum(m["conf"] for m in k["members"])
            k["xy"] = [sum(m["xy"][i] * m["conf"] for m in k["members"]) / wsum for i in (0, 1)]
        else:
            clusters.append(dict(xy=list(c["xy"]), members=[c]))
    # A box cut by the image border has a biased centre, so it joins a whole box's cluster when there is
    # one nearby. Blocks near the map's edges are cut in every view, though (11 of 60 were lost this way,
    # 2026-09-26), so the rest cluster among themselves and are marked approximate: the orthophoto then
    # squares them up over a wider window.
    leftover = []
    for c in cut:
        near = min(clusters, key=lambda k: math.dist(k["xy"], c["xy"]), default=None)
        if near is not None and math.dist(near["xy"], c["xy"]) <= DET_CUT_MERGE_CM:
            near.setdefault("cut", []).append(c)
        else:
            leftover.append(c)
    for c in sorted(leftover, key=lambda c: -c["conf"]):
        near = [k for k in clusters if k.get("approx") and math.dist(k["xy"], c["xy"]) <= DET_CUT_MERGE_CM]
        if near:
            near[0]["members"].append(c)
        else:
            clusters.append(dict(xy=list(c["xy"]), members=[c], approx=True))
    for k in clusters:
        k["members"] += k.pop("cut", [])
    for k in clusters:
        votes: dict[str, float] = {}
        for m in k["members"]:
            votes[m["category"]] = votes.get(m["category"], 0.0) + m["conf"]
        k["votes"] = {c: round(v, 2) for c, v in sorted(votes.items(), key=lambda t: -t[1])}
        k["views"] = len({m["view"] for m in k["members"]})
        k["xy"] = [round(v, 2) for v in k["xy"]]
        k["approx"] = bool(k.get("approx"))
        # the whole boxes, for the ROI silhouette fit (cross_check); a box cut by the border has no outline
        k["boxes"] = [dict(view=m["view"], bbox=m["bbox"], category=m.get("category"), conf=m.get("conf"))
                      for m in k["members"] if not m.get("cut")]
        del k["members"]
    return clusters


def view_votes(cube: dict) -> dict[str, int]:
    """One vote per view: that view's most confident detection decides how the view votes (2026-12-04)."""
    per_view: dict[object, tuple[str | None, float]] = {}
    for b in (cube.get("detector") or {}).get("boxes") or []:
        view, cat, conf = b.get("view"), b.get("category"), float(b.get("conf") or 0.0)
        if view is None or not cat:
            continue
        if view not in per_view or conf > per_view[view][1]:
            per_view[view] = (cat, conf)
    votes: dict[str, int] = {}
    for cat, _ in per_view.values():
        votes[cat] = votes.get(cat, 0) + 1
    return dict(sorted(votes.items(), key=lambda t: -t[1]))


def categorize(cube: dict) -> tuple[str | None, str]:
    """The class and where it came from (2026-12-04: view voting plus a confidence gate).

    A coloured top decides (it is the block's own colour); otherwise the detector's views vote, one vote
    per view, and the winner needs CLASS_VOTE_SHARE of the views and at least CLASS_VOTE_MIN_VIEWS views.
    The official 3-class sticker model is the next fallback. When none of these is convincing the class is
    left None and the cube carries class_uncertain: routing such a block to a bin by a 0.22 guess is how a
    blue block reached the kitchen bin on 2026-12-04 (real data: kitchen 0.222, colour unread).
    """
    cube.pop("class_uncertain", None)
    by_colour = SB.SORTING["colour_category"].get(cube["colour"]) if cube.get("colour") else None
    votes = view_votes(cube)                       # one vote per view, when the boxes carry a view
    conf_sum = (cube.get("detector") or {}).get("votes") or {}
    if votes:
        lead = next(iter(votes), None)
        n_views = sum(votes.values())
        share = votes[lead] / n_views if lead else 0.0
        lead_conf = float(conf_sum.get(lead) or 0.0)
        strong = bool(lead) and n_views >= CLASS_VOTE_MIN_VIEWS and share >= CLASS_VOTE_SHARE \
            and lead_conf >= CLASS_MIN_CONF
        legacy = False
    else:                                          # no per-view boxes (older scene files, unit tests): summed votes
        lead = max(conf_sum, key=conf_sum.get) if conf_sum else None
        share = (conf_sum[lead] / sum(conf_sum.values())) if lead and sum(conf_sum.values()) else 0.0
        lead_conf = float(conf_sum.get(lead) or 0.0)
        strong = bool(lead) and lead_conf >= DET_STRONG_SUM and share >= DET_STRONG_SHARE
        n_views = int((cube.get("detector") or {}).get("views") or 0)
        legacy = True
    cube["class_votes"] = votes or {lead: n_views} if lead else {}
    if by_colour:
        cube["class_conf"] = 1.0
        if lead and lead != by_colour:
            return by_colour, f"colour; detector disagreed ({votes or conf_sum})"
        return by_colour, "colour" + (", detector agrees" if strong else "")
    if strong:
        cube["class_conf"] = round(share, 2)
        return lead, (f"detector {conf_sum} over {n_views} views" if legacy
                      else f"detector vote {votes} ({n_views} views, share {share:.2f})")
    sticker_class, sticker_why = SB.resolve(None, cube.get("sticker"))
    if sticker_class:
        cube["class_conf"] = float((cube.get("sticker") or {}).get("conf") or 0.0) or None
        return sticker_class, sticker_why
    cube["class_conf"] = round(share, 2) if lead else 0.0
    cube["class_uncertain"] = True
    return None, (f"uncertain: {votes or 'no detector votes'} over {n_views} views"
                  f"{', conf sum %.2f' % lead_conf if lead else ''}")


def dedupe(cubes: list[dict]) -> list[dict]:
    """Drop a block too near a better-evidenced one: on the plane of the tops a block's own side smears
    downwards and is squared up as a second block 2.5-3.3 cm away (2026-09-26). Detector evidence outranks
    a bare outline, then the stronger outline."""
    order = sorted(cubes, key=lambda c: (c.get("detector") is not None, c["score"]), reverse=True)
    kept: list[dict] = []
    for c in order:
        # a block the detector never saw, next to one it did, is that block's own painted side cast onto
        # the top plane (a yellow side read as a second block 3.3 cm away, 2026-09-26)
        limit = SMEAR_CM if c.get("detector") is None else MIN_SEPARATION_CM
        if all(math.dist(c["map_cm"], k["map_cm"]) >= (limit if k.get("detector") is not None else MIN_SEPARATION_CM)
               for k in kept):
            kept.append(c)
    return [c for c in cubes if c in kept]


def _coverage(weight, r0, r1, c0, c1) -> float:
    """An off-image candidate has zero observed area, never a NaN confidence."""
    h, w = weight.shape[:2]
    region = weight[max(0, r0):min(h, max(0, r1)), max(0, c0):min(w, max(0, c1))]
    return float((region > 0.05).mean()) if region.size else 0.0


def build_scene(run: Path) -> dict:
    scan = S.Scan(run)
    reg = scan.register()
    scan.camera_poses()
    top, weight = scan.ortho(S.BLOCK)
    fg = scan.foreground(S.BLOCK)
    # the map difference only knows the paper: a cube half over the map's edge had fill 0.3 (green,
    # 2026-09-25 19:28). A saturated face is a cube wherever it lies (table S/V ~0/0, paper 2 % saturated).
    hsv = cv2.cvtColor(top, cv2.COLOR_BGR2HSV)
    coloured = ((hsv[..., 1] > 90) & (hsv[..., 2] > 35)).astype(np.float32)
    fg = np.maximum(fg, cv2.medianBlur((coloured * 255).astype(np.uint8), 5).astype(np.float32) / 255)
    found = C.find_cubes(top, weight, min_score=0.2, foreground=fg)
    cubes = []
    for c in found:
        x, y = S.Scan.to_map(c["col"], c["row"])
        yaw_map = (-(c["yaw_deg"]) + 45) % 90 - 45        # image rows run towards -y: the angle flips sign
        colour, share = top_colour(top, c)
        colour_source = "top" if colour else None
        # coverage at the cube: a cube at the edge of what the views saw is only partly measured
        r0, r1, c0, c1 = max(0, c["row"] - 18), c["row"] + 18, max(0, c["col"] - 18), c["col"] + 18
        coverage = _coverage(weight, r0, r1, c0, c1)
        cubes.append(dict(map_cm=[round(x * 100, 2), round(y * 100, 2)], yaw_deg=round(yaw_map, 1), score=c["score"],
                          colour_source=colour_source,
                          fill=c["fill"], colour=colour, colour_share=share, coverage=round(coverage, 2),
                          px=[c["col"], c["row"]], img_yaw=c["yaw_deg"]))
    # the detector: its evidence for the blocks found above, and the blocks the orthophoto missed (a white
    # sticker top on white paper has almost no outline: 1 of 4 found on 2026-09-25 22:10)
    # Match clusters to the blocks the outline search found, nearest pair first and one cluster per block:
    # a cluster whose centre is pulled off by clipped boxes would otherwise claim its neighbour's block, and
    # the neighbour's cluster would claim it back, losing a block entirely (blue at the map's edge, 2026-09-26).
    clusters = detector_clusters(scan)
    pairs = sorted(((math.dist(c["map_cm"], k["xy"]), ki, ci)
                    for ki, k in enumerate(clusters) for ci, c in enumerate(cubes)
                    if math.dist(c["map_cm"], k["xy"]) <= DET_SAME_BLOCK_CM), key=lambda p: p[0])
    taken_k: set[int] = set()
    taken_c: set[int] = set()
    matched: dict[int, tuple[dict, float]] = {}
    for dist, ki, ci in pairs:
        if ki in taken_k or ci in taken_c:
            continue
        taken_k.add(ki)
        taken_c.add(ci)
        matched[ki] = (cubes[ci], dist)     # the cube itself: the list is edited below
    for ki, k in enumerate(clusters):
        if ki in matched:
            cube, dist = matched[ki]
            cube["detector"] = k
            if dist <= ORTHO_AGREE_CM:
                continue
            cubes.remove(cube)              # far apart: re-square it where the detector puts it
        elif k["views"] < 2 and max(k["votes"].values()) < DET_SINGLE_VIEW_CONF:
            continue
        col, row = S.Scan.to_px(k["xy"][0] / 100, k["xy"][1] / 100)
        r = C.refine_at(top, weight, col, row, window_px=25 if k["approx"] else 12)
        found.append(dict(col=r["col"], row=r["row"], yaw_deg=r["yaw_deg"], score=r["score"], fill=None))
        x, y = S.Scan.to_map(r["col"], r["row"])
        colour, share = top_colour(top, r)
        r0, r1, c0, c1 = max(0, r["row"] - 18), r["row"] + 18, max(0, r["col"] - 18), r["col"] + 18
        cubes.append(dict(map_cm=[round(x * 100, 2), round(y * 100, 2)], yaw_deg=round((-r["yaw_deg"] + 45) % 90 - 45, 1),
                          score=r["score"], fill=None, colour=colour, colour_share=share,
                          coverage=round(_coverage(weight, r0, r1, c0, c1), 2),
                          px=[r["col"], r["row"]], img_yaw=r["yaw_deg"], detector=k, found_by="detector"))
    cubes = dedupe(cubes)
    found = [f for f in found if any(c["px"] == [f["col"], f["row"]] for c in cubes)]
    official_on_cubes(scan, cubes)
    side_fallback = bool(SB.SORTING.get("colour", {}).get("side_fallback", False))
    for c in cubes:
        if side_fallback and c.get("colour") is None and c.get("detector"):
            # 默认关闭：中环/边带会串到邻块（2026-12-04 蓝色块读成 green），只作实验开关
            side, side_share = side_colour(scan, c)
            if side:
                c["colour"], c["colour_share"], c["colour_source"] = side, side_share, "side"
        c["category"], c["source"] = categorize(c)
    cross_check(scan, cubes)
    vis = C.draw(top, found)
    for i, c in enumerate(cubes):
        tag = f"{c['colour'] or '-'} {(c['category'] or '?')[:4]}"
        cv2.putText(vis, tag, (c["px"][0] - 18, c["px"][1] + 24), cv2.FONT_HERSHEY_SIMPLEX, 0.3, (255, 255, 255), 1)
    cv2.imwrite(str(run / "scene.png"), cv2.resize(vis, None, fx=2, fy=2, interpolation=cv2.INTER_NEAREST))
    scene = dict(run=str(run.relative_to(ROOT) if run.is_relative_to(ROOT) else run), registration={k: v for k, v in reg.items() if k != "per_view"},
                 cubes=cubes, t=time.time())
    (run / "scene.json").write_text(json.dumps(scene, indent=1, ensure_ascii=False))
    return scene


# Cross-check of every block's position (doc 39 §7): the orthophoto square, the detector boxes cast onto the
# block's mid plane, and the ROI silhouette fit (vision/roi_pose.py) in each view whose box is whole. In the
# simulator, against the truth: ROI 0.04 / 0.17 cm (median / p90) and 0.5 / 1.5 deg, the orthophoto square
# 0.09 / 1.49 cm and 2.4 / 26 deg -- its misses are blocks with a sticker up near 40 deg, squared on the wrong
# outline. So a pooled ROI fit replaces the square when they agree, and when they do not and the ROI is
# backed (two views that agree, or the detector's own centre nearer it than the square).
ROI_CHECK = os.environ.get("ARM_SCENE_ROI", "on") != "off"     # off: the square alone, as before 2026-11-20
ROI_AGREE_CM = 0.4
ROI_AGREE_DEG = 6.0
ROI_SPREAD_CM = 0.3


def _fold(d: float) -> float:
    return (d + 45) % 90 - 45


def cross_check(scan: S.Scan, cubes: list[dict]) -> None:
    """Fill each cube's `roi` (pooled ROI fit or None) and `checks`, and move it to the ROI fit when backed.
    checks.result: "roi agrees" | "roi corrected" | "conflict" (ROI and square disagree, nothing backs
    either: kept the square) | "no roi" (no whole detector box in any view: a close look is needed)."""
    import roi_pose as RP
    for c in cubes:
        k = c.get("detector") or {}
        prior = [v / 100 for v in (k.get("xy") or c["map_cm"])]
        fits = []
        for m in k.get("boxes", []):
            r = RP.solve_top_face(scan.images[m["view"]], m["bbox"], scan.poses[m["view"]], scan.k, scan.dist,
                                  initial_yaw=None, prior_xy=prior)
            if r["ok"]:
                fits.append(dict(view=m["view"], map_cm=r["map_cm"], yaw_deg=r["yaw_deg"]))
        if not fits:
            c["roi"], c["checks"] = None, dict(result="no roi")
            continue
        xy = np.median([f["map_cm"] for f in fits], axis=0)
        a = np.radians(np.array([f["yaw_deg"] for f in fits]) * 4)
        yaw = float(np.degrees(math.atan2(np.sin(a).mean(), np.cos(a).mean())) / 4)
        spread = float(np.median([math.dist(f["map_cm"], xy) for f in fits]))
        roi = dict(n=len(fits), map_cm=[round(float(v), 2) for v in xy], yaw_deg=round(yaw, 1),
                   spread_cm=round(spread, 2), views=[f["view"] for f in fits])
        d = math.dist(roi["map_cm"], c["map_cm"])
        dyaw = abs(_fold(roi["yaw_deg"] - c["yaw_deg"]))
        det_xy = k.get("xy")
        checks = dict(roi_vs_square_cm=round(d, 2), roi_vs_square_deg=round(dyaw, 1),
                      detector_vs_roi_cm=round(math.dist(det_xy, roi["map_cm"]), 2) if det_xy else None,
                      detector_vs_square_cm=round(math.dist(det_xy, c["map_cm"]), 2) if det_xy else None)
        if d <= ROI_AGREE_CM and dyaw <= ROI_AGREE_DEG:
            checks["result"] = "roi agrees"
        elif (roi["n"] >= 2 and spread <= ROI_SPREAD_CM) or (
                det_xy and checks["detector_vs_roi_cm"] < checks["detector_vs_square_cm"]):
            checks["result"] = "roi corrected"
        else:
            checks["result"] = "conflict"
        if checks["result"] != "conflict" and ROI_CHECK:
            c["square"] = dict(map_cm=c["map_cm"], yaw_deg=c["yaw_deg"])
            c["map_cm"], c["yaw_deg"] = roi["map_cm"], roi["yaw_deg"]
            col, row = S.Scan.to_px(c["map_cm"][0] / 100, c["map_cm"][1] / 100)
            c["px"] = [int(round(col)), int(round(row))]
        c["roi"], c["checks"] = roi, checks


REFINE_BELOW_COVERAGE = 0.98
# 2026-09-26, 60 placed blocks: every block whose centre or yaw came out wrong had either a weak outline
# (score below 0.4) or was found only in boxes cut by the image border ("approx"), which are the blocks at
# the edge of what the scan saw and are smeared on the top-plane orthophoto. A close view fixes both.
REFINE_BELOW_SCORE = 0.4


def needs_refine(cube: dict) -> bool:
    # a block no view saw whole (no ROI fit) or whose estimates disagree gets a close look: there it is in the
    # middle of the frame and the ROI fit has its whole outline (doc 39 §7)
    if (cube.get("checks") or {}).get("result") in ("no roi", "conflict"):
        return True
    return (cube["coverage"] < REFINE_BELOW_COVERAGE or cube["score"] < REFINE_BELOW_SCORE
            or bool((cube.get("detector") or {}).get("approx")))


def refine(run: Path, scene: dict, session) -> dict:
    """One extra view aimed at each cube that was only partly seen or weakly detected, then the scene
    is rebuilt from all views. A wrong yaw lands the fingers on the cube's corners, and a jammed grip
    once latched the gripper servo until a power cycle (docs/05, 2026-09-26)."""
    import field_scan as SC
    weak = [c for c in scene["cubes"] if needs_refine(c)
            and not (BINS is not None and BINS.containing(G.map_to_base(c["map_cm"][0] / 100, c["map_cm"][1] / 100),
                                                          SB.SORTING["bins"]["look_margin_cm"] / 100))]   # a block in a bin is done
    if not weak:
        return scene
    views = json.loads((run / "views.json").read_text())
    for c in weak:
        bx, by = G.map_to_base(c["map_cm"][0] / 100, c["map_cm"][1] / 100)
        try:
            t0 = time.time()
            look = G.look_pose(bx, by, G.status()["pose"])
            G.move_to(session, look, G.ROLL_ZERO)
            t1 = time.time()
        except G.ConsoleError as e:        # no view of it that keeps the fingers off a bin: it is judged from the scan alone
            G.log("refine_skipped", cube=c["map_cm"], reason=str(e))
            continue
        jpeg, s = SC.frame_at_rest()
        t2 = time.time()
        G.log("refine_timing", cube=c["map_cm"], move_s=round(t1 - t0, 1), shot_s=round(t2 - t1, 1))
        name = f"view_{len(views):02d}.jpg"
        (run / name).write_bytes(jpeg)
        board = s["localization"].get("board") or {}
        views.append(dict(image=name, readback=s["pose"], command=look + [G.ROLL_ZERO], markers=board.get("markers"),
                          official=board.get("official", []), t=time.time(), refine_for=c["map_cm"]))
        G.log("refine_view", cube=c["map_cm"], pose=s["pose"])
    (run / "views.json").write_text(json.dumps(views, indent=1, ensure_ascii=False))
    return build_scene(run)


STATE_FILE = ROOT / "data" / "runs" / "bins_state.json"    # blocks given to each bin, across rounds and runs
BINS: B.BinSet | None = None      # set by use_bins(): the targets are acrylic bins, not map codes
TABLE_Z_DISAGREE_CM = 1.5   # beyond this the scan and the touched table are not describing one surface


def use_registration(reg: dict) -> None:
    """Where the map lies, for every base <-> map conversion. Its x and y are taken; its z is not.

    The scan's z comes through the hand-eye and the marker pose, and it reads the paper about 0.8 cm
    higher than the fingertips find the table: touching four marker centres on 2026-09-29 agreed with the
    calibrated -1.42 cm to a median of 0.05 cm, while that run's registration said -0.62 cm. Taking the
    scan's z made every descent aim 0.8 cm high, which on a 3 cm block puts the fingers in its top third
    -- where a closing finger has the most leverage to tip it over, and two blocks were flicked away.
    The height a descent has to be right about is the one the fingertips measured, so it stays."""
    G.DX, G.DY = reg["map_origin_base_cm"][0] / 100, reg["map_origin_base_cm"][1] / 100
    seen = reg["map_origin_base_cm"][2]
    if abs(seen - G.TABLE_Z * 100) > TABLE_Z_DISAGREE_CM:
        G.log("table_z_disagrees", scan_cm=round(seen, 2), calibrated_cm=round(G.TABLE_Z * 100, 2),
              note="用的是标定值；差得这么多说明相机、地图或机械臂安装变了，该重新做触点标定")



STALL_RE = __import__("re").compile(r"servo\s*(\d+)\s*:\s*expected\s*(-?\d+(?:\.\d+)?)\s*,\s*read\s*(-?\d+(?:\.\d+)?)")


def log_stall(exc, where: str, **fields) -> None:
    """控制台的"遇到阻力或偏差"就是 W6 的堵转判定；这里把它记成日志契约里的 stall 事件。

    解析不到 servo/expected/read 时不记 stall（契约要数字；原因已在随后的 pipeline_* 事件的 reason 里），
    只亮红灯。
    """
    text = str(exc)
    hit = STALL_RE.search(text)
    if hit:                                 # NaN is not JSON (a page's JSON.parse fails on it): no numbers, no event
        G.log("stall", joint=int(hit.group(1)), expected=float(hit.group(2)), readback=float(hit.group(3)),
              where=where, reason=text, **fields)
    if FEEDBACK is not None:
        FEEDBACK.fail()


def plan_for(cube: dict, prefer: int = 150) -> dict | None:
    """The console_grasp plan for one cube, from the scan (no close look)."""
    bx, by = G.map_to_base(cube["map_cm"][0] / 100, cube["map_cm"][1] / 100)
    approach = G.plan_approach(bx, by, cube["yaw_deg"], prefer)
    if approach is None:
        return None
    return dict(colour=cube.get("colour"), created=time.time(), block_base_cm=[round(bx * 100, 2), round(by * 100, 2)],
                board=dict(map_cm=cube["map_cm"], sticker=cube.get("sticker")), block_yaw_deg=cube["yaw_deg"],
                block_centre_z_cm=round((G.TABLE_Z + G.GRASP_HEIGHT) * 100, 2), **approach)


def use_bins(found: B.BinSet | None) -> None:
    """Sort into these bins from now on (None: back to the map codes)."""
    global BINS
    BINS = found
    boxes = []
    for b in (found.bins.values() if found else ()):
        c, s = math.cos(math.radians(b.yaw_deg)), math.sin(math.radians(b.yaw_deg))
        half = found.design["geometry_mm"]["outer"] / 2000
        boxes.append(([[c, -s], [s, c]], [float(b.xy[0]), float(b.xy[1]), G.TABLE_Z + found.wall_top_m / 2],
                      [half, half, found.wall_top_m / 2]))
    G.set_obstacles(boxes)


def saved_counts(design: str) -> dict[int, int] | None:
    """How many blocks this process or an earlier run gave each bin, or None when nobody has said (no run, no
    `--empty-bins`). The scan alone is no count: blocks stacked in a bin hide one another, and the bin's own floor
    sticker has been taken for a block (2026-11-06, real arm, bin 3)."""
    try:
        entry = json.loads(STATE_FILE.read_text()).get(design)
    except (OSError, ValueError):
        return None
    return None if entry is None else {int(n): int(c) for n, c in entry.items()}


def save_counts() -> None:
    try:
        state = json.loads(STATE_FILE.read_text())
    except (OSError, ValueError):
        state = {}
    state[BINS.name] = {str(n): c for n, c in BINS.given.items()}
    STATE_FILE.parent.mkdir(parents=True, exist_ok=True)
    STATE_FILE.write_text(json.dumps(state, indent=1))


def forget_counts(design: str) -> None:
    """The bins are empty (the blocks were taken out, or none was ever put in): every count is zero from here."""
    try:
        state = json.loads(STATE_FILE.read_text())
    except (OSError, ValueError):
        state = {}
    state[design] = {str(n): 0 for n in B.BinSet(design).bins}
    STATE_FILE.parent.mkdir(parents=True, exist_ok=True)
    STATE_FILE.write_text(json.dumps(state, indent=1))


def bin_drop_z(bins: B.BinSet) -> float:
    return G.bin_drop_tip_z(bins.wall_top_m)


def bin_slots() -> list:
    return B.drop_slots(SB.SORTING["bins"]["slots_cm"])


def usable_slots(b: B.Bin) -> list[int]:
    """Indices of the drop slots of bin `b` the arm can reach at drop height, those inside the soft joint
    limits first (the outer corners of bins 1 and 4 sit at J1 ~ 20 and ~ 160)."""
    ok = []
    for i in range(len(bin_slots())):
        where = ",".join(str(v) for v in bin_drop_map_cm(b, i))
        plan = G.plan_put(150, where, list(G.OBSERVE) + [G.ROLL_ZERO], bin_drop_z(BINS))
        if plan is not None:
            ok.append((not plan["within_soft_limits"], i))
    return [i for _, i in sorted(ok)]


def bin_drop_offset(b: B.Bin) -> list[float]:
    """Measured correction (cm, bin frame) added to every drop point of bin `b`: the model puts the carried block's centre
    where the open fingers' midpoint was, and a gripped block does not sit there exactly (2026-11-06: the red block
    came down 1-2 cm towards the bin's left edge). Zero until measured, see config/sorting.json."""
    return [float(v) for v in SB.SORTING["bins"].get("drop_offset_cm", {}).get(str(b.number), (0.0, 0.0))]


def bin_drop_map_cm(b: B.Bin, slot: int) -> list[float]:
    """Map cm of the point above which a block goes into `slot` of bin `b`."""
    x, y = B.drop_xy(b, bin_slots()[slot] + np.array(bin_drop_offset(b)) / 100)
    return [round(float(x - G.DX) * 100, 2), round(float(y - G.DY) * 100, 2)]


def decide_bins(scene: dict) -> list[dict]:
    """Jobs for physical bins: a block inside a bin's opening is done (or in the wrong bin and left there:
    it cannot be taken out again), a detection on a bin's plate that is not in the opening is the plate's
    own stickers and paper, not a block."""
    margin = SB.SORTING["bins"]["look_margin_cm"] / 100
    holding = {n: 0 for n in BINS.bins}
    jobs = []
    for c in scene["cubes"]:
        c["_base"] = G.map_to_base(c["map_cm"][0] / 100, c["map_cm"][1] / 100)
        c["_in_bin"] = BINS.containing(c["_base"], margin)
        if c["_in_bin"] is not None:
            holding[c["_in_bin"].number] += 1
    saved = saved_counts(BINS.name)
    for n, held in holding.items():
        # what was counted going in is trusted over what the scan sees; with no count yet, the scan is all there is
        BINS.given[n] = held if saved is None else saved.get(n, 0)
        if saved is not None and held != BINS.given[n]:
            G.log("bin_count_differs", bin=str(n), counted=BINS.given[n], seen=held,
                  note="计数和扫描里看到的不一致：以计数为准；桶里确实有块没记到就先运行 --empty-bins 或补记")
        holding[n] = BINS.given[n]
    BINS.slots = {b.number: usable_slots(b) for b in BINS.bins.values()}
    reachable = {n: bool(slots) for n, slots in BINS.slots.items()}
    G.log("bin_slots", slots={str(n): slots for n, slots in BINS.slots.items()},
          note="每个桶机械臂在投放高度够得着的落点序号（先软限位内的）；容量 = 个数")
    for c in scene["cubes"]:
        holder, base = c.pop("_in_bin"), c.pop("_base")
        if holder is None and BINS.over_footprint(base, margin) is not None:
            G.log("bin_plate_ignored", cube=c["map_cm"], bin=str(BINS.over_footprint(base, margin).number))
            continue
        target = BINS.of_category(c["category"]) if c["category"] else None
        bx, by = base
        reach = math.hypot(bx, by)
        why = None
        if c["category"] is None:
            why = c["source"]
        elif holder is not None:
            why = f"already in bin {holder.number}" + ("" if holder.category == c["category"] else
                                                       f" ({holder.category}, but it is {c['category']}): left there")
        elif target is None:
            why = f"no bin for {c['category']}"
        elif c.get("detector") is not None and int(c["detector"].get("views") or 0) < 3 and not c.get("sticker"):
            # 幻影块：检测器只在 1-2 个视角看到、也没有标签贴纸。真块通常 5-8 个视角都能看到（PR #7，
            # 2026-11-19 run 175630 去掉 3 个、没误伤真块）。只靠颜色找到、没有检测器记录的块不在此列：
            # 它的视角数未知，不能当 0。
            why = (f"only {int((c.get('detector') or {}).get('views') or 0)} view(s) saw it and no sticker: "
                   f"treated as scan noise")
        elif not reachable[target.number]:
            why = f"bin {target.number} cannot be reached at drop height"
        elif holding[target.number] >= len(BINS.slots[target.number]):
            why = f"bin {target.number} is full ({holding[target.number]} blocks)"
            G.log("bin_full", bin=str(target.number), count=holding[target.number], category=target.category, by="pipeline")
        elif reach < G.MIN_REACH:
            why = (f"{reach*100:.1f} cm from the base (< {G.MIN_REACH*100:.1f}): it would need a pitch of 160, which has not been "
                   f"tried on the real arm; move it to map y >= {math.sqrt(max(G.MIN_REACH**2 - (c['map_cm'][0]/100 + G.DX)**2, 0))*100 - G.DY*100 + 1:.0f} cm")
        elif plan_for(c) is None:
            why = f"{reach*100:.1f} cm from the base: no reachable grasp at pitch 130-170"
        elif c["coverage"] < 0.9:
            why = f"only {c['coverage']*100:.0f}% of it was in view; rescan with it nearer the middle"
        jobs.append(dict(cube=c, bin=str(target.number) if target else None, skip=why,
                         reach_m=round(reach, 4)))
    # E5 就近优先：能做的按离基座的距离升序，做不了的（skip）排在最后，保持原有顺序
    jobs.sort(key=lambda j: (j["skip"] is not None, j.get("reach_m") or 0.0))
    G.log("pipeline_order", order=[round(j.get("reach_m") or 0.0, 3) for j in jobs if not j["skip"]],
          note="E5：本轮抓取顺序，按离基座的距离升序（cm）")
    return jobs


def decide(scene: dict) -> list[dict]:
    if BINS is not None:
        return decide_bins(scene)
    bins = {cat: [v * 100 for v in G.marker_centre(m)] for cat, m in SB.SORTING["category_bins"].items()}
    jobs = []
    for c in scene["cubes"]:
        home = [cat for cat, p in bins.items() if math.dist(c["map_cm"], p) <= SB.SORTING["in_place_cm"] + 0.5]
        bx, by = G.map_to_base(c["map_cm"][0] / 100, c["map_cm"][1] / 100)
        reach = math.hypot(bx, by)
        why = None
        if c["category"] is None:
            why = c["source"]
        elif home and home[0] == c["category"]:
            why = f"already on its bin ({c['category']})"
        elif plan_for(c) is None:
            why = f"{reach*100:.1f} cm from the base: no reachable grasp at pitch 130-170"
        elif c["coverage"] < 0.9:
            why = f"only {c['coverage']*100:.0f}% of it was in view; rescan with it nearer the middle"
        jobs.append(dict(cube=c, bin=SB.SORTING["category_bins"].get(c["category"]) if c["category"] else None,
                         skip=why))
    return jobs


def blocker_of(bin_: str, positions: list[dict], mover: dict | None = None) -> dict | None:
    """The block sitting on `bin_` that is not the one being carried there."""
    target = [v * 100 for v in G.marker_centre(bin_)]
    for p in positions:
        if p is not mover and math.dist(p["map_cm"], target) <= SB.SORTING["occupied_cm"]:
            return p
    return None


def execute(run, scene: dict, jobs: list[dict], sess, rng=None) -> dict:
    """Sort every block the scan gave a category to. A block whose bin is occupied waits for the block
    on that bin to move first; when no block can move -- two blocks each standing on the other's bin --
    the one in the way is lifted onto a free marker, because a round that stops there sorts nothing."""
    rng = rng or random.Random()
    started_run = time.time()
    G.log("pipeline_start", run=str(run), cubes=[c["map_cm"] for c in scene["cubes"]],
          registration=scene["registration"])
    counts = dict(sorted=0, skipped=0, missed=0, cleared=0)
    positions = [dict(map_cm=list(j["cube"]["map_cm"]), cube=j["cube"]) for j in jobs]
    by_cube = {id(p["cube"]): p for p in positions}

    pending = []
    for j in jobs:
        if j["skip"]:
            counts["skipped"] += 1
            G.log("pipeline_skip", cube=j["cube"]["map_cm"], category=j["cube"]["category"], reason=j["skip"])
        else:
            pending.append(j)

    def carry(j, bin_or_marker, why):
        """One block to one place; True when it is there."""
        if BINS is not None and why == "sort":
            n = int(bin_or_marker)
            if BINS.given[n] >= len(BINS.slots[n]):        # earlier blocks of this round filled it: do not pick this one up
                G.log("bin_full", bin=bin_or_marker, count=BINS.given[n], category=BINS.bins[n].category, by="pipeline")
                G.log("pipeline_skip", cube=j["cube"]["map_cm"], category=j["cube"]["category"],
                      reason=f"bin {n} is full ({BINS.given[n]} blocks)")
                counts["skipped"] += 1
                return False
        started = time.time()

        def one_attempt(cube):
            """规划 + 接近 + 合爪；返回 (ok|no_plan|approach_failed|missed, 原因)。"""
            plan = plan_for(cube)
            if plan is None:
                return "no_plan", None
            G.PLAN.write_text(json.dumps(plan, indent=1, ensure_ascii=False))
            try:
                G.hover(sess)
            except G.ConsoleError as e:
                # resistance on the way in: one block's approach failing must not end the round, and the arm
                # may have stopped somewhere the next approach could not plan a path out of
                if "阻力" in str(e):
                    log_stall(e, "hover", cube=cube["map_cm"], category=cube["category"])
                return "approach_failed", e
            try:
                G.grasp(sess)
            except G.GripMissed as e:
                return "missed", e
            return "ok", None

        status, err = one_attempt(j["cube"])

        if status == "missed":
            # S5 空爪重试：退开 → 重扫 → 3 cm 内同类找回 → 重规划 → 再抓一次（仍失败才记 missed）
            G.log("pipeline_retry", cube=j["cube"]["map_cm"], category=j["cube"]["category"],
                  attempt=1, reason=f"空爪，退回后重扫找回：{err}")
            if FEEDBACK is not None:
                FEEDBACK.warn()
            for _ in range(2):                 # 先抬 2 cm，避免“退观察位”的路径擦到桶的禁入区
                try:
                    sess.cart("z", 1)
                except Exception:
                    break
            try:
                G.back_off(sess)
            except Exception as exc:           # 退不回去也不能把整轮带崩
                G.log("pipeline_retry_failed", cube=j["cube"]["map_cm"],
                      reason=f"退回观察位被挡：{exc}")
                counts["missed"] += 1
                if FEEDBACK is not None:
                    FEEDBACK.fail()
                G.log("pipeline_missed", cube=j["cube"]["map_cm"], category=j["cube"]["category"],
                      reason=str(exc), seconds=round(time.time() - started))
                return False
            found = None
            try:
                import field_scan as SC          # 这版 run.py 把它放在函数里导入
                run2 = Path(run) / f"retry_{time.strftime('%H%M%S')}"
                SC.scan(run=run2, session=sess)
                scene2 = build_scene(run2)
                here = j["cube"]["map_cm"]
                for c in scene2["cubes"]:
                    d = math.hypot(c["map_cm"][0] - here[0], c["map_cm"][1] - here[1])
                    if d <= 3.0 and (c["category"] or None) == (j["cube"]["category"] or None):
                        if found is None or d < found[0]:
                            found = (d, c)
            except Exception as e:                     # 重扫失败不能把整轮带崩
                G.log("pipeline_retry_failed", cube=j["cube"]["map_cm"], reason=str(e))
            if found is None:
                G.log("pipeline_retry_failed", cube=j["cube"]["map_cm"],
                      reason="重扫没找回这一块（3 cm 内同类没有）")
            else:
                j["cube"] = found[1]
                by_cube[id(found[1])] = dict(map_cm=list(found[1]["map_cm"]), cube=found[1])
                G.log("pipeline_retry", cube=j["cube"]["map_cm"], category=j["cube"]["category"],
                      attempt=1, reason=f"重扫找回，距原坐标 {found[0]:.1f} cm")
                status, err = one_attempt(j["cube"])

        if status == "no_plan":
            counts["skipped"] += 1
            G.log("pipeline_skip", cube=j["cube"]["map_cm"], category=j["cube"]["category"],
                  reason="no reachable grasp")
            return False
        if status == "approach_failed":
            counts["skipped"] += 1
            G.log("pipeline_approach_failed", cube=j["cube"]["map_cm"], category=j["cube"]["category"],
                  reason=str(err), seconds=round(time.time() - started))
            G.back_off(sess)
            return False
        if status == "missed":
            counts["missed"] += 1
            if FEEDBACK is not None:
                FEEDBACK.fail()
            G.log("pipeline_missed", cube=j["cube"]["map_cm"], category=j["cube"]["category"], reason=str(err),
                  seconds=round(time.time() - started))
            return False
        try:
            if BINS is not None and why == "sort":
                b = BINS.bins[int(bin_or_marker)]
                slot = BINS.slots[b.number][BINS.given[b.number]]
                where_cm = bin_drop_map_cm(b, slot)
                G.put(",".join(str(v) for v in where_cm), sess, drop_tip_z=bin_drop_z(BINS))
            else:
                G.put(bin_or_marker, sess)
        except G.ConsoleError as e:
            # holding a block with nowhere to put it: the next hover would open the fingers and drop it
            try:
                where = G.release_safely(sess)
            except G.ConsoleError as back:
                raise SCR.StillHolding(f"放不下也放不回，机械臂还夹着这一块：{back}") from back
            if "阻力" in str(e):
                log_stall(e, "put", cube=j["cube"]["map_cm"], bin=bin_or_marker)
            counts["skipped"] += 1
            G.log("pipeline_put_failed", cube=j["cube"]["map_cm"], bin=bin_or_marker,
                  category=j["cube"]["category"], reason=str(e), released=where)
            return False
        here = by_cube[id(j["cube"])]
        extra = {}
        if BINS is not None and why == "sort":
            here["map_cm"] = where_cm
            BINS.given[int(bin_or_marker)] += 1
            save_counts()
            extra = dict(slot=slot, drop_map_cm=where_cm)
        else:
            here["map_cm"] = [round(v * 100, 1) for v in G.marker_centre(bin_or_marker)]
        G.log("pipeline_sorted" if why == "sort" else "pipeline_cleared",
              cube=j["cube"]["map_cm"], bin=bin_or_marker, category=j["cube"]["category"],
              source=j["cube"]["source"], seconds=round(time.time() - started), **extra)
        counts["sorted" if why == "sort" else "cleared"] += 1
        if FEEDBACK is not None and why == "sort":
            FEEDBACK.ok()
        return True

    while pending:
        free = [j for j in pending if BINS is not None or blocker_of(j["bin"], positions, by_cube[id(j["cube"])]) is None]
        if not free:
            # every remaining block is blocked by another one: lift one blocker out of the way first
            stuck = pending[0]
            blocker = blocker_of(stuck["bin"], positions, by_cube[id(stuck["cube"])])
            job = next((j for j in pending if j["cube"] is blocker["cube"]), dict(cube=blocker["cube"], bin=None))
            taken = [p["map_cm"] for p in positions]
            try:
                spot = next((m for m in SCR.draw(len(pending) + 2, rng)
                             if all(math.dist([v * 100 for v in G.marker_centre(m)], p) >= SCR.MIN_APART_CM
                                    for p in taken)), None)
            except ValueError:
                spot = None
            if spot is None or not carry(job, spot, "clear"):
                G.log("pipeline_stuck", bin=stuck["bin"], blocker=blocker["map_cm"])
                break
            continue
        j = free[0]
        pending.remove(j)
        carry(j, j["bin"], "sort")

    try:
        G.observe(sess)
    except G.ConsoleError as e:        # the arm is back at the observe pose; only the localization check after it failed
        G.log("observe_unchecked", reason=str(e))
    counts["seconds"] = round(time.time() - started_run)
    G.log("pipeline_end", run=str(run), **counts)
    return counts


def locate_bins(run: Path, design: str, only=None) -> B.BinSet:
    """The bins of `design` (only those numbered in `only`, when given) found in the run's bin views
    (planned places for any no view showed)."""
    found = B.BinSet(design, only)
    if (run / "bin_views.json").exists():
        B.locate_run(run, found, G.TABLE_Z)
    else:
        print(f"{run} 里没有 bin_views.json：桶按设计位置处理，不是找到的位置")
    for b in found.bins.values():
        print(f"bin {b.number} {b.category:10s} {b.source:7s} base ({b.xy[0]*100:6.1f}, {b.xy[1]*100:5.1f}) cm  yaw {b.yaw_deg:6.1f}"
              + (f"  off plan {b.shift_mm():.1f} mm / {b.turn_deg():.1f} deg, {b.views} views" if b.source == "markers" else ""))
    for problem in B.table_check(found, SB.SORTING["bins"]["min_plate_gap_mm"]):
        print("注意：", problem)
    G.log("bins_located", design=design, bins=[b.summary() for b in found.bins.values()])
    return found


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--scan", type=Path, help="use this scan directory instead of scanning")
    parser.add_argument("--dry-run", action="store_true")
    parser.add_argument("--bins", nargs="?", const=B.DEFAULT_DESIGN, metavar="DESIGN",
                        help="sort into the acrylic bins of config/<DESIGN>.json instead of the map codes")
    parser.add_argument("--empty-bins", action="store_true",
                        help="the bins are empty: set every bin's count to 0 and stop (do this before the first run, and after taking blocks out)")
    parser.add_argument("--bin-side", default="all", metavar="left|right|all|1,2",
                        help="with --bins: only these bins stand on the table (a half-side start for a small table); "
                             "blocks of the other categories are left alone")
    args = parser.parse_args()
    if args.empty_bins:
        forget_counts(args.bins or B.DEFAULT_DESIGN)
        print("每个桶的计数已设为 0（桶是空的）")
        return
    import field_scan as SC
    if not (args.dry_run and args.scan):
        G.require_empty_gripper()
    with (G.nullcontext(None) if args.dry_run and args.scan else G.Session()) as sess:
        only = B.parse_only(args.bin_side)
        if args.bins:
            use_bins(B.BinSet(args.bins, only))             # the keep-out round the bins, before the arm moves at all
        run = (args.scan.resolve() if args.scan else None) or SC.scan(session=sess)
        if args.bins:
            if not args.scan and SC.has_bin_views(args.bins):
                SC.scan_bins(run, sess, args.bins, only)
            use_bins(locate_bins(run, args.bins, only))
        scene = build_scene(run)
        use_registration(scene["registration"])
        if not args.dry_run:
            scene = refine(run, scene, sess)
            use_registration(scene["registration"])
        jobs = decide(scene)
        for j in jobs:
            c = j["cube"]
            p = None if j["skip"] else plan_for(c)
            grasp = f" pitch {p['pitch']} hover +{p['hover_above_top_cm']:.1f} cm J5 {p['j5']}" if p else ""
            print(f"cube map ({c['map_cm'][0]:6.1f}, {c['map_cm'][1]:5.1f}) yaw {c['yaw_deg']:5.1f}{grasp}  top {c['colour'] or '-':6s} "
                  f"sticker {c['sticker'] and (c['sticker']['label'], c['sticker']['conf'])}  -> {c['category']} "
                  f"({c['source']})  {'SKIP: ' + j['skip'] if j['skip'] else 'bin ' + j['bin']}")
        print("registration:", scene["registration"])
        if args.dry_run:
            return
        execute(run, scene, jobs, sess)


if __name__ == "__main__":
    main()

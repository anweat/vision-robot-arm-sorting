"""The blocks of a scan: where each stands, how it is turned, which class it is.

Outlines on the orthophoto of the block tops and the detector's boxes of every view are matched, squared up and
cross-checked with a silhouette fit; the class is the top's colour, else the views' vote. From src/pipeline/run.py
(2026-12-10), where the thresholds below were found.
"""
from __future__ import annotations

import copy
import json
import math
import threading
import time
from pathlib import Path

import cv2
import numpy as np

from . import cubes as SQ
from .bins import BinSet, as_objects
from .scan import BLOCK, PICTURES, SCANS, Scan
from block_detector import hue_label
from params import compute
from planning import config as PC

ROOT = Path(__file__).resolve().parents[2]
SORTING = json.loads((ROOT / "config" / "sorting.json").read_text(encoding="utf-8"))

COLOURS = ("red", "green", "blue", "yellow")
_P = compute.perception("blocks")      # doc 55 参5: config/perception.json, site file overrides
DET_MERGE_CM = _P["det_merge_cm"]      # detections of one block from different views land within this on the mid plane
DET_MIN_CONF = _P["det_min_conf"]
# 2026-12-04：类别改为按视角投票。领先类至少占这么多视角、且有这么多视角看过，才算定论；
# 达不到就判“类别不确定”（不再兜底成 other），避免 0.22 的弱判直接进桶。
CLASS_VOTE_SHARE = _P["class_vote_share"]
CLASS_VOTE_MIN_VIEWS = _P["class_vote_min_views"]
CLASS_MIN_CONF = _P["class_min_conf"]
DET_STRONG_SHARE = _P["det_strong_share"]   # the leading category's share of the summed confidences
DET_STRONG_SUM = _P["det_strong_sum"]
DET_CUT_MERGE_CM = _P["det_cut_merge_cm"]   # a box cut by the image border casts its centre off the block's
DET_SAME_BLOCK_CM = _P["det_same_block_cm"]  # a cluster this near an outline-found block is that block
DET_SINGLE_VIEW_CONF = _P["det_single_view_conf"]
ORTHO_AGREE_CM = _P["ortho_agree_cm"]   # else the orthophoto square latched onto a side face (blue, 2.1 cm off, 2026-09-25)
MIN_SEPARATION_CM = _P["min_separation_cm"]  # two 3 cm blocks cannot be nearer; a nearer pair is one block smeared on the plane
SMEAR_CM = 5.0           # an outline with no detection this near a detected block is that block's own side


def top_colour(top: np.ndarray, cube: dict) -> tuple[str | None, float]:
    """Dominant saturated hue inside the inner 60 % of the top face, or None for a white/sticker top."""
    mask = np.zeros(top.shape[:2], np.uint8)
    k = SQ.square_kernel(cube["yaw_deg"], SQ.SIDE_PX * 0.6)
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
        ring = (SQ.square_kernel(cube["yaw_deg"], SQ.SIDE_PX * 0.95)
                - SQ.square_kernel(cube["yaw_deg"], SQ.SIDE_PX * 0.62))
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


def side_colour(scan: Scan, cube: dict) -> tuple[str | None, float]:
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


def official_on_cubes(scan: Scan, cubes: list[dict], sorting: dict | None = None) -> None:
    """Attach the official 3-class sticker, voted over the views (2026-12-04: one view often misses it).

    A detection counts for the cube whose centre its box centre lands within 2.5 cm of (projected onto the
    top plane; background detections land nowhere near a cube). The label seen from most views wins, ties go
    to the higher summed confidence: the same block shows its sticker in only some views, and a single view
    used to decide the class of the whole block.
    """
    sorting = sorting or SORTING
    for c in cubes:
        c["sticker"] = None
        c["sticker_votes"] = {}
    per_cube: dict[int, list[dict]] = {id(c): [] for c in cubes}
    for view, pose in zip(scan.views, scan.poses):
        for d in view.get("official") or []:
            if "bbox" not in d or d.get("conf", 0) < sorting["model_min_conf"]:
                continue
            x0, y0, x1, y1 = d["bbox"]
            try:
                p = pose.pixel_to_plane(((x0 + x1) / 2, (y0 + y1) / 2), scan.k, scan.dist, z=BLOCK)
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


def detections(scan: Scan, i: int, conf: float, detector=None) -> list[dict]:
    """The block boxes of view i at `conf` or better: those the view brought with it (`detections`: the board ran the
    same model on this very picture), else the detector's, once per picture."""
    brought = scan.views[i].get("detections")
    if brought is None:
        def run():
            return (detector or _detector()).detect(scan.images[i], conf=LOWEST_CONF)
        brought = run() if detector is not None else PICTURES.get(("detections", scan.pictures[i]), run)
    return [d for d in brought if d["conf"] >= conf]


LOWEST_CONF = 0.25
_LOCAL = threading.local()


def _detector():
    """The project's model, loaded once per thread: an NPU session belongs to the thread that made it."""
    if getattr(_LOCAL, "detector", None) is None:
        from blocks_detector import BlocksDetector
        _LOCAL.detector = BlocksDetector()
    return _LOCAL.detector


def detector_clusters(scan: Scan, detector=None) -> list[dict]:
    """The 4-class block detector (src/vision/blocks_detector.py) on every view; each box centre is cast
    onto the plane of the block centres (z = 1.5 cm), and the casts within DET_MERGE_CM are one block,
    with confidence votes per category. Boxes cut by the image border are left out: their centre is not
    the block's. [] when no detector can run here."""
    casts, cut = [], []
    for v, (img, pose) in enumerate(zip(scan.images, scan.poses)):
        h, w = img.shape[:2]
        try:
            found = detections(scan, v, DET_MIN_CONF, detector)
        except Exception as e:          # noqa: BLE001  no model file, no onnxruntime / ais_bench: outlines alone
            print("block detector unavailable:", e)
            return []
        for d in found:
            x0, y0, x1, y1 = d["bbox"]
            try:
                p = pose.pixel_to_plane(((x0 + x1) / 2, (y0 + y1) / 2), scan.k, scan.dist, z=BLOCK / 2)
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


def resolve(sticker: dict | None, sorting: dict | None = None) -> tuple[str | None, str]:
    """The class the official sticker model gives on its own."""
    if sticker and sticker.get("conf", 0) >= (sorting or SORTING)["model_min_conf"]:
        return sticker["category"], f"official model ({sticker['label']} {sticker['conf']:.2f})"
    return None, "no colour and no confident sticker"


def categorize(cube: dict, sorting: dict | None = None) -> tuple[str | None, str]:
    """The class and where it came from (2026-12-04: view voting plus a confidence gate).

    A coloured top decides (it is the block's own colour); otherwise the detector's views vote, one vote
    per view, and the winner needs CLASS_VOTE_SHARE of the views and at least CLASS_VOTE_MIN_VIEWS views.
    The official 3-class sticker model is the next fallback. When none of these is convincing the class is
    left None and the cube carries class_uncertain: routing such a block to a bin by a 0.22 guess is how a
    blue block reached the kitchen bin on 2026-12-04 (real data: kitchen 0.222, colour unread).
    """
    cube.pop("class_uncertain", None)
    by_colour = (sorting or SORTING)["colour_category"].get(cube["colour"]) if cube.get("colour") else None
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
    sticker_class, sticker_why = resolve(cube.get("sticker"), sorting)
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


def build(scan: Scan, sorting: dict | None = None, detector=None) -> tuple[dict, np.ndarray]:
    """(scene, a picture of it): `registration` (where the map lies) and `cubes` in map centimetres. `detector`: an
    object with detect(image, conf), else the project's own model; a view that brings its `detections` needs none."""
    sorting = sorting or SORTING
    if detector is not None:
        return _build(scan, sorting, detector)
    key = ("scene", scan.key, ROI_CHECK, json.dumps(sorting, sort_keys=True))
    return copy.deepcopy(SCANS.get(key, lambda: _build(scan, sorting, None)))


def _build(scan: Scan, sorting: dict, detector) -> tuple[dict, np.ndarray]:
    reg = scan.register()
    scan.camera_poses()
    top, weight = scan.ortho(BLOCK)
    fg = scan.foreground(BLOCK)
    # the map difference only knows the paper: a cube half over the map's edge had fill 0.3 (green,
    # 2026-09-25 19:28). A saturated face is a cube wherever it lies (table S/V ~0/0, paper 2 % saturated).
    hsv = cv2.cvtColor(top, cv2.COLOR_BGR2HSV)
    coloured = ((hsv[..., 1] > 90) & (hsv[..., 2] > 35)).astype(np.float32)
    fg = np.maximum(fg, cv2.medianBlur((coloured * 255).astype(np.uint8), 5).astype(np.float32) / 255)
    found = SQ.find_cubes(top, weight, min_score=0.2, foreground=fg)
    cubes = []
    for c in found:
        x, y = Scan.to_map(c["col"], c["row"])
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
    clusters = detector_clusters(scan, detector)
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
        col, row = Scan.to_px(k["xy"][0] / 100, k["xy"][1] / 100)
        r = SQ.refine_at(top, weight, col, row, window_px=25 if k["approx"] else 12)
        found.append(dict(col=r["col"], row=r["row"], yaw_deg=r["yaw_deg"], score=r["score"], fill=None))
        x, y = Scan.to_map(r["col"], r["row"])
        colour, share = top_colour(top, r)
        r0, r1, c0, c1 = max(0, r["row"] - 18), r["row"] + 18, max(0, r["col"] - 18), r["col"] + 18
        cubes.append(dict(map_cm=[round(x * 100, 2), round(y * 100, 2)], yaw_deg=round((-r["yaw_deg"] + 45) % 90 - 45, 1),
                          score=r["score"], fill=None, colour=colour, colour_share=share,
                          coverage=round(_coverage(weight, r0, r1, c0, c1), 2),
                          px=[r["col"], r["row"]], img_yaw=r["yaw_deg"], detector=k, found_by="detector"))
    cubes = dedupe(cubes)
    found = [f for f in found if any(c["px"] == [f["col"], f["row"]] for c in cubes)]
    official_on_cubes(scan, cubes, sorting)
    side_fallback = bool(sorting.get("colour", {}).get("side_fallback", False))
    for c in cubes:
        if side_fallback and c.get("colour") is None and c.get("detector"):
            # 默认关闭：中环/边带会串到邻块（2026-12-04 蓝色块读成 green），只作实验开关
            side, side_share = side_colour(scan, c)
            if side:
                c["colour"], c["colour_share"], c["colour_source"] = side, side_share, "side"
        c["category"], c["source"] = categorize(c, sorting)
    cross_check(scan, cubes)
    vis = SQ.draw(top, found)
    for i, c in enumerate(cubes):
        tag = f"{c['colour'] or '-'} {(c['category'] or '?')[:4]}"
        cv2.putText(vis, tag, (c["px"][0] - 18, c["px"][1] + 24), cv2.FONT_HERSHEY_SIMPLEX, 0.3, (255, 255, 255), 1)
    scene = dict(registration={k: v for k, v in reg.items() if k != "per_view"}, cubes=cubes, t=time.time())
    return scene, cv2.resize(vis, None, fx=2, fy=2, interpolation=cv2.INTER_NEAREST)


def build_run(run: Path, **kw) -> dict:
    """`build` on a saved scan; the scene is also written to <run>/scene.json, its picture to scene.png."""
    run = Path(run)
    scene, picture = build(Scan(run), **kw)
    scene = dict(run=str(run.relative_to(ROOT) if run.is_relative_to(ROOT) else run), **scene)
    cv2.imwrite(str(run / "scene.png"), picture)
    (run / "scene.json").write_text(json.dumps(scene, indent=1, ensure_ascii=False))
    return scene


# Cross-check of every block's position (doc 39 §7): the orthophoto square, the detector boxes cast onto the
# block's mid plane, and the ROI silhouette fit (vision/roi_pose.py) in each view whose box is whole. In the
# simulator, against the truth: ROI 0.04 / 0.17 cm (median / p90) and 0.5 / 1.5 deg, the orthophoto square
# 0.09 / 1.49 cm and 2.4 / 26 deg -- its misses are blocks with a sticker up near 40 deg, squared on the wrong
# outline. So a pooled ROI fit replaces the square when they agree, and when they do not and the ROI is
# backed (two views that agree, or the detector's own centre nearer it than the square).
ROI_CHECK = True         # False: the square alone, as before 2026-11-20
ROI_AGREE_CM = 0.4
ROI_AGREE_DEG = 6.0
ROI_SPREAD_CM = 0.3


def _fold(d: float) -> float:
    return (d + 45) % 90 - 45


def cross_check(scan: Scan, cubes: list[dict]) -> None:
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
            col, row = Scan.to_px(c["map_cm"][0] / 100, c["map_cm"][1] / 100)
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


def located(scene: dict, tuning, found: BinSet | None = None, apply_yaw: bool = False) -> dict:
    """The scene's blocks (map centimetres) and the bins in the base frame, each with a position sigma: located.json.

    The blocks are placed by this scan's own marker registration (x, y; the map moves between sessions, 2026-11-15
    camera check), else by the map's calibrated place. The registration's yaw is applied only when asked (the
    pipeline never applies it)."""
    t = tuning
    reg = scene.get("registration") or {}
    if reg.get("views"):
        ox, oy = reg["map_origin_base_cm"][0] / 100, reg["map_origin_base_cm"][1] / 100
        spread = max(reg.get("spread_cm", [0, 0])[:2]) / 100
        placed_by = "scan registration"
    else:
        ox, oy = PC.map_placement()
        spread = 0.0
        placed_by = f"map placement ({PC.map_name()}, touch calibration)"
    yaw = math.radians(reg.get("yaw_deg", 0.0)) if apply_yaw and reg.get("views") else 0.0
    c, s = math.cos(yaw), math.sin(yaw)
    sigma = math.hypot(float(t.errors["target_xy_m"]), spread)
    objects = []
    for i, cube in enumerate(scene.get("cubes", []), start=1):
        mx, my = cube["map_cm"][0] / 100, cube["map_cm"][1] / 100
        objects.append(dict(
            id=i, name=f"b{i}", kind="block", **{"class": cube.get("category")},
            centre_m=[round(ox + c * mx - s * my, 5), round(oy + s * mx + c * my, 5)],
            yaw_deg=round(cube.get("yaw_deg", 0.0) + math.degrees(yaw), 2), size_m=[PC.BLOCK] * 3,
            sigma_xy_m=round(sigma, 4), sigma_yaw_deg=float(t.errors["target_yaw_deg"]),
            score=cube.get("score"), colour=cube.get("colour"), sticker=cube.get("sticker"),
            views=(cube.get("detector") or {}).get("views"),
            class_conf=cube.get("class_conf"), class_votes=cube.get("class_votes"),
            class_source=cube.get("source"), class_uncertain=cube.get("class_uncertain", False),
            map_cm=cube["map_cm"], source=cube.get("found_by") or cube.get("source")))
        if 'confirmation' in cube:
            objects[-1].update(confirmation=cube['confirmation'], position_source=cube['position_source'])
            if 'last_seen_at' in cube:
                objects[-1]['last_seen_at'] = cube['last_seen_at']
    objects += as_objects(found, t, len(objects) + 1)
    return dict(registration=reg, placed_by=placed_by, registration_yaw_applied=bool(yaw), table_z_m=t.table_z,
                objects=objects, t=time.time())

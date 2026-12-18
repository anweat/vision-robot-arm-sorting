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

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
for sub in ("pipeline", "tasks", "tools", "spatial", "vision"):
    sys.path.insert(0, str(ROOT / "src" / sub))

import console_grasp as G  # noqa: E402
import bins as B  # noqa: E402
import scene as _scene  # noqa: E402,F401  (reads ARM_SCENE_POSES)
import scramble as SCR  # noqa: E402
import sort_blocks as SB  # noqa: E402

sys.path.insert(0, str(ROOT / "src" / "adapters"))
try:                                        # 声光只在板上有；没有 Arm_Lib 时静默降级
    import feedback as FB
    FEEDBACK = FB.Feedback()
except Exception:                           # noqa: BLE001
    FB, FEEDBACK = None, None


# the scene itself is src/perception/blocks.py since 2026-12-10; these names stay for this pipeline and its tools
from perception import blocks as PB  # noqa: E402
from perception.blocks import (DET_MIN_CONF, _coverage, categorize, cross_check, dedupe, detector_clusters,  # noqa: E402,F401
                               needs_refine, top_colour, view_votes)

PB.ROI_CHECK = os.environ.get("ARM_SCENE_ROI", "on") != "off"     # off: the square alone, as before 2026-11-20


def build_scene(run: Path) -> dict:
    """The blocks of a saved scan, also written to <run>/scene.json and scene.png."""
    return PB.build_run(run)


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
    try:                                      # 2026-12-17: host when configured (docs 53), else here
        import compute
        return compute.scene(run)[0]
    except Exception:                         # noqa: BLE001 - no compute module here: just build it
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

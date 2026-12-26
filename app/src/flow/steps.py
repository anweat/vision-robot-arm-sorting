"""The steps of docs/current/32-操作逻辑简化与分步任务.md §2, each callable on its own.

Every step is `fn(ctx, **params) -> Outcome`. `Outcome.result` is a short word the flow script branches on
(`on_result:` in config/flows/*.yaml); `summary` is the Chinese line a page shows. The steps keep their files
in the session directory, so any step can also be run alone from the CLI or the gateway, picking up the
previous step's files (`orchestrator.py --step grasp --session S --block b3`).

The arm is moved through the hardware service (doc 55 流4): observation by flow/observe.py (scan / bin views /
close looks / tall-tower views) and execution by flow/execute.py (`motion/run`), both on `hardware/client.py`.
`locate` / `build_map` / `plan` / `verify` are offline and still come from flow/stages.py.

| step           | moves the arm | results                                   |
|----------------|---------------|-------------------------------------------|
| scan           | yes           | done, empty                               |
| relocate       | no            | found, gone                               |
| plan           | no            | ok, rejected, no_destination, gone, base  |
| grasp          | yes           | done, failed                              |
| check          | no            | holding, empty, slipped, jammed           |
| back_off       | yes           | done, failed                              |
| place          | yes           | done, failed                              |
| release_safely | yes           | done, failed                              |
| verify         | no            | ok, mismatch                              |
| home           | yes           | done, failed                              |
"""
from __future__ import annotations

import copy
import json
import math
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable

from params import compute

from . import execute as EX
from . import observe as OB
from . import bins as BN
from . import stages as ST
from .session import FlowSession, load_json

ROOT = Path(__file__).resolve().parents[2]
_E = compute.execution("carry")   # doc 55 参5: config/execution.json, site file overrides
OPEN_J6 = compute.gripper_deg()["open"]   # arm_limits.json gripper.open_deg (doc 55 参4): the fingers fully open
SLIP_DEG = _E["slip_deg"]            # J6 closing this much further across the lift: the block left the fingers (console_grasp)
FIND_RADIUS_M = _E["find_radius_m"]    # a block found again after a rescan must be this close to where it was
# to: table with no table_m -- a free spot on the page (docs/current/35 §10.1, carry.yaml)
TABLE_AREA_M = (-0.13, 0.09, 0.13, 0.265)   # x0, y0, x1, y1, base frame: the A4 page of map_a4_v4 (long edge across,
                                            # base = map + (0, 6.75 cm)) less 1.5-2 cm at the edges
SPOT_STEP_M = _E["spot_step_m"]
SPOT_CLEAR_M = _E["spot_clear_m"]    # between the block's footprint circle and any other object's
SPOT_MIN_MOVE_M = _E["spot_min_move_m"]  # a carry that moves the block less than this is not worth the trip
SPOT_TRIES = int(_E["spot_tries"])          # spots planned, nearest first, before `rejected`
TOWER_LEVELS = int(_E["tower_levels"])        # stack with on: top -- the tower stops growing at this many blocks
SUCCESS = dict(scan="done", relocate="found", plan="ok", grasp="done", check="holding", back_off="done",
               place="done", verify="ok", home="done")


@dataclass
class Outcome:
    result: str
    summary: str = ""
    data: dict = field(default_factory=dict)


@dataclass
class Context:
    """What the steps share within one run (or one standalone step)."""
    sess: FlowSession
    console: str | None = None          # old console URL; only the stages.py path still reads it
    really: bool = False                # False: nothing moves (execute runs as a dry run, scan refuses)
    backend: Callable | None = None     # () -> execute backend; tests pass a DryRun-like object
    sink: Callable | None = None        # (event, **fields): contract log + session log
    hw: object | None = None            # hardware.client.Client; None: one at $ARM_HARDWARE (made when needed)
    speed: float | None = None          # the script's top-level `speed`: °/s of every move execute sends
    scene: dict | None = None           # located.json of the latest scan
    map_path: Path | None = None
    block: dict | None = None           # the block being handled
    first_scene: dict | None = None     # the scene the round started from (verify compares with it)
    sorted: list = field(default_factory=list)
    scans: int = 0
    motion: str = "steps"               # how grasp / place send their steps (flow/moves.py); a script's top-level `motion`
    tower: list = field(default_factory=list)   # plan to: stack, on: top -- scene names, base first
    skipped: list = field(default_factory=list)  # 被跳过/夹空块的位置（verify 不再把它们的移动算失败）

    # ---- helpers ------------------------------------------------------------------------------------
    def emit(self, event: str, **fields) -> None:
        if self.sink:
            self.sink(event, **fields)

    def block_session(self) -> FlowSession:
        if not self.block:
            raise RuntimeError("no block chosen: run inside for_each, or pass --block")
        folder = self.sess.path / "blocks" / self.block["name"]
        if self.block.get('_stack_attempt'):
            folder = folder / self.block['_stack_attempt']
        return FlowSession(folder)

    def make_backend(self):
        return self.backend() if self.backend else None

    def load_latest(self) -> None:
        """For a standalone step: the session's newest located.json and collision map."""
        if self.scene is not None:
            return
        scans = sorted(self.sess.path.glob("scan_*/located.json")) or \
            ([self.sess.file("located.json")] if self.sess.has("located.json") else [])
        if not scans:
            raise RuntimeError(f"{self.sess.path} has no located.json: run the scan step first")
        latest = scans[-1]
        self.scene = load_json(latest)
        self.map_path = latest.parent / "collision_map.json"
        self.first_scene = self.first_scene or load_json(scans[0])
        if not self.sorted:                  # blocks this session already put away (their place step ran ok)
            for d in sorted((self.sess.path / "blocks").glob("*/execution.jsonl")):
                ends = [json.loads(ln) for ln in d.read_text(encoding="utf-8").splitlines() if '"end"' in ln]
                if any(e.get("ok") and "place" in (e.get("phases") or []) for e in ends):
                    named = next((b for b in blocks(self.first_scene) if b["name"] == d.parent.name), None)
                    if named:
                        if (d.parent / 'plan.json').exists():
                            named = dict(named, to=load_json(d.parent / 'plan.json').get('task', {}).get('to', {}))
                        self.sorted.append(named)


# ---------------------------------------------------------------------------------------- hardware service

def client(ctx: Context):
    """The hardware service client the steps use: ctx.hw, else the one $ARM_HARDWARE (or the forward) names."""
    if ctx.hw is None:
        from hardware.client import Client
        ctx.hw = Client()
    return ctx.hw


def arm_backend(ctx: Context):
    """(backend, owned): ctx.backend when the caller gave one, else flow.execute.Hardware on the hardware
    service (`owned`: close it at the end). (None, False) when nothing may move."""
    backend = ctx.make_backend()
    if backend is not None:
        return backend, False
    if not ctx.really:
        return None, False
    return EX.Hardware(client=client(ctx)), True


def is_simulation(ctx: Context) -> bool:
    """What the hardware service says about itself (`info`: motion.kind == simulation)."""
    try:
        info = client(ctx).info()
    except Exception:                         # no service at all: treat it as the real arm, the stricter side
        return False
    return (info.get("motion") or info).get("kind") == "simulation"


# ---------------------------------------------------------------------------------------- gripper readback

def gripper_limits() -> tuple[float, float]:
    """arm_limits.json `gripper`: J6 reads as holding on a block in this range (angles grow as the gripper
    closes; 2026-09-25 held blocks read 128-129, a grip that never moved read 29)."""
    g = json.loads((ROOT / "config" / "arm_limits.json").read_text(encoding="utf-8"))["gripper"]
    return float(g["holding_if_readback_above_deg"]), float(g["holding_if_readback_below_deg"])


def readback(ctx: Context) -> list:
    """J1-J6 now: the caller's backend (tests), else the hardware service."""
    backend = ctx.make_backend()
    if backend is not None and hasattr(backend, "readback"):
        return list(backend.readback())
    return [float(v) for v in client(ctx).state()["readback_deg"]]


def require_empty_gripper(ctx: Context) -> float | None:
    """Refuse to start while a block is in the fingers; returns the J6 readback (None: nothing to ask, a dry run).

    A scan taken holding a block is missing that block, and the first move of the run opens the gripper and drops
    it wherever the arm then stands (2026-09-27: a run scanned all eight views carrying one and reported three
    blocks on the table). Checked here, before anything moves, rather than by the first grasp."""
    if not ctx.really and ctx.backend is None:
        return None
    rb = readback(ctx)
    j6 = rb[5] if len(rb) > 5 else None
    if j6 is None:
        return None
    lo, hi = gripper_limits()
    if lo <= float(j6) < hi:
        raise RuntimeError(f"夹爪里还夹着东西（J6 读回 {float(j6):.0f}°，夹住区间 {lo:.0f}–{hi:.0f}°）："
                           f"先张爪再运行，否则这次扫描看不到那块，开头张开夹爪会把它丢在半路")
    return float(j6)


def archive_stale_blocks(ctx: Context) -> None:
    """Rename <session>/blocks to blocks.<n>/ so a stale plan.json cannot be read as the current block's.

    Scan names (b1, b2 …) are reassigned every scan while the single-step mode kept writing to blocks/<name>:
    a later `place` could read the previous scan's plan (2026-12-03 实机, teammate's bug list).
    """
    src = ctx.sess.path / "blocks"
    if not src.is_dir() or not any(src.iterdir()):
        return
    n = 1
    while (ctx.sess.path / f"blocks.{n}").exists():
        n += 1
    src.rename(ctx.sess.path / f"blocks.{n}")
    ctx.emit("blocks_archived", to=f"blocks.{n}")


def in_bin(o: dict, scene: dict) -> str | None:
    """Name of the bin whose opening holds this block's centre (a block already put away), else None.

    The opening, not the outer footprint: a block resting against the outside of a bin still has its centre
    inside the outer box, and the flow then took it for sorted and left it on the table without a word
    (2026-12-10 仿真, three runs: the blue block 4.16 cm from an 8.4 cm bin's centre -- opening 8.0 cm)."""
    for b in bin_objects(scene):
        half = bin_opening_half_m(b.get("design"))
        hx = half if half is not None else b["size_m"][0] / 2
        hy = half if half is not None else b["size_m"][1] / 2
        a = math.radians(-b.get("yaw_deg", 0.0))
        dx, dy = o["centre_m"][0] - b["centre_m"][0], o["centre_m"][1] - b["centre_m"][1]
        x, y = dx * math.cos(a) - dy * math.sin(a), dx * math.sin(a) + dy * math.cos(a)
        if abs(x) <= hx and abs(y) <= hy:
            return b["name"]
    return None


OPENING_HALF_M: dict = {}       # design name -> half of the opening, or None when its config cannot be read


def bin_opening_half_m(design: str | None) -> float | None:
    """Half of a bin design's opening (`config/<design>.json` `geometry_mm.inner`); None without a design."""
    if not design:
        return None
    if design not in OPENING_HALF_M:
        try:
            g = json.loads((ROOT / "config" / f"{design}.json").read_text(encoding="utf-8"))["geometry_mm"]
            OPENING_HALF_M[design] = float(g["inner"]) / 2000
        except (OSError, ValueError, KeyError, TypeError):
            OPENING_HALF_M[design] = None
    return OPENING_HALF_M[design]


def blocks(scene: dict) -> list[dict]:
    """Blocks on the table: a block seen inside a bin's footprint is already sorted and is not offered again;
    one marked as scan noise (scan's min_views) is not a block."""
    return [o for o in scene.get("objects", []) if o.get("kind") == "block" and not o.get("noise")
            and not in_bin(o, scene)]


SCORE_VIEWS = 5     # mark_noise: from this many views a detection is a block whatever its detector score


def mark_noise(scene: dict, min_views: int, min_score: float = 0.0) -> list[str]:
    """Detections seen from fewer than `min_views` views and carrying no sticker are scan noise (PR #7,
    2026-11-19: real blocks are seen from 5-8 views; run 20261119_175630 dropped 3 phantoms, no real block).
    A block whose view count is unknown (an older located.json) is kept.

    2026-12-03 (实机叠塔): the view count alone lets 3-4-view phantoms through. In that scan the two real
    blocks scored 0.66 and 0.48 while the phantoms scored 0.13 and 0.22, so `min_score` (when given) drops a
    detection whose detector score is below it and which carries no sticker. A block with no sticker and no
    score is kept -- absence of a score is not evidence of a phantom.

    2026-12-03 下午（hw1203pm_ht09）: score alone does not separate them -- a real green block seen from 7 views
    scored 0.225 and was dropped, while the morning's phantoms (0.13/0.22) were seen from only 3-4 views. Real
    blocks today: 6-8 views, 0.225-0.39; phantoms 1-4 views. So `min_score` only judges detections seen from
    fewer than SCORE_VIEWS views; a block seen that often is real whatever its score."""
    out = []
    for o in scene.get("objects", []):
        if o.get("kind") != "block" or o.get("sticker"):
            continue
        v, s = o.get("views"), o.get("score")
        too_few = bool(min_views) and v is not None and v < min_views
        too_weak = (bool(min_score) and s is not None and s < min_score
                    and (v is None or v < SCORE_VIEWS))
        if too_few or too_weak:
            o["noise"] = True
            out.append(o["name"])
    return out


def _noise_gate(ctx: Context, sub: FlowSession, located: dict, min_views, min_score) -> list[str]:
    """The phantom gate (mark_noise), on the first scan of the session only.

    It belongs with the opening scan, which near-looks the weak blocks. A closing scan or a rescan inside a
    retry looks from the whole field only, where a real block is often seen from 1-2 views (2026-12-10 仿真:
    the closing scan dropped the real b3 and b4), so `min_views` there would delete blocks, not phantoms.
    Every scan after the first therefore logs that the gate was skipped and keeps the scene as it is."""
    if not (min_views or min_score):
        return []
    if ctx.scans > 1:
        sub.log("noise_gate_skipped", scan=ctx.scans, min_views=int(min_views),
                note="不是这次会话的第一次扫描（不近看），幻影门槛跳过")
        return []
    names = mark_noise(located, int(min_views), float(min_score or 0.0))
    if names:
        sub.save("located.json", located)
    return names


def bin_objects(scene: dict) -> list[dict]:
    return [o for o in scene.get("objects", []) if o.get("kind") == "bin"]


def map_cm(o: dict) -> list:
    """The contract's `cube` field: map centimetres; base-frame cm when the scene has no map coordinates."""
    if o.get("map_cm"):
        return [round(float(v), 1) for v in o["map_cm"][:2]]
    return [round(o["centre_m"][0] * 100, 1), round(o["centre_m"][1] * 100, 1)]


def _find_any(scene: dict, near: dict) -> dict | None:
    """As _find, also among blocks inside bins."""
    pool = [o for o in scene.get("objects", []) if o.get("kind") == "block"]
    best = min(pool, key=lambda o: math.dist(o["centre_m"], near["centre_m"]), default=None)
    return best if best is not None and math.dist(best["centre_m"], near["centre_m"]) <= FIND_RADIUS_M else None


def _find(scene: dict, near: dict) -> dict | None:
    best = min(blocks(scene), key=lambda o: math.dist(o["centre_m"], near["centre_m"]), default=None)
    if best is None or math.dist(best["centre_m"], near["centre_m"]) > FIND_RADIUS_M:
        return None
    return best


WEAK_SCORE = 0.3    # stack3/sort's min_score


def _weak(o: dict) -> bool:
    """A detection that may be the printed page: no sticker read, a low score and few views. Rescans keep these
    (_noise_gate: from the whole field a real block can be weak too), so they stay obstacles, but one of them is
    no evidence of where a known block is. 2026-12-23, four real rescans: every phantom but one scored under 0.24
    without a sticker; each real block had its sticker read or scored over 0.5."""
    score, views = o.get("score"), o.get("views")
    return not o.get("sticker") and score is not None and score < WEAK_SCORE and (views is None or views < SCORE_VIEWS)


def _find_again(scene: dict, near: dict, others: list[dict] = ()) -> dict | None:
    """`near` in a rescan: the nearest sure block in reach of where it was; else the only sure one of its class that
    is not where another known block (`others`) stood -- a grasp that closed on nothing can push a block 10 cm."""
    sure = [o for o in blocks(scene) if not _weak(o)]
    best = min(sure, key=lambda o: math.dist(o["centre_m"], near["centre_m"]), default=None)
    if best is not None and math.dist(best["centre_m"], near["centre_m"]) <= FIND_RADIUS_M:
        return best
    same = [o for o in sure if near.get("class") and o.get("class") == near["class"] and not o.get("class_uncertain")
            and all(math.dist(o["centre_m"], k["centre_m"]) > FIND_RADIUS_M for k in others)]
    return same[0] if len(same) == 1 else None


def free_spots(scene: dict, block: dict, area=TABLE_AREA_M, step: float = SPOT_STEP_M,
               clear: float = SPOT_CLEAR_M, min_move: float = SPOT_MIN_MOVE_M) -> list[list[float]]:
    """Spots on the page where `block` could be set down: its footprint circle `clear` away from every other
    object's (blocks and bins, noise left out), at least `min_move` from where it is; nearest first.
    Whether the arm reaches one, and the way there, is the planner's to say."""
    def radius(o):
        return math.hypot(*o["size_m"][:2]) / 2
    others = [o for o in scene.get("objects", []) if o.get("name") != block.get("name") and not o.get("noise")]
    r0 = radius(block)
    x0, y0, x1, y1 = area
    out = []
    nx, ny = int((x1 - x0) / step + 1e-9), int((y1 - y0) / step + 1e-9)   # floor: no spot past the page's edge
    for i in range(nx + 1):
        for j in range(ny + 1):
            c = (x0 + i * step, y0 + j * step)
            d = math.dist(c, block["centre_m"])
            if d < min_move:
                continue
            if all(math.dist(c, o["centre_m"]) >= r0 + radius(o) + clear for o in others):
                out.append((d, [round(c[0], 3), round(c[1], 3)]))
    return [s for _, s in sorted(out)]


def _scene_after_place(ctx: Context) -> None:
    """After a block was set down on the table or on another block: the scene as the plan left it, so the next
    block's plan sees it where it now stands (a free spot taken, a tower one level higher) without a rescan --
    the ordinary scan takes every block to stand on the table (stack_scan, docs/current/41, is not a step yet).
    A block put into a bin keeps the old handling (plan drops it from the first scene)."""
    dest = ctx.block.get("to") or {}
    if "bin" in dest:
        return
    try:
        p = ctx.block_session().load("plan.json")
        rel = p["plans"][1]["summary"]["release"]
    except (OSError, KeyError, IndexError, TypeError, ValueError):
        return
    scene = copy.deepcopy(ctx.scene)
    if ctx.scene is ctx.first_scene:               # blocks already put into bins leave the copy, as plan does
        binned = {f["name"] for o in ctx.sorted if "bin" in (o.get("to") or {"bin": 1})
                  and (f := _find_any(scene, o)) is not None}
        scene["objects"] = [o for o in scene["objects"] if o["name"] not in binned]
    obj = next((o for o in scene["objects"] if o.get("name") == p["task"]["pick"]), None)
    if obj is None:
        return
    c = rel["block_centre_cm"]
    new = [c[0] / 100, c[1] / 100]
    if obj.get("map_cm"):                           # map and base frame differ by a shift (map_a4: no rotation)
        obj["map_cm"] = [round(obj["map_cm"][0] + (new[0] - obj["centre_m"][0]) * 100, 2),
                         round(obj["map_cm"][1] + (new[1] - obj["centre_m"][1]) * 100, 2)] + list(obj["map_cm"][2:])
    bottom = 0.0
    if "stack_on" in dest:
        under = next((o for o in scene["objects"] if o.get("name") == dest["stack_on"]), None)
        if under is not None:
            bottom = float(under.get("bottom_m", 0.0)) + float(under["size_m"][2])
    obj.update(centre_m=[round(v, 4) for v in new], yaw_deg=rel["block_yaw_deg"], bottom_m=round(bottom, 4),
               placed_by_flow=True)
    after = FlowSession(ctx.block_session().path / "after")
    after.save("located.json", scene)
    ST.build_map(after)
    ctx.scene, ctx.map_path = scene, after.file("collision_map.json")
    if "stack_on" in dest:
        if obj['name'] in ctx.tower:
            ctx.tower.remove(obj['name'])
        ctx.tower.append(obj["name"])
    elif ctx.tower and ctx.tower[-1] == obj['name']:
        ctx.tower.pop()


# ---------------------------------------------------------------------------------------------- steps

def _observe_scan(ctx: Context, run: Path, bins: str | None = None, refine=False, near=None,
                  observe: str = "field", refine_max: int = 0, speed: float | None = None) -> int:
    """The moving part of S1, through flow/observe.py: the observation script, the bin views, then the close
    looks (or the bounded candidate). Returns how many close-look views were added."""
    from perception import blocks as PB
    hw = client(ctx)
    if isinstance(refine, dict):
        from .refine_options import validate
        validate(refine)
        if not is_simulation(ctx):         # 有界补拍只在本机仿真验证过（doc 55 流5/板4）
            raise RuntimeError('bounded refine candidate is simulation-only; hardware support pending')
    OB.scan(run, hw=hw, script=observe, speed_deg_s=speed, sink=ctx.sink)
    if bins and OB.bin_views_path(bins).exists():
        OB.scan_bins(run, hw=hw, design=bins, speed_deg_s=speed, sink=ctx.sink)
    before = len(json.loads((run / "views.json").read_text(encoding="utf-8")))
    if not (refine is True or isinstance(refine, dict) or near is not None):
        return 0
    scene = PB.build_run(run)
    needs = None
    if near is not None:                       # a retry: look again at the blocks around the empty grip
        def needs(cube, _near=tuple(near)):
            return math.dist(OB.map_to_base(cube["map_cm"], scene.get("registration")), _near) < 0.04
    elif refine_max and not isinstance(refine, dict):
        # 2026-12-04：近看是扫描耗时的大头（实机 5 个视角 175 s、约 35 s/个）。只补最弱的
        # 前 N 块（score/coverage 升序），其余块用整场视角的结果；0 = 全补（原行为）。
        weakest = sorted((c for c in scene["cubes"] if PB.needs_refine(c)),
                         key=lambda c: (float(c.get("score") or 0.0), float(c.get("coverage") or 0.0)))
        keep = {id(c) for c in weakest[:int(refine_max)]}
        needs = lambda cube, _keep=keep: id(cube) in _keep
    located = OB._bins_in_scan(run, bins)       # look poses keep off the bins; a block in one is done
    if isinstance(refine, dict):
        OB.refine_bounded(run, scene, hw=hw, options=refine, sink=ctx.sink)
    else:
        OB.refine(run, scene, hw=hw, needs_refine=needs, bins=located, speed_deg_s=speed, sink=ctx.sink)
    return len(json.loads((run / "views.json").read_text(encoding="utf-8"))) - before


def scan(ctx: Context, bins: str | None = None, source: str | None = None, refine=False, min_views: int = 0,
         min_score: float = 0.0, refine_max: int = 0, speed: float = 0,
         observe: str = "field", **_) -> Outcome:
    """S1: scan poses -> views -> back to the observe pose -> located.json -> collision map, in
    <session>/scan_<n>/. `source`: use this located.json instead of scanning (no arm motion; for replaying a
    recorded scene)."""
    if not source:                       # before a session directory or a pose: a held block stops the run here
        if not ctx.really:
            raise RuntimeError("scan moves the arm: run with --really (or give `source:` a located.json)")
        require_empty_gripper(ctx)
    ctx.scans += 1
    # `--step scan` starts a fresh Context each call (scans = 0): without this the second scan of a session wrote
    # into scan_01 and overwrote the first one's views (2026-12-03 实机 hw1203pm_ht09).
    while (ctx.sess.path / f"scan_{ctx.scans:02d}").exists():
        ctx.scans += 1
    sub = FlowSession(ctx.sess.path / f"scan_{ctx.scans:02d}")
    if source:
        sub.save("located.json", load_json(source))
    else:
        # refine: true -- a close view of the weakly seen blocks; "block" -- of the current block (a retry)
        near = ctx.block["centre_m"] if refine == "block" and ctx.block else None
        speed = float(speed) if speed else None
        run = sub.file("scan")           # the views live in <session>/scan_<n>/scan/, as locate expects
        try:
            refined = _observe_scan(ctx, run, bins=bins, refine=refine, near=near, observe=observe,
                                    refine_max=int(refine_max or 0), speed=speed)
        except Exception as exc:
            # Z1.2 (docs/current/52): a scan that fails midway left the arm at its last (close-look) view, and the
            # next grasp was refused for starting 14 deg off the observe pose (2026-12-03 实机 hw1203pm_ht09).
            back = home(ctx)
            note = "已回观察位" if back.result == "done" else f"回观察位也失败：{back.summary}"
            raise RuntimeError(f"扫描失败：{exc}；{note}") from exc
        back = home(ctx)                 # plans start at the observe pose; the scan ends at its last view
        if back.result != "done":
            raise RuntimeError(f"扫描后回观察位失败：{back.summary}")
        views = json.loads((run / "views.json").read_text(encoding="utf-8"))
        sub.log("scan", scan_dir=str(run), views=len(views), refine_views=refined,
                observe=observe if isinstance(observe, str) else observe.get("name"),
                bin_views=(run / "bin_views.json").exists())
        ST.locate(sub, bins_design=bins)
    archive_stale_blocks(ctx)        # 名字每次扫描都会重新分配，旧的 blocks/<名字>/ 不能当当前块用
    noise = _noise_gate(ctx, sub, sub.load("located.json"), min_views, min_score)
    if isinstance(refine, dict) and ctx.scene is not None and ctx.tower:
        sub.save('located.before-tower-reconciliation.json', sub.load('located.json'))
        sub.save('located.json', OB.reconcile_towers(sub.load('located.json'), ctx.scene, ctx.tower))
    ST.build_map(sub)
    ctx.scene = sub.load("located.json")
    ctx.map_path = sub.file("collision_map.json")
    if ctx.first_scene is None:
        ctx.first_scene = ctx.scene
    n = len(blocks(ctx.scene))
    return Outcome("done" if n else "empty", f"找到 {n} 块、{len(bin_objects(ctx.scene))} 个桶"
                   + (f"；{len(noise)} 处只被不到 {min_views} 个视角看到、无贴纸，按扫描噪声去掉（{','.join(noise)}）" if noise else ""),
                   dict(blocks=n, dir=str(sub.path), noise=noise))


def relocate(ctx: Context, **_) -> Outcome:
    """Find the current block again in the latest scene (it may have been nudged by a missed grasp)."""
    ctx.load_latest()
    others = [b for b in blocks(ctx.first_scene or ctx.scene) if b["name"] != ctx.block["name"]]
    found = _find_again(ctx.scene, ctx.block, others)
    if not found:
        return Outcome("gone", f"重扫后在 {FIND_RADIUS_M * 100:.0f} cm 内找不到 {ctx.block['name']}，桌上也没有唯一的同类块")
    moved = math.dist(found["centre_m"], ctx.block["centre_m"])
    keep = {k: ctx.block[k] for k in ("failed_j5", "bin") if k in ctx.block}     # what the attempts learnt
    ctx.block = dict(found, name=ctx.block["name"], **keep)
    return Outcome("found", f"{ctx.block['name']} 偏移 {moved * 100:.1f} cm", dict(moved_cm=round(moved * 100, 1)))


def plan(ctx: Context, to="by_class", table_m=None, start=None, tuning=None, on=None, bin_mode="set",
         levels: int = TOWER_LEVELS, **_) -> Outcome:
    """S2: grasp + place + return, the whole path checked against the collision map. Nothing moves.

    to=table without table_m: the free spots of the page (free_spots), nearest first, the first that plans.
    to=stack, on=top: onto the tower this run is building (ctx.tower); with no tower yet the current block is
    its base and stays where it is (result `base`)."""
    ctx.load_latest()
    if ctx.block.get('_stack_tuning'):
        tuning = ctx.block['_stack_tuning']
        start = ctx.block['_stack_start'][:5]
    if ctx.block.get('_stack_buffer'):
        to, table_m = 'table', ctx.block['_stack_buffer']
    if ctx.block.get('_stack_attempt'):
        # This loop forbids rescans and retains exact model identities. XY alone aliases
        # a tower top to its support because they occupy the same horizontal position.
        current = next((o for o in blocks(ctx.scene) if o['name'] == ctx.block['name']), None)
    else:
        current = _find(ctx.scene, ctx.block)      # the latest scan names blocks afresh: match by position
    if current is None:
        return Outcome("gone", f"当前场景里找不到 {ctx.block['name']}")
    if current.get('confirmation') == 'uncertain':
        return Outcome('rejected', '二次观察后仍不确定，跳过抓取，不把未确认位置当真值')
    name = current["name"]
    if to == 'stack' and on == 'top' and len(ctx.tower) >= int(levels):
        return Outcome('no_destination', f'塔已经 {len(ctx.tower)} 层（上限 {levels}）')
    if name in ctx.tower and name != ctx.tower[-1]:
        return Outcome('rejected', '不能从已知塔的中间取块')
    if to == "by_class":
        from perception.bin_routing import scene_bin, capacity
        cls = ctx.block.get("class")
        if current.get("class_uncertain") or not cls:
            # 2026-12-04 实机：蓝色块被弱判成 kitchen 0.222 直接进了厨余桶。类别不确定就不硬分。
            return Outcome("class_uncertain",
                           f"{ctx.block['name']} 类别不确定（{current.get('class_votes') or '无投票'}），不做按类分桶")
        target = scene_bin(ctx.scene.get("objects", []), cls)
        if target is None:
            return Outcome("no_destination", f"{ctx.block['name']}（{cls or '类别未知'}）没有对应的桶")
        # Names are reassigned by a scan. Count accepted placements from the first scene,
        # rather than deduplicating unrelated detections that happen to share a name.
        initial = ctx.first_scene or ctx.scene
        accepted = sum(o.get('kind') == 'block' and in_bin(o, initial) == target['name']
                       for o in initial.get('objects', []))
        for done in ctx.sorted:
            if ((done.get('to') or {}).get('bin', done.get('bin')) == target['name']
                    and in_bin(done, initial) != target['name']):
                accepted += 1
        seen = sum(o.get('kind') == 'block' and in_bin(o, ctx.scene) == target['name']
                   for o in ctx.scene.get('objects', []))
        # 跨次计数（流5）：上一轮或上一个进程放进去的块，扫描可能只看得到一部分（叠在桶里、桶底贴纸），
        # 所以记下的计数也算一路，三者取最大（pipeline/run.py saved_counts 的同一条口径）。计数文件在本次
        # 会话的上级目录（data/flow/），换一个进程、下一轮都还看得见。
        saved = (BN.counts(target.get('design'), [target['name']], root=ctx.sess.path.parent)
                 or {}).get(target['name'], 0)
        count = max(accepted, seen, saved)
        if count >= capacity():
            ctx.emit("bin_full", bin=target["name"], count=count, category=cls, by="flow")
            return Outcome('no_destination', f"{target['name']} 已满（{count} 块），先清桶")
        dests = [{"bin": target["name"], "mode": bin_mode}]
    elif to == "table":
        spots = [list(table_m)] if table_m else free_spots(ctx.scene, current)[:SPOT_TRIES]
        if not spots:
            return Outcome("no_destination", f"桌面上找不到放 {ctx.block['name']} 的空位")
        dests = [{"table_m": s} for s in spots]
    elif to == "stack":
        if on == "top":
            if not ctx.tower:
                ctx.tower.append(name)
                return Outcome("base", f"{ctx.block['name']} 作塔底，不动", dict(tower=list(ctx.tower)))
            if len(ctx.tower) >= int(levels):
                return Outcome("no_destination", f"塔已经 {len(ctx.tower)} 层（上限 {levels}）")
            on = ctx.tower[-1]
        under = next((o for o in ctx.scene["objects"] if o.get("kind") == "block" and o.get("name") == on), None)
        if under is None:
            return Outcome("no_destination", f"场景里找不到要叠在下面的块 {on!r}")
        dests = [{"stack_on": under["name"]}]
    else:
        raise ValueError(f"plan: to 只允许 by_class / table / stack，收到 {to!r}")
    cmap = ctx.map_path
    gone = [o["name"] for o in ctx.sorted if (f := _find_any(ctx.scene, o)) is not None and f["name"] != name] \
        if ctx.scene is ctx.first_scene else []
    if gone:                                       # this scan still shows blocks already carried away: drop them
        bs = ctx.block_session()
        bs.save("located.json", dict(ctx.scene, objects=[o for o in ctx.scene["objects"] if o["name"] not in gone]))
        ST.build_map(bs)
        cmap = bs.file("collision_map.json")
    for dest in dests:
        task = dict(pick=name, to=dest)
        if start:
            task["start"] = list(start)
        if ctx.block.get('_stack_start'):
            task['start_j6'] = ctx.block['_stack_start'][5]
        if tuning:
            task["tuning"] = tuning
        if ctx.block.get("failed_j5"):             # a retry: close the jaw across the other faces
            task["avoid_j5"] = list(ctx.block["failed_j5"])
        p = ST.plan(ctx.block_session(), task, cmap=cmap)
        if p["ok"]:
            break
    if not p["ok"]:
        tried = f"（试了 {len(dests)} 个空位）" if len(dests) > 1 else ""
        return Outcome("rejected", "解算不通过" + tried + "：" + "；".join(str(r) for r in p["reasons"][:2]),
                       dict(reasons=p["reasons"][:5], tried=len(dests)))
    ctx.block["bin"] = dest.get("bin") or (f"on {dest['stack_on']}" if "stack_on" in dest else "table")
    ctx.block["to"] = dest
    # which solving tier each part needed (planner.grasp_tiers): anything past "full" is said in the summary
    pick_s = p["plans"][0].get("summary", {})
    place_s = p["plans"][1].get("summary", {}) if len(p["plans"]) > 1 else {}
    tiers = dict(grasp=pick_s.get("grasp_tier", "full"), place=place_s.get("place_tier", "full"))
    names = {"touching": "贴边", "pipeline": "按旧流水线口径（不避邻块）"}
    note = "；".join(f"{'抓取' if k == 'grasp' else '放置'}{names[v]}" for k, v in tiers.items() if v in names)
    aligned = (pick_s.get("grasp") or {}).get("aligned", True)
    if not aligned:
        note = "；".join(filter(None, [note, f"爪面未对正 {(pick_s.get('grasp') or {}).get('residual_deg')}°，靠合爪扳正"]))
    return Outcome("ok", f"{len(p['steps'])} 步，去 {ctx.block['bin']}" + (f"（{note}）" if note else ""),
                   dict(steps=len(p["steps"]), tiers=tiers, aligned=aligned))


def _execute(ctx: Context, phases, grip_must_hold=True, motion: str | None = None,
             correct: bool = True) -> dict:
    return EX.execute(ctx.block_session(), really=ctx.really, confirm=lambda _q: "yes",
                      backend=ctx.make_backend(), phases=phases, grip_must_hold=grip_must_hold,
                      motion=motion or ctx.motion, correct=correct, speed_deg_s=ctx.speed,
                      client=ctx.hw, owner="flow-execute")


def grasp(ctx: Context, motion: str | None = None, **_) -> Outcome:
    """S3: descend, close, lift (the plan's `pick` steps). A grip that does not hold is left to `check`."""
    r = _execute(ctx, ("pick",), grip_must_hold=False, motion=motion)
    ctx.block_session().save("grasp.json", r)
    if not r["ok"]:
        return Outcome("failed", f"抓取中途停止：{r['stopped']}", dict(stopped=r["stopped"]))
    return Outcome("done", f"抓取 {r['done']} 步完成")


def _remember_failed_jaw(ctx: Context) -> None:
    """The J5 of the grasp that closed on nothing (its plan.json), so the retry's plan turns the jaw."""
    try:
        j5 = ctx.block_session().load("plan.json")["plans"][0]["summary"]["j5"]
    except (OSError, KeyError, IndexError, TypeError, ValueError):
        return
    ctx.block.setdefault("failed_j5", []).append(float(j5))


def check(ctx: Context, slip_deg: float = SLIP_DEG, **_) -> Outcome:
    """S4: read the grasp's own log: what the grip read back, and whether J6 closed further during the lift."""
    g = ctx.block_session().load("grasp.json")
    rows = g.get("rows", [])
    grip = next((r for r in rows if r.get("kind") == "gripper" and "grip_result" in r), None)
    if grip is None:
        return Outcome("empty", "抓取记录里没有合爪这一步")
    result = grip["grip_result"]
    at_grip = grip["readback"][5]
    after = rows[-1]["readback"][5] if rows else at_grip
    data = dict(grip_result=result, j6_at_grip=at_grip, j6_after_lift=after)
    if result == "not_closed":
        return Outcome("jammed", f"夹爪没有合拢（读回 {at_grip}°）", data)
    if result not in ("holding", "dry-run"):
        _remember_failed_jaw(ctx)
        return Outcome("empty", f"空爪（读回 {at_grip}°）", data)
    if at_grip is not None and after is not None and after - at_grip >= slip_deg:
        return Outcome("slipped", f"抬起时滑脱（{at_grip}° → {after}°）", data)
    return Outcome("holding", f"夹住（读回 {at_grip}°）", data)


def back_off(ctx: Context, **_) -> Outcome:
    """Open, rise to the grasp's hover pose, go to the observe pose. Used before a retry and after a jam."""
    p = ctx.block_session().load("plan.json")
    pick = [s for s in p["steps"] if s["plan"] == "pick"]
    backend, owned = arm_backend(ctx)
    if backend is None:
        return Outcome("done", "空跑：未动")
    try:
        backend.gripper("open", 30)
        if pick:
            backend.move(pick[0]["command"][:5])
        backend.move(list(p["task"].get("start") or ST.OBSERVE))
    except Exception as exc:
        return Outcome("failed", f"退回失败：{exc}")
    finally:
        if owned:
            backend.close()
    return Outcome("done", "已张爪退回观察位")


def release_safely(ctx: Context, **_) -> Outcome:
    """S6b: get a still-held block down without carrying it anywhere new, and say where it landed (流5).

    The old `tasks/console_grasp.py` `release_safely`. Two cases. The tip is already down among the blocks
    (≤ table + 1.5 block sides): open right there, which drops the block a centimetre or two onto the table and
    beats dragging it across the other blocks. Otherwise go back to this grasp's hover pose (the plan's first
    pick step) and open there: the block lands near where it was picked, then the arm returns to the start pose.
    Nothing new is planned -- the pose it stopped at is a point on the path it already checked."""
    backend, owned = arm_backend(ctx)
    if backend is None:
        return Outcome("done", "空跑：未动")
    try:
        from planning.config import BLOCK, TABLE_Z
        from planning.route import tip
        rb = backend.readback()
        if float(tip(rb)[2]) <= TABLE_Z + 1.5 * BLOCK:
            backend.gripper("open", OPEN_J6)
            where = "在原地松手"
        else:
            p = ctx.block_session().load("plan.json")
            pick = [s for s in p["steps"] if s["plan"] == "pick"]
            start = list(p["task"].get("start") or ST.OBSERVE)
            backend.move(pick[0]["command"][:5] if pick else start)
            backend.gripper("open", OPEN_J6)
            backend.move(start)
            where = "放回抓取位置"
    except Exception as exc:
        return Outcome("failed", f"安全放下失败：{exc}")
    finally:
        if owned:
            backend.close()
    ctx.sess.log("released_safely", where=where, readback=rb)
    return Outcome("done", where)


def _count_into_bin(ctx: Context) -> int | None:
    """A block went into a bin: keep its count across runs (flow/bins.py). None for a table or a tower, and for a
    dry run -- nothing moved, so nothing was added."""
    dest = ctx.block.get("to") or {}
    if "bin" not in dest:
        return None
    design = next((o.get("design") for o in (ctx.scene or {}).get("objects", [])
                   if o.get("name") == dest["bin"]), None)
    if not ctx.really:
        ctx.sess.log("bin_count_skipped", bin=dest["bin"], design=design, note="空跑：没有真的放进桶，不计数")
        return None
    n = BN.add(design, dest["bin"], root=ctx.sess.path.parent)
    ctx.sess.log("bin_count", bin=dest["bin"], design=design, count=n)
    return n


def place(ctx: Context, motion: str | None = None, correct: bool = True, **_) -> Outcome:
    """S6: carry, release, return (the plan's `place` and `transit` steps).

    `correct` (D4/HT04, 2026-12-03): before the release, compare where the held block is by the readback with
    where the plan puts it and take up to planning.correct.TRIES small moves to get there (planning/correct.py).
    On by default; `correct: false` in a script gives R07 the "without correction" comparison run."""
    r = _execute(ctx, ("place", "transit"), motion=motion, correct=bool(correct))
    if not r["ok"]:
        return Outcome("failed", f"放置中途停止：{r['stopped']}", dict(stopped=r["stopped"]))
    count = _count_into_bin(ctx)
    ctx.sorted.append(ctx.block)
    _scene_after_place(ctx)
    if ctx.block.get('_stack_buffer'):
        ctx.sorted = [b for b in ctx.sorted if b['name'] != ctx.block['name']]
        ctx.block['_stack_buffer_complete'] = True
    return Outcome("done", f"已放到 {ctx.block.get('bin', '目标位')}")


def verify(ctx: Context, scope: str = "round", tolerance_m: float = 0.015, **_) -> Outcome:
    """S7: compare the latest scan with the one the round started from: every placed block left the table
    and nothing else moved further than tolerance_m. scope=block: stages.verify for the current block."""
    ctx.load_latest()
    if scope == "block":
        out = ST.verify(ctx.block_session(), after=ctx.scene, before=ctx.first_scene)
        return Outcome("ok" if out["ok"] else "mismatch", "；".join(c["check"] for c in out["checks"] if not c["ok"]) or "通过", out)
    before, after = blocks(ctx.first_scene), blocks(ctx.scene)
    placed = {b["name"] for b in ctx.sorted}
    skipped = list(ctx.skipped)
    sure = dict(ctx.scene, objects=[o for o in ctx.scene.get("objects", []) if not (o.get("kind") == "block" and _weak(o))])
    left = [b["name"] for b in before if b["name"] in placed and _find(sure, b)]
    # 跳过/夹空的块可能被碰动或被手指推走，它们的位置变化不是流程失败（2026-12-04 一轮的误报）
    moved = [b["name"] for b in before if b["name"] not in placed and not _find(ctx.scene, b)
             and not any(math.dist(b["centre_m"], s["centre_m"]) < 0.05 for s in skipped if "centre_m" in s)]
    after, unsure = blocks(sure), len(after) - len(blocks(sure))
    expected = len(before) - len(placed)
    ok = not left and not moved
    note = f"桌上 {len(before)} → {len(after)} 块（放走 {len(placed)}，跳过 {len(skipped)}，预期 {expected}）"
    if unsure:
        note += f"；另有 {unsure} 处疑似纸面花纹，不计"
    if before and not placed:
        note += "；注意：这一轮一块都没有放走"
    if ok and len(after) != expected:
        note += "；数量不符但无可归因的丢失，按提示处理"
    summary = "通过" if ok else "；".join(filter(None, [
        f"仍在桌上：{','.join(left)}" if left else "", f"被碰动或不见：{','.join(moved)}" if moved else "", note]))
    if ok:
        summary = note
    return Outcome("ok" if ok else "mismatch", summary, dict(left=left, moved=moved, before=len(before), after=len(after)))


def look(ctx: Context, at="tower", registration=None, **_) -> Outcome:
    result = OB.inspect_tower(ctx, at=at, registration=registration, speed_deg_s=ctx.speed)
    return Outcome(result['result'], result.get('reason', result['result']), result)


def home(ctx: Context, **_) -> Outcome:
    backend, owned = arm_backend(ctx)
    if backend is None:
        return Outcome("done", "空跑：未动")
    try:
        backend.move(ST.OBSERVE)
    except Exception as exc:
        return Outcome("failed", f"回观察位失败：{exc}")
    finally:
        if owned:
            backend.close()
    return Outcome("done", "已回观察位")


STEPS: dict[str, Callable[..., Outcome]] = dict(scan=scan, relocate=relocate, plan=plan, grasp=grasp, check=check,
                                                back_off=back_off, place=place, release_safely=release_safely,
                                                verify=verify, look=look, home=home)


def order_blocks(scene: dict, order: str = "reach") -> list[dict]:
    bs = blocks(scene)
    if order == "reach":
        return sorted(bs, key=lambda o: math.hypot(*o["centre_m"]))
    if order == "scene":
        return bs
    raise ValueError(f"order 只允许 reach / scene，收到 {order!r}")


def now() -> float:
    return time.time()

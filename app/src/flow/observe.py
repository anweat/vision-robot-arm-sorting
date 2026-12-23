"""会动臂的观察：观察脚本、整场扫描、桶视角、近看补拍、叠层测高补拍、有界补拍、塔复看。

全部走 src/hardware/client.py（`Client` / `Arm`），不再经过旧 `/api` 控制台。

一次拍照的顺序（docs/current/54 §3.4）：
  1. `Client.wait_still()`：连续两次回读一致，记下时间 t；
  2. `Client.detect(..., after=t)`：取这之后的画面和检测。返回的 jpeg 就是模型看到的那一张，所以不再单独取帧；
  3. 再读 `motion/state`：回读没变才采用，变了就重拍（`SHOT_TRIES` 次）。

检测结果随视角一起写进 views.json（`detections`、`official`），计算层直接读，不再自己跑模型
（perception/blocks.py 的 detections 见到 views.json 里的 `detections` 就直接用）。

来源（doc 55 流2）：pipeline/observe.py（脚本的读取、检查、执行）、pipeline/field_scan.py（整场扫描、桶视角）、
pipeline/run.py 的 `refine`（近看补拍）、pipeline/stack_scan.py 的 `scan`（叠层测高补拍）、
pipeline/observation.py（有界补拍、塔信息合并）、flow/inspection.py（塔复看）。
原 flow/stages.py 的 scan 靠临时替换 `run.needs_refine` 选要近看的块，这里改成参数 `needs_refine` 传进来。

    hw = Client()
    run_dir = scan(hw=hw)                                        # 整场扫描（动臂）
    scene = refine(run_dir, build_scene(run_dir), hw=hw)         # 近看补拍（动臂）
    scan_stack(run_dir, hw=hw, bins_design="bins_acrylic_v2_pair")
    inspect_tower(ctx, hw=hw)                                    # 塔复看（动臂）
"""
from __future__ import annotations

import contextlib
import copy
import json
import math
import shutil
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
for _sub in ("", "spatial", "vision"):
    _p = str(ROOT / "src" / _sub) if _sub else str(ROOT / "src")
    if _p not in sys.path:
        sys.path.insert(0, _p)

from hardware.client import RemoteError  # noqa: E402

SCRIPTS = ROOT / "config" / "observe"
RUNS = ROOT / "data" / "runs" / "pipeline"
SCAN_SCRIPT = "field"
BLOCK_MODEL = "blocks4"          # 本组四类贴纸：扫描里找块用这个
OFFICIAL_MODEL = "official"      # 课程垃圾模型：脚本写 board: true 时，在同一张图上再跑一次
SETTLE_S = 0.8                   # 两次回读相隔这么久、各关节相差 <= STILL_TOLERANCE_DEG 才算停稳
STILL_TOLERANCE_DEG = 1.0
SHOT_TRIES = 3                   # 拍一张最多试几次：每次拍完再确认没动
OWNER = "flow-observe"

TOP = ("name", "title", "j5", "settle_s", "pause_s", "board", "on_blocked", "event", "end", "views", "note")
VIEW_KEYS = ("pose", "name", "settle_s", "pause_s", "board", "j5", "note")
DEFAULTS = dict(j5="roll_zero", settle_s=SETTLE_S, pause_s=0.0, board=True, on_blocked="skip",
                event="scan_view", end=None)


class Blocked(RuntimeError):
    """去某个视角的路被桶、平台或桌面挡住；`on_blocked` 决定跳过还是停下。"""


# -------------------------------------------------------------------------------- observation scripts

def _parse(path: Path):
    text = path.read_text(encoding="utf-8")
    if path.suffix == ".json":
        return json.loads(text)
    from .miniyaml import load
    return load(text)


def names() -> list[str]:
    return sorted(p.stem for p in SCRIPTS.glob("*.yaml")) + sorted(p.stem for p in SCRIPTS.glob("*.json"))


def problems(script) -> list[str]:
    """脚本形状哪里不对（[] 表示没有问题）；限位和路径是 `check` 的事。"""
    out = []
    if not isinstance(script, dict):
        return ["not a mapping"]
    out += [f"unknown key {k!r}" for k in script if k not in TOP]
    views = script.get("views")
    if not isinstance(views, list) or not views:
        return out + ["views: a non-empty list is needed"]
    if script.get("on_blocked", "skip") not in ("skip", "stop"):
        out.append("on_blocked: skip or stop")
    j5 = script.get("j5", "roll_zero")
    if j5 != "roll_zero" and not _num(j5):
        out.append("j5: roll_zero or a number")
    end = script.get("end")
    if end not in (None, "observe") and not _pose(end, (4,)):
        out.append("end: null, observe or [J1, J2, J3, J4]")
    for k in ("settle_s", "pause_s"):
        if k in script and not (_num(script[k]) and script[k] >= 0):
            out.append(f"{k}: a number >= 0")
    for i, v in enumerate(views):
        where = f"views[{i}]"
        if not isinstance(v, dict):
            out.append(f"{where}: a mapping with pose")
            continue
        if not _pose(v.get("pose"), (4, 5)):
            out.append(f"{where}.pose: [J1, J2, J3, J4] or [J1..J5], numbers")
        for k in ("settle_s", "pause_s"):
            if k in v and not (_num(v[k]) and v[k] >= 0):
                out.append(f"{where}.{k}: a number >= 0")
        if "j5" in v and v["j5"] != "roll_zero" and not _num(v["j5"]):
            out.append(f"{where}.j5: roll_zero or a number")
    return out


def _num(v) -> bool:
    return isinstance(v, (int, float)) and not isinstance(v, bool)


def _pose(v, lengths) -> bool:
    return isinstance(v, list) and len(v) in lengths and all(_num(x) for x in v)


def load(script) -> dict:
    """按名字（config/observe/<name>.yaml|json）、路径或 dict 读一个脚本；检查过、默认值填好。"""
    if isinstance(script, dict):
        raw, source = script, "<dict>"
    else:
        p = Path(script)
        if not p.exists():
            named = [SCRIPTS / f"{script}{ext}" for ext in (".yaml", ".json")]
            p = next((x for x in named if x.exists()), p)
        if not p.exists():
            raise FileNotFoundError(f"no observation script {script!r} (have: {', '.join(names())})")
        raw, source = _parse(p), str(p)
    bad = problems(raw)
    if bad:
        raise ValueError(f"{source}: " + "; ".join(bad))
    out = dict(DEFAULTS, **{k: v for k, v in raw.items() if k != "views"}, source=source)
    out["views"] = []
    for i, v in enumerate(raw["views"]):
        view = dict(v)
        view.setdefault("name", f"view_{i:02d}")
        for k in ("settle_s", "pause_s", "board", "j5"):
            view.setdefault(k, out[k])
        out["views"].append(view)
    return out


def roll(j5) -> int:
    """J5：`roll_zero` 取 config/arm_limits.json 的 gripper.roll_zero_deg，否则按给定的角度。"""
    return roll_zero() if j5 == "roll_zero" else int(round(j5))


def command(view: dict) -> list[int]:
    """这个视角的 [J1..J5]。"""
    p = [int(round(x)) for x in view["pose"]]
    return p if len(p) == 5 else p + [roll(view["j5"])]


def scan_poses(script=SCAN_SCRIPT) -> list[list[float]]:
    """观察脚本里各视角的 [J1..J4]（原来的 field_scan.SCAN_POSES）。"""
    return [list(v["pose"][:4]) for v in load(script)["views"]]


def _config(name: str) -> dict:
    return json.loads((ROOT / "config" / name).read_text(encoding="utf-8"))


def _limits() -> dict:
    """运行时的关节范围：course_limits_deg，J2-J4 的下界放到 runtime.j234_lower_deg（teleop 的 runtime_config
    就是这么合的）；hardware/motion.py 再把 J5 收到 90..175（J5 送到 182 会停在 174，2026-12-03）。"""
    cfg = _config("arm_limits.json")
    out = {int(j): [float(lo), float(hi)] for j, (lo, hi) in cfg["course_limits_deg"].items()}
    low = float(cfg.get("runtime", {}).get("j234_lower_deg", 0))
    for j in (2, 3, 4):
        out[j][0] = min(out[j][0], low)
    out[5][1] = min(out[5][1], 175.0)
    return out


def roll_zero() -> int:
    return int(_config("arm_limits.json")["gripper"].get("roll_zero_deg", 92))


def open_deg() -> int:
    return int(_config("arm_limits.json")["gripper"].get("open_deg", 30))


def _observe_pose() -> list[int]:
    from .stages import OBSERVE
    return list(OBSERVE)


def _guard(obstacles=()):
    from perception.paths import Guard
    return Guard.from_limits(obstacles=list(obstacles))


def map_to_base(map_cm, registration=None) -> tuple[float, float]:
    """地图厘米 -> 基座米。只做平移：和 console_grasp.map_to_base 一致，注册的 yaw 不用在这里。"""
    origin = (registration or {}).get("map_origin_base_cm") or (0.0, 0.0)
    return origin[0] / 100 + map_cm[0] / 100, origin[1] / 100 + map_cm[1] / 100


def _look_margin() -> float:
    """块中心离桶口这么近就算已经在桶里，不再补看（config/sorting.json bins.look_margin_cm）。"""
    return float(_config("sorting.json")["bins"].get("look_margin_cm", 1.0)) / 100


def _limited(pose) -> str | None:
    """姿态超出运行时关节范围的原因，或 None。"""
    lim = _limits()
    for j in sorted(lim):
        v = pose[j - 1] if j - 1 < len(pose) else None
        if v is None:
            continue
        lo, hi = lim[j]
        if not lo <= float(v) <= hi:
            return f"J{j} {v} 超出 {lo:g}..{hi:g}"
    return None


def _legs(guard, here, goal) -> list[list[float]] | None:
    """从 here 到 goal（[J1..J4]）的路点：直走，或先从桶上方绕（console_grasp.move_to 的走法）；走不通 None。"""
    from perception.paths import HIGH_LEG
    here, goal = list(here[:4]), list(goal[:4])
    if guard.refusal(here, goal) is None:
        return [goal]
    path = [[here[0], *HIGH_LEG[1:]], [goal[0], *HIGH_LEG[1:]], goal]
    at = here
    for leg in path:
        if guard.refusal(at, leg) is not None:
            return None
        at = leg
    return path


def check(script, start=None, obstacles=None) -> list[dict]:
    """离线核对，不动臂：每个视角的关节范围、平台余量，以及从上一个视角到它的路。
    行 {view, name, pose, ok, platform_cm, path, note}；`path` 取 direct / around / blocked。"""
    sc = load(script)
    j6 = open_deg()
    guard = _guard(obstacles or ())
    rows = []
    here = [int(v) for v in (start or _observe_pose())][:4]
    for n, v in enumerate(sc["views"]):
        cmd = command(v)
        row = dict(view=n, name=v["name"], pose=cmd, ok=True, path="direct", note="")
        bad = _limited(cmd + [j6])
        if bad:
            row.update(ok=False, note=f"limits: {bad}")
        row["platform_cm"] = round(float(guard.platform_clearance(cmd[:4])) * 100, 2)
        why = guard.refusal(here, cmd[:4])
        if why is not None:
            if _legs(guard, here, cmd[:4]) is not None:
                row["path"] = "around"
            else:
                row.update(ok=False, path="blocked", note=why.reason)
        rows.append(row)
        if row["ok"]:
            here = cmd[:4]
    return rows


# ------------------------------------------------------------------------------------------ one picture

@contextlib.contextmanager
def _lease(hw=None, arm=None, owner: str = OWNER):
    """(arm, hw)：给了 arm 就用它（复用租约），否则从 hw 取租约并在退出时释放。"""
    if arm is not None:
        yield arm, (hw or arm.client)
        return
    if hw is None:
        from hardware.client import Client
        hw = Client()
    with hw.control(owner) as held:
        yield held, hw


def _same(now: dict, was: list, tolerance_deg: float) -> bool:
    """两次回读一致、都没有在动、夹爪也没变：这张照片和那次静止是同一次。"""
    rb = now.get("readback_deg") or []
    if now.get("moving") or len(rb) != len(was):
        return False
    return all(a is not None and b is not None and abs(a - b) <= tolerance_deg for a, b in zip(rb, was))


def shot(hw, board: bool = False, settle_s: float = SETTLE_S, tolerance_deg: float = STILL_TOLERANCE_DEG,
         tries: int = SHOT_TRIES, still_timeout_s: float = 10.0) -> dict:
    """一帧和它带来的检测，按 54 §3.4 的顺序：确认静止 -> 取这之后的检测和画面 -> 再确认没动，动了重拍。

    `board`：在同一张图上再跑一次 official 模型（课程垃圾模型），结果放进 `official`。
    返回 {jpeg, pose, stamp, seq, size, detections, official, attempts, t}。"""
    if tries < 1:
        raise ValueError("tries 至少 1")
    for attempt in range(1, tries + 1):
        still = hw.wait_still(settle_s=settle_s, tolerance_deg=tolerance_deg, timeout_s=still_timeout_s)
        t, pose = still["t"], still["readback_deg"]
        seen = hw.detect(BLOCK_MODEL, after=t)
        official = _official(hw, seen["jpeg"]) if board else None
        now = hw.state()
        if _same(now, pose, tolerance_deg):
            return dict(jpeg=seen["jpeg"], pose=pose, stamp=seen["stamp"], seq=seen["seq"], size=seen["size"],
                        detections=seen["results"], official=official, attempts=attempt, t=time.time())
    raise RuntimeError(f"{tries} 次拍照，手臂在拍的时候都动了；没有可用的一张")


def _official(hw, jpeg: bytes) -> list[dict]:
    """同一张图上的 official 检测：模型不在（unavailable）就算没有，不影响这次观察。"""
    try:
        return hw.detect(OFFICIAL_MODEL, image=jpeg)["results"]
    except RemoteError as exc:
        if exc.code == "offline":
            raise
        return []


def _row(s: dict, image_name: str, command, **extra) -> dict:
    row = dict(image=image_name, readback=s["pose"], command=list(command), t=s["t"], stamp=s["stamp"], seq=s["seq"],
               size=s["size"], detections=s["detections"], attempts=s["attempts"])
    if s["official"] is not None:
        row["official"] = s["official"]
    row.update(extra)
    return row


def _go(arm, guard, here, cmd, speed_deg_s: float | None = None) -> dict:
    """走到 cmd（[J1..J5]）：直走或从桶上方绕，J6 不动；走不通抛 Blocked。"""
    path = _legs(guard, here, cmd[:4])
    if path is None:
        raise Blocked(f"去 {list(cmd[:4])} 的路被挡住")
    return arm.move([[*leg[:4], cmd[4], None] for leg in path], speed_deg_s=speed_deg_s)


def _emit(sink, event: str, **fields) -> None:
    if sink is not None:
        sink(event, **fields)


def _rel(path: Path, base: Path = ROOT) -> str:
    path = Path(path)
    return str(path.relative_to(base)) if path.is_relative_to(base) else str(path)


def _extra(view: dict) -> dict:
    """视角自己带的键（桶编号、脚本里自定义的），原样写进 views.json 和事件。"""
    return {k: x for k, x in view.items() if k not in VIEW_KEYS}


# -------------------------------------------------------------------------------------- scripts, arm

def visit(script, run_dir, hw=None, arm=None, views_file: str = "views.json", image: str = "view_{i:02d}.jpg",
          append: bool = False, rel_to: Path = ROOT, obstacles=(), speed_deg_s: float | None = None,
          sink=None) -> list[dict]:
    """按脚本走一遍视角，每个视角拍一张；<run_dir>/<views_file> 每拍一张就写一次（半路停下也留着已拍的）。

    `image`：文件名模板（{i} 是 views_file 里的序号，{name} 是视角名，其他键也能用）。append：接着已有的
    views_file 往后写。会动臂；出错时先回观察位再抛（别把臂留在某个近看姿态），Ctrl-C 则停在原地。"""
    sc = load(script)
    run_dir = Path(run_dir)
    run_dir.mkdir(parents=True, exist_ok=True)
    path = run_dir / views_file
    views = json.loads(path.read_text(encoding="utf-8")) if append and path.exists() else []
    rel = _rel(run_dir, rel_to)
    guard = _guard(obstacles)
    with _lease(hw, arm) as (a, client):
        try:
            for n, v in enumerate(sc["views"]):
                cmd = command(v)
                here = client.state()["readback_deg"]
                if _legs(guard, here, cmd[:4]) is None:
                    why = guard.refusal(here, cmd[:4])
                    reason = why.reason if why is not None else "no way to this view"
                    _emit(sink, "scan_view_skipped", run=rel, view=n, name=v["name"], pose=cmd, reason=reason)
                    if sc["on_blocked"] == "stop":
                        raise Blocked(reason)
                    continue
                _go(a, guard, here, cmd, speed_deg_s)
                if v["pause_s"]:
                    time.sleep(float(v["pause_s"]))
                s = shot(client, board=bool(v["board"]), settle_s=float(v["settle_s"]))
                i = len(views)
                name = image.format(i=i, **{k: x for k, x in v.items() if k != "pose"})
                (run_dir / name).write_bytes(s["jpeg"])
                views.append(_row(s, name, cmd, name=v["name"], script=sc.get("name"), **_extra(v)))
                path.write_text(json.dumps(views, indent=1, ensure_ascii=False), encoding="utf-8")
                _emit(sink, sc["event"], run=rel, view=i, pose=s["pose"], name=v["name"],
                      detections=[(d.get("label"), d.get("conf")) for d in s["detections"]], **_extra(v))
            end = sc.get("end")
            if end is not None:
                goal = _observe_pose() if end == "observe" else [int(round(x)) for x in end]
                _go(a, guard, client.state()["readback_deg"], goal + [roll_zero()], speed_deg_s)
        except Exception:                         # Ctrl-C（KeyboardInterrupt）不在内：人要它停，就不再动
            try:                                  # 异常后回观察位：臂可能停在某个近看姿态
                _go(a, guard, client.state()["readback_deg"], _observe_pose() + [roll_zero()], speed_deg_s)
            except Exception:                     # noqa: BLE001  回不去（断线）就按原异常处理
                pass
            raise
    return views


def scan(run: Path | None = None, hw=None, script=SCAN_SCRIPT, speed_deg_s: float | None = None, sink=None) -> Path:
    """整场扫描（默认 config/observe/field.yaml）到 <run>/views.json。会动臂。"""
    run = Path(run) if run is not None else RUNS / time.strftime("%Y%m%d_%H%M%S")
    visit(script, run, hw=hw, speed_deg_s=speed_deg_s, sink=sink)
    if not (run / "views.json").exists():          # 每个视角都被跳过：空的扫描，不是缺文件
        (run / "views.json").write_text("[]")
    return run


def bin_views_path(design: str) -> Path:
    return ROOT / "config" / f"bin_views_{design}.json"


def bin_views_script(design: str | None = None, only=None) -> dict:
    """config/bin_views_<design>.json 变成一个观察脚本：每个桶一个视角，不要 official，最后回观察位。"""
    cfg = json.loads(bin_views_path(design or "bins_acrylic_v1").read_text(encoding="utf-8"))
    views = [dict(pose=list(pose), name=f"bin_{number}", bin=int(number), board=False)
             for number, pose in sorted(cfg["views"].items(), key=lambda kv: int(kv[0]))
             if only is None or int(number) in only]
    return dict(name=f"bin_views_{cfg.get('design', design)}", views=views, event="bin_view", end="observe",
                on_blocked="stop")       # 去某个桶视角的路被挡住就停下（2026-11-21 之前的行为）


def scan_bins(run: Path, hw=None, design: str | None = None, only=None, speed_deg_s=None, sink=None) -> Path:
    """每个桶一张贴纸照片（姿态来自 config/bin_views_<design>.json）。写在整场扫描旁边：
    bin_views.json + bin_view_<n>.jpg；views.json 仍是地图自己的（这些视角越过纸面，会把正射图弄脏）。
    结束后回观察位。会动臂。"""
    run = Path(run)
    sc = bin_views_script(design, only)
    if sc["views"]:
        run.mkdir(parents=True, exist_ok=True)
        visit(sc, run, hw=hw, views_file="bin_views.json", image="bin_view_{bin}.jpg",
              speed_deg_s=speed_deg_s, sink=sink)
    else:
        (run / "bin_views.json").write_text("[]")
    return run


# ------------------------------------------------------------------------------------ near look (refine)

def _load_scan(run: Path):
    from perception.scan import Scan
    scan = Scan(Path(run))
    scan.register()
    scan.camera_poses()
    return scan


def _load_views(run: Path):
    from perception import stack as S
    scan = _load_scan(run)
    return scan, S.views_of(scan, S.DET_CONF)


def refine(run, scene: dict, hw=None, arm=None, needs_refine=None, bins=None, used_poses=None, obstacles=(),
           speed_deg_s: float | None = None, settle_s: float = SETTLE_S, sink=None) -> dict:
    """近看补拍：给只被部分看到或弱检出的块各补一个近视角，再从全部视角重建场景。

    `needs_refine(cube) -> bool`：挑哪些块补看（默认 perception/blocks.needs_refine）。原 stages.scan 靠临时
    替换 run.needs_refine 来选，这里由调用方传进来。`bins`：桶（BinSet，有 containing）；块已经在桶里的不再补看。
    `used_poses`：已经用过的近看姿态（集合，会被更新），同一个姿态不再拍第二张。会动臂。"""
    from perception import blocks as PB
    import solve
    needs_refine = needs_refine or PB.needs_refine
    run = Path(run)
    margin = _look_margin()
    weak = [c for c in scene["cubes"]
            if needs_refine(c) and not (bins is not None and bins.containing(
                map_to_base(c["map_cm"], scene.get("registration")), margin))]
    if not weak:
        return scene
    views = json.loads((run / "views.json").read_text(encoding="utf-8"))
    used = used_poses if used_poses is not None else set()
    guard = _guard(obstacles)
    with _lease(hw, arm) as (a, client):
        for c in weak:
            here = client.state()["readback_deg"]
            look = solve.look_pose(map_to_base(c["map_cm"], scene.get("registration")), here, obstacles)
            if look is None:
                _emit(sink, "refine_skipped", cube=c["map_cm"], reason="没有能拍到它、又不碰桶的近看姿态")
                continue
            key = tuple(int(round(v)) for v in look)
            if key in used:
                _emit(sink, "refine_skipped", cube=c["map_cm"], reason="already used inspection pose; keep uncertain")
                continue
            used.add(key)
            cmd = [*look, roll_zero()]
            began = time.time()
            try:
                _go(a, guard, here, cmd, speed_deg_s)
            except RemoteError as exc:             # 限位、起点不符：这个视角放弃，判它不确定
                if exc.code == "offline":
                    raise
                _emit(sink, "refine_skipped", cube=c["map_cm"], reason=str(exc))
                continue
            except Blocked as exc:
                _emit(sink, "refine_skipped", cube=c["map_cm"], reason=str(exc))
                continue
            moved = time.time()
            s = shot(client, settle_s=settle_s)
            name = f"view_{len(views):02d}.jpg"
            (run / name).write_bytes(s["jpeg"])
            views.append(_row(s, name, cmd, refine_for=c["map_cm"]))
            _emit(sink, "refine_timing", cube=c["map_cm"], move_s=round(moved - began, 1),
                  shot_s=round(time.time() - moved, 1))
            _emit(sink, "refine_view", cube=c["map_cm"], pose=s["pose"])
    (run / "views.json").write_text(json.dumps(views, indent=1, ensure_ascii=False), encoding="utf-8")
    return PB.build_run(run)


# --------------------------------------------------------------------------------- bounded observation

def weak(cube: dict) -> bool:
    """只被一个视角看到、覆盖/得分不够、或检测器给的是近似值：这块只能算不确定。"""
    detector = cube.get("detector") or {}
    return ((cube.get("checks") or {}).get("result") in ("no roi", "conflict")
            or cube.get("coverage", 0) < .98 or cube.get("score", 0) < .4
            or bool(detector.get("approx")) or detector.get("views") == 1)


def refine_bounded(folder, scene: dict, hw=None, options=None, needs_refine=None, obstacles=(), arm=None,
                   speed_deg_s: float | None = None, settle_s: float = SETTLE_S, sink=None) -> dict:
    """有界补拍：最多 `max_views` 张、最多 `rounds` 轮，每次只给一个弱块补一个视角。

    不因为没有第二次观察就删块；没解决的块保持 uncertain。`options` 由 flow/refine_options.py 校验。
    结果写 <folder>/bounded_observation.json 和 scene.json。会动臂。"""
    from .refine_options import validate
    config = validate(options if options is not None else dict())
    folder = Path(folder)
    used: set = set()
    attempts: dict = {}
    total = 0
    rounds = []

    def identity(c):
        return tuple(round(float(v) / 2) * 2 for v in c["map_cm"])

    for number in range(1, config["rounds"] + 1):
        selected = [c for c in scene["cubes"] if config["mode"] == "all" or weak(c)]
        selected = copy.deepcopy(selected)
        if not selected or total >= config["max_views"]:
            break
        added = 0
        for cube in selected:
            if total >= config["max_views"]:
                break
            key = identity(cube)
            if attempts.get(key, 0) >= config["rounds"]:
                continue
            bx, by = map_to_base(cube["map_cm"], scene.get("registration"))
            if math.hypot(bx, by) <= .145:        # 离基座太近：近看姿态够不到（原来是 G.map_to_base 的判据）
                continue
            attempts[key] = attempts.get(key, 0) + 1
            before = len(json.loads((folder / "views.json").read_text(encoding="utf-8")))
            scene = refine(folder, scene, hw=hw, arm=arm, needs_refine=lambda c, xy=cube["map_cm"]: math.dist(c["map_cm"], xy) < .8,
                           used_poses=used, obstacles=obstacles, speed_deg_s=speed_deg_s, settle_s=settle_s, sink=sink)
            count = len(json.loads((folder / "views.json").read_text(encoding="utf-8"))) - before
            if count > 1:
                raise RuntimeError("one candidate unexpectedly produced multiple views")
            total += count
            added += count
        row = dict(round=number, views=added, states=dict(uncertain=sum(weak(c) for c in scene["cubes"])))
        rounds.append(row)
        _emit(sink, "observe_round", **row)
        if not added:
            break
    for cube in scene["cubes"]:
        cube["confirmation"] = "uncertain" if weak(cube) else "confirmed"
        cube["position_source"] = "scan"
        if cube["confirmation"] == "confirmed":
            cube["last_seen_at"] = time.time()
    report = dict(config=config, rounds=rounds, added_views=total, scene=scene,
                  limits=["No deletion without independent visibility/occlusion evidence.",
                          "Known towers must be supplied as obstacles before capture; no fourth-layer inference."])
    (folder / "bounded_observation.json").write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    (folder / "scene.json").write_text(json.dumps(scene, ensure_ascii=False, indent=2), encoding="utf-8")
    return scene


def reconcile_towers(observed: dict, previous: dict, tower) -> dict:
    """执行过的塔沿用执行几何：在已知脚印上的检测是证据，不是新出现的一块。"""
    scene = copy.deepcopy(observed)
    known = [copy.deepcopy(o) for o in previous.get("objects", []) if o.get("name") in tower]
    if not known:
        return scene
    footprint = known[0]["centre_m"]
    scene["objects"] = [o for o in scene["objects"]
                        if o.get("kind") != "block" or math.dist(o["centre_m"][:2], footprint[:2]) > .02]
    reserved = {o["name"] for o in known}
    occupied = reserved | {o["name"] for o in scene["objects"]}
    for obj in scene["objects"]:
        if obj["name"] in reserved:
            name = "observed_" + obj["name"]
            while name in occupied:
                name = "observed_" + name
            obj["name"] = name
            occupied.add(name)
    for obj in known:
        obj.update(position_source="execution", confirmation="uncertain")
        scene["objects"].append(obj)
    for index, obj in enumerate(scene["objects"], 1):
        obj["id"] = index
    return scene


# ----------------------------------------------------------------------------------- stacked height views

def _bins_in_scan(run: Path, design: str | None):
    """config 里这个设计的桶（有 bin_views.json 就用找到的位置），没有设计名就是 None。"""
    from perception import bins as PB
    if not design:
        return None
    found = PB.BinSet(design)
    if (Path(run) / "bin_views.json").exists():
        PB.locate_run(Path(run), found, _guard().table_z)
    return found


def _columns(run: Path, design: str | None):
    from perception import stack as S
    scan = _load_scan(run)
    bins = S.bins_in_map(scan, _bins_in_scan(run, design))
    solver = S.Solver(S.views_of(scan, S.DET_CONF), bins)
    return scan, bins, S.columns(solver, solver.hypotheses())


def _take(arm, hw, run_dir: Path, views: list, views_path: Path, cmd, guard, purpose: str, settle_s: float,
          speed_deg_s, sink, rel: str, extra=None):
    """拍一个（整场或测高）视角；路走不通就跳过这个视角，其他视角照样拍。"""
    try:
        _go(arm, guard, hw.state()["readback_deg"], cmd, speed_deg_s)
    except RemoteError as exc:
        if exc.code == "offline":
            raise
        _emit(sink, "stack_view_skipped", run=rel, pose=list(cmd[:4]), purpose=purpose, reason=str(exc))
        return None
    except Blocked as exc:
        _emit(sink, "stack_view_skipped", run=rel, pose=list(cmd[:4]), purpose=purpose, reason=str(exc))
        return None
    s = shot(hw, board=False, settle_s=settle_s)
    name = f"view_{len(views):02d}.jpg"
    (run_dir / name).write_bytes(s["jpeg"])
    row = _row(s, name, cmd, purpose=purpose, **(extra or {}))
    views.append(row)
    views_path.write_text(json.dumps(views, indent=1, ensure_ascii=False), encoding="utf-8")
    _emit(sink, "stack_view", run=rel, view=len(views) - 1, pose=s["pose"], purpose=purpose)
    return row


def scan_stack(run: Path | None = None, hw=None, bins_design: str | None = None, field_poses=None,
               plan_only: bool = False, speed_deg_s: float | None = None, settle_s: float = SETTLE_S,
               sink=None) -> Path:
    """整场视角，再按它们算出测高要补的视角并拍完；都在 <run>/views.json（purpose 记 field / height），
    测高的计划写 <run>/height_plan.json。会动臂。

    低视角先拍：低视角的夹爪在地图近排上方约 5 cm，站在那里的叠塔会挡路（和整场扫描本身一样，doc 41 §6）。
    等到高视角的块位置都成了障碍物再拍，7 个仿真用例里每个都会跳过 2-3 个低视角（2026-11-21）。"""
    from perception import stack as S
    run = Path(run) if run is not None else ROOT / "data" / "runs" / "stack_scan" / time.strftime("%Y%m%d_%H%M%S")
    run.mkdir(parents=True, exist_ok=True)
    poses = [list(p) for p in (field_poses or scan_poses())]
    views: list[dict] = []
    views_path = run / "views.json"
    rel = _rel(run)
    guard = _guard()
    with _lease(hw) as (arm, client):
        for p in poses:
            _take(arm, client, run, views, views_path, [*p[:4], roll_zero()], guard, "field", settle_s,
                  speed_deg_s, sink, rel)
        scan_, bins, cols = _columns(run, bins_design)
        here = client.state()["readback_deg"]
        plan = S.plan_views(cols, scan_.base_T_map, here, guard, bins)
        (run / "height_plan.json").write_text(json.dumps(dict(
            columns=[{str(k): [round(float(x) * 100, 2) for x in v] for k, v in c["levels"].items()} for c in cols],
            views=plan), indent=1), encoding="utf-8")
        if not plan_only:
            cols_obstacles = S.column_obstacles(cols, scan_.base_T_map, guard.table_z, bins)
            guard_with = guard.plus(cols_obstacles)
            for p in plan:
                _take(arm, client, run, views, views_path, [*list(p["pose"])[:4], roll_zero()], guard_with, "height",
                      settle_s, speed_deg_s, sink, rel, dict(gain=p["gain"]))
    if not views_path.exists():
        views_path.write_text("[]")
    return run


# -------------------------------------------------------------------------------------- tower inspection

def capture_views(folder, poses, registration: Path, hw=None, speed_deg_s: float | None = None,
                  settle_s: float = SETTLE_S, sink=None) -> list[dict]:
    """已知塔的复看：把注册用的那些视角记进 folder，再按 poses 走一遍、各拍一张。会动臂。"""
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    rows = []
    for i, row in enumerate(json.loads((registration / "views.json").read_text(encoding="utf-8"))):
        name = f"registration-{i:02d}.jpg"
        shutil.copyfile(registration / row["image"], folder / name)
        rows.append(dict(row, image=name, registration_only=True))
    guard = _guard()
    with _lease(hw) as (arm, client):
        for i, item in enumerate(poses):
            cmd = [int(round(v)) for v in item["pose"][:4]] + [roll_zero()]
            _go(arm, guard, client.state()["readback_deg"], cmd, speed_deg_s)
            s = shot(client, board=False, settle_s=settle_s)
            name = f"current-{i:02d}.jpg"
            (folder / name).write_bytes(s["jpeg"])
            rows.append(_row(s, name, cmd, registration_only=False))
            (folder / "views.json").write_text(json.dumps(rows, ensure_ascii=False, indent=2), encoding="utf-8")
    return rows


def verify_tower(folder, layers: int, map_cm, category: str | None = None) -> dict:
    """存下的照片 -> 推导出的 known_level.json：只拟合已知顶层的水平位置，不做多层假设搜索、不动臂。"""
    from perception import stack as S
    folder = Path(folder)
    _, views = _load_views(folder)
    result = S.verify_known_views(views, layers, map_cm, category)
    (folder / "known_level.json").write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return result


def inspect_tower(ctx, at: str = "tower", registration=None, hw=None, speed_deg_s: float | None = None,
                  settle_s: float = SETTLE_S, sink=None) -> dict:
    """塔复看：在已知塔的位置规划 2-3 个独立视角，拍完只核对顶层；执行几何不被图像改写。

    `ctx`：flow/steps.py 的 Context（要 really、sess、scene、tower、load_latest、emit）。会动臂；
    没有 really、没有硬件客户端都不动。"""
    import numpy as np
    from perception import stack as S
    if at != "tower":
        raise ValueError("only known tower inspection is implemented")
    if not getattr(ctx, "really", False):
        raise RuntimeError("塔复看会动臂：要 really=True")
    hw = hw or getattr(ctx, "hw", None)
    if hw is None:
        raise RuntimeError("塔复看需要硬件客户端（ARM_HARDWARE）；没有就不动")
    ctx.load_latest()
    layers = len(ctx.tower)
    if not 2 <= layers <= 3:
        raise ValueError("known tower must have 2..3 layers")
    top = next(o for o in ctx.scene["objects"] if o["name"] == ctx.tower[-1])
    if registration is None:
        dirs = sorted(ctx.sess.path.glob("scan_*/scan/views.json"))
        if not dirs:
            raise ValueError("no registration scan available")
        registration = dirs[-1].parent
    registration = Path(registration)
    scan, _ = _load_views(registration)
    base = np.array([*top["centre_m"][:2], 0, 1.0])
    xy = ((np.linalg.inv(scan.base_T_map) @ base)[:2] * 100).tolist()
    columns = [dict(levels={lv: np.asarray(xy) / 100 for lv in S.LEVELS}, ids=set())]
    guard = _guard(S.column_obstacles(columns, scan.base_T_map, _guard().table_z))
    poses = S.plan_known_views(layers, xy, scan.base_T_map, hw.state()["readback_deg"], guard)
    existing = list(ctx.sess.path.glob("look_*"))
    folder = ctx.sess.path / f"look_{len(existing) + 1:03d}"
    folder.mkdir(parents=True)
    (folder / "poses.json").write_text(json.dumps(poses, indent=2), encoding="utf-8")
    if len(poses) < 2:
        result = dict(result="uncertain", reason="no independent safe inspection views")
    else:
        capture_views(folder, poses, registration, hw=hw, speed_deg_s=speed_deg_s, settle_s=settle_s, sink=sink)
        result = verify_tower(folder, layers, xy, top.get("class"))
    now = time.time()
    scene = copy.deepcopy(ctx.scene)
    for obj in scene["objects"]:
        if obj["name"] in ctx.tower:
            obj.update(position_source="execution", confirmation=result["result"])
            if result["result"] == "confirmed":
                obj["last_seen_at"] = now
    ctx.scene = scene
    result.update(layers=layers, target=top["name"], scene_geometry_updated=False)
    (folder / "result.json").write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")
    (folder / "scene.json").write_text(json.dumps(scene, ensure_ascii=False, indent=2), encoding="utf-8")
    ctx.emit("look_result", target=top["name"], result=result["result"], layers=layers, details=result)
    return result

"""What a flow script can ask the arm to do: the one table every end reads (docs/current/35).

Standard library only: the gateway (src/web/serve.py) serves this table and checks scripts with it without
numpy; the orchestrator (src/flow/orchestrator.py) runs the same names. Each entry says

  * group / label / help   how a page shows it;
  * params                 the `with:` keys: type (str / num / int / bool / enum), default, range, unit;
  * results / success      the words `on_result:` can branch on, and the ones that count as "went fine";
  * moves / block          moves the arm; needs a block (only inside `for_each: blocks`);
  * status                 ready       runs on the console today (real arm and simulator);
                           partial     the console side is there, the input that feeds it is not wired up
                                       (a script using it is accepted, a page says what is missing);
                           unavailable the board has no interface for it yet: a script using it is valid but
                                       refused before anything moves, with `needs` saying what is missing.

Adding a capability: an entry here, an implementation in src/flow/steps.py or src/flow/actions.py under the
same name (tests/test_script.py checks the two match), and the doc table.
"""
from __future__ import annotations

STATUSES = ("ready", "partial", "unavailable")
GROUPS = {
    "vision": "视觉",
    "grasp": "抓放",
    "motion": "运动",
    "interact": "交互",
    "signal": "声光",
    "flow": "流程",
}


def P(type_: str, label: str, default=None, *, enum=None, min=None, max=None, unit=None, help=None,
      required=False, advanced=False) -> dict:
    out = dict(type=type_, label=label, default=default)
    for k, v in dict(enum=enum, min=min, max=max, unit=unit, help=help).items():
        if v is not None:
            out[k] = v
    if required:
        out["required"] = True
    if advanced:
        out["advanced"] = True
    return out


BINS_HELP = "桶的设计名（app/config/bins_*.json 去掉 .json），如 bins_acrylic_v2_pair；不填就不定位桶"

CAPABILITIES: dict[str, dict] = {
    # ---- vision ----------------------------------------------------------------------------------------
    "scan": dict(
        group="vision", label="扫描识别", moves=True, block=False, status="ready",
        help="到扫描位姿逐视角拍照 → 识别 → 定位物块与桶 → 碰撞地图；refine 近看补拍看不全的块",
        params=dict(bins=P("str", "桶设计", None, help=BINS_HELP),
                    observe=P("str", "观察脚本", "field", advanced=True,
                              help="按哪份观察脚本走扫描位姿（app/config/observe/<名字>.yaml；默认 field 整场扫描）"),
                    refine=P("refine", "近看补拍", False,
                             help="true：原有单轮近看；block：原有当前块近看；对象 {mode: weak/all, rounds: 2, max_views: 8} 为仅限仿真的有界候选"),
                    min_views=P("int", "幻影门槛", 0, min=0, max=8,
                                help="少于这么多视角看到、又没有贴纸的检测按扫描噪声去掉；0 不过滤。只用在开头那次带近看补拍的扫描："
                                     "实机 2026-11-19 用 3 去掉 3 个幻影、没误伤真块；仿真 2026-11-20 不近看的扫描里真块只有 1–2 个视角，"
                                     "用 3 会把真块当噪声（近端带 y < 11 cm 带补拍也会）"),
                    refine_max=P("int", "近看块数上限", 0, min=0, max=8, advanced=True,
                                  help="0 = 补拍所有弱块；N > 0 只补最弱的前 N 块（score/coverage 升序）。实机近看约 35 s/个，是扫描耗时的大头（12-03 实测 5 个 175 s）"),
                    speed=P("num", "扫描速度", 0, min=0, max=40,
                            help="扫描期间的控制台速度 °/s；0 = 不改（默认约 6°/s）。实机 5°/800 ms 太慢，20°/s 可省约 60–80 s，改完要与默认速度逐块对比位置差 ≤2 mm"),
                    min_score=P("num", "幻影分数门槛", 0.0, min=0.0, max=1.0, advanced=True,
                                help="没贴纸、检测分数低于此值的按扫描噪声去掉；0 不过滤。实机 2026-12-03 同扫：真块 0.68/0.49，"
                                     "幻影 0.13/0.22，脚本统一用 0.3（与 min_views 一起用）"),
                    source=P("str", "离线场景", None, advanced=True,
                             help="用这份 located.json 代替真扫描（回放、测试用）")),
        results=["done", "empty", "failed"], success=["done"]),
    "look": dict(
        group="vision", label="叠塔放后复看（仿真候选）", moves=True, block=False, status="unavailable", simulation_only=True, failure_action="stop",
        needs="仅本机仿真已接；实机端保持拒绝，需现场验证后再开放",
        help="按执行场景的已知塔层核对；不改几何、不自动扶正，非 confirmed 默认停止",
        params=dict(at=P("enum", "目标", "tower", enum=["tower"]),
                    registration=P("str", "注册扫描目录", None, advanced=True)),
        results=["confirmed", "offset", "missing", "uncertain", "failed"], success=["confirmed"]),
    "relocate": dict(
        group="vision", label="找回当前块", moves=False, block=True, status="ready",
        help="在最新一次扫描里按位置找回当前处理的块（重扫后用）",
        params={}, results=["found", "gone"], success=["found"]),
    "verify": dict(
        group="vision", label="核对", moves=False, block=False, status="ready",
        help="把最新扫描和本轮起始扫描比：放走的块离开了桌面、其余没被碰动",
        params=dict(scope=P("enum", "范围", "round", enum=["round", "block"]),
                    tolerance_m=P("num", "容差", 0.015, min=0.002, max=0.1, unit="m")),
        results=["ok", "mismatch"], success=["ok"]),
    # ---- grasp -----------------------------------------------------------------------------------------
    "plan": dict(
        group="grasp", label="解算验证", moves=False, block=True, status="ready",
        help="抓取 + 投放 + 返回整条路径先检查，不动臂",
        params=dict(to=P("enum", "放到", "by_class", enum=["by_class", "table", "stack"],
                         help="by_class：按类别放进对应的桶；table：放到桌面上的空位（离原处至少 6 cm、离别的物体 1.5 cm，"
                              "由近到远试 6 个，规划通过的第一个）；stack：叠到 on 指定的那块上（面对齐）"),
                    on=P("str", "叠在", None, help="to=stack 时下面那块：场景里的块名（如 b2），或 top＝本轮叠起来的塔顶"
                                                   "（还没有塔时当前块作塔底、不动，结果 base）"),
                    levels=P("int", "塔高上限", 3, min=2, max=4, unit="块", advanced=True,
                             help="on=top 时塔到这么多块就不再往上叠（结果 no_destination）"),
                    bin_mode=P("enum", "入桶方式", "set", enum=["set", "drop"],
                               help="set：伸进桶里尽量放低再松爪（夹爪碰不到桶壁的最低处）；drop：在桶沿上方松手（2026-11-21 前的做法）")),
        results=["ok", "rejected", "no_destination", "gone", "base"], success=["ok"]),
    "grasp": dict(
        group="grasp", label="抓取", moves=True, block=True, status="ready",
        help="下探、合爪、抬起（按解算好的路径）", params=dict(motion=P("enum", "动作方式", None, enum=["steps", "continuous"],
                                help="steps：每一步停下、读回核对再走下一步；continuous：合爪、放下前修正之间的各步连成一条轨迹一次发出，"
                                     "只在张爪处和末尾停（docs/current/42 §4，未上实机）。不填按脚本顶层 motion")),
        results=["done", "failed"], success=["done"]),
    "check": dict(
        group="grasp", label="抓后检查", moves=False, block=True, status="ready",
        help="按夹爪回读判定：holding 夹住 / empty 空爪 / slipped 抬起时滑脱 / jammed 卡住",
        params=dict(slip_deg=P("num", "滑脱阈值", 3, min=1, max=20, unit="°", advanced=True)),
        results=["holding", "empty", "slipped", "jammed"], success=["holding"]),
    "back_off": dict(
        group="grasp", label="张爪退回", moves=True, block=True, status="ready",
        help="张爪、抬回悬停位、回观察位（重试前、卡住后）", params={},
        results=["done", "failed"], success=["done"]),
    "place": dict(
        group="grasp", label="放置", moves=True, block=True, status="ready",
        help="搬到目标位、松手、回观察位", params=dict(
            correct=P("bool", "放下前修正", True,
                      help="D4/HT04：松手前按读回把块挪到计划位置（planning/correct.py，最多 TRIES 次小步，每步都过规划检查）。默认开；correct: false 用于 R07 的「关修正」对照"),
            motion=P("enum", "动作方式", None, enum=["steps", "continuous"],
                                help="steps：每一步停下、读回核对再走下一步；continuous：合爪、放下前修正之间的各步连成一条轨迹一次发出，"
                                     "只在张爪处和末尾停（docs/current/42 §4，未上实机）。不填按脚本顶层 motion")),
        results=["done", "failed"], success=["done"]),
    "release_safely": dict(
        group="grasp", label="安全放下", moves=True, block=True, status="ready",
        help="放置失败后把还夹着的块放下：指尖已经贴近桌面就原地松手，否则回这次抓取的悬停位松手，再回起点；不重新规划",
        params={}, results=["done", "failed"], success=["done"]),
    # ---- motion ----------------------------------------------------------------------------------------
    "home": dict(
        group="motion", label="回观察位", moves=True, block=False, status="ready",
        help="回流程的观察位（和扫描、退回用的同一个）", params={},
        results=["done", "failed"], success=["done"]),
    "pose": dict(
        group="motion", label="到命名位", moves=True, block=False, status="ready",
        help="到控制台的命名位姿（app/config/arm_limits.json named_poses），整条路径先检查再动",
        params=dict(named=P("enum", "位姿", "observe_v1", enum=["observe_v1", "observe_v0", "upright", "gesture_view"],
                            required=True, help="gesture_view：平视位，腕部相机正对前方看操作员的手（2026-11-19 实机）")),
        results=["done", "failed"], success=["done"]),
    "joints": dict(
        group="motion", label="到关节角", moves=True, block=False, status="ready",
        help="六轴绝对角度（null 表示该轴不动），控制台整条路径先检查再按速度分段走；舞蹈等预设动作就是一串这个",
        params=dict(pose=P("pose", "关节角", None, required=True, help="[J1, J2, J3, J4, J5, J6]，度；null 不动"),
                    direct=P("bool", "途中不回读", False, help="连着走，只在到位时回读一次；中途碰到东西要到位时才发现")),
        results=["done", "failed"], success=["done"]),
    "gripper": dict(
        group="motion", label="夹爪", moves=True, block=False, status="ready",
        help="张开 / 合拢 / 张到最大；合拢后按回读给出 holding 或 empty，舵机没动（not_closed）给 failed",
        params=dict(action=P("enum", "动作", "open", enum=["open", "grip", "wide"], required=True)),
        results=["done", "holding", "empty", "failed"], success=["done", "holding", "empty"]),
    "speed": dict(
        group="motion", label="速度", moves=False, block=False, status="ready",
        help="改控制台速度，从下一段运动起生效",
        params=dict(value=P("num", "速度", 20, min=3, max=40, unit="°/s", required=True)),
        results=["done", "failed"], success=["done"]),
    # ---- interaction -----------------------------------------------------------------------------------
    "wait_gesture": dict(
        group="interact", label="等手势", moves=False, block=False, status="ready",
        help="仅在静止的 gesture_view 平视位，通过硬件服务连续确认新帧。不会自动移臂或执行映射指令。超时不放行",
        params=dict(label=P("enum", "手势", "ok", enum=["ok", "palm", "fist", "like"], required=True),
                    timeout_s=P("num", "超时", 60, min=1, max=3600, unit="s")),
        results=["matched", "timeout", "failed"], success=["matched"]),
    "transcribe": dict(
        group="interact", label="录音转文字", moves=False, block=False, status="ready",
        help="用板卡麦克风录制一次并转写，需要录音设备和 WeNet 模型。空跑不录音。",
        params=dict(seconds=P("num", "录音时长", 3, min=0.5, max=14, unit="s")),
        results=["done", "unavailable", "failed"], success=["done"]),
    "wait_voice": dict(
        group="interact", label="等语音", moves=False, block=False, status="unavailable",
        needs="连续语音指令尚未接入，单次录音转文字请用 transcribe",
        help="等识别到含指定词的一句话，超时给 timeout",
        params=dict(words=P("str", "指令词", "开始", required=True, help="多个词用 / 分隔"),
                    timeout_s=P("num", "超时", 60, min=1, max=3600, unit="s")),
        results=["matched", "timeout", "failed"], success=["matched"]),
    # ---- signal ----------------------------------------------------------------------------------------
    "led": dict(
        group="signal", label="灯光", moves=False, block=False, status="ready",
        help="扩展板 RGB 灯颜色，经控制台 /api/led（I2C 只能由控制台进程写）；2026-11-19 实机目视绿/黄/红/灭正确。"
             "约定：绿=放好，黄=夹空重试，红=失败，蓝=等操作员",
        params=dict(color=P("enum", "颜色", "green", enum=["off", "red", "green", "blue", "yellow", "white"],
                            required=True)),
        results=["done", "failed"], success=["done"]),
    "buzzer": dict(
        group="signal", label="蜂鸣", moves=False, block=False, status="ready",
        help="蜂鸣一声，经控制台 /api/beep；2026-11-19 调用成功，是否真的出声还没用耳朵确认。约定：短 120 ms=成功，长 400 ms=失败",
        params=dict(ms=P("int", "时长", 120, min=20, max=1000, unit="ms")),
        results=["done", "failed"], success=["done"]),
    "say": dict(
        group="signal", label="语音播报", moves=False, block=False, status="unavailable",
        needs="语音目前不可用：板上音频输出与播报未核对、未接",
        help="板上扬声器播报一句话",
        params=dict(text=P("str", "内容", "", required=True)),
        results=["done", "failed"], success=["done"]),
    # ---- flow helpers ----------------------------------------------------------------------------------
    "wait": dict(
        group="flow", label="等待", moves=False, block=False, status="ready",
        help="原地等一会儿（“停止”随时有效）",
        params=dict(seconds=P("num", "时长", 2, min=0, max=3600, unit="s", required=True)),
        results=["done"], success=["done"]),
    "notify": dict(
        group="flow", label="提示", moves=False, block=False, status="ready",
        help="给各端发一条提示（写一条 step 事件，页面弹出）",
        params=dict(text=P("str", "内容", "", required=True),
                    level=P("enum", "级别", "info", enum=["info", "warn"])),
        results=["done"], success=["done"]),
}

# Control actions (not hardware): what a script line may be besides `step:`. Keys each one allows.
CONTROL = {
    "step": dict(keys=["step", "with", "on_result", "note"], label="执行一项能力"),
    "for_each": dict(keys=["for_each", "order", "do", "note"], label="对每一块",
                       help="对扫描到的每一块依次执行 do；order：reach 由近及远 / scene 按扫描顺序 / stack_plan 离线候选：重排完整可行规划，受阻时最多中转两次塔顶，中转后恢复两层即收尾（需 plan/grasp/check/place 叠塔循环，未实机验证）"
                            " / stack_auto 扩展：自动选塔底和顺序，挑最容易夹住的抓法；还没叠起来时抓空会重扫重选，最多 2 次（2026-12-23 实机叠成 4 次）"),
    "retry": dict(keys=["retry", "note"], label="重试",
                  help="retry: {times, until, do, else}：do 最多做 times 次，最后一步结果是 until 就停；都不行做 else"),
    "repeat": dict(keys=["repeat", "note"], label="重复",
                   help="repeat: {times, do}：do 依次做 times 次（“停止”随时有效）"),
    "alarm": dict(keys=["alarm", "then", "summary", "note"], label="报警",
                  help="发需要人确认的报警；then：skip_block 跳过这一块 / stop 整轮停 / continue 继续"),
    "record": dict(keys=["record", "reason", "note"], label="记一笔",
                   help="逐块记录：sorted 已分拣 / missed 夹空 / skipped 跳过（只在 for_each 里）"),
    "next_block": dict(keys=["next_block", "note"], label="下一块", help="结束这一块，处理下一块（只在 for_each 里）"),
    "stop": dict(keys=["stop", "note"], label="停止流程", help="整个流程到此为止，值是原因"),
}
TOP_KEYS = ["name", "title", "description", "version", "speed", "motion", "stop_after_alarms", "steps"]
MOTIONS = ["steps", "continuous"]   # top-level `motion`: how grasp / place send their steps (flow/moves.py)
RECORDS = ["sorted", "missed", "skipped"]
THEN = ["skip_block", "stop", "continue"]
ORDERS = ["reach", "scene", "stack_plan", "stack_auto"]


def catalog() -> dict:
    """The JSON a page needs to show, check and build scripts."""
    return dict(version=2, groups=GROUPS, statuses=list(STATUSES), capabilities=CAPABILITIES, control=CONTROL,
                top_keys=TOP_KEYS, records=RECORDS, then=THEN, orders=ORDERS, motions=MOTIONS)

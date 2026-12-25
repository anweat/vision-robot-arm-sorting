// 生成 结题答辩.pptx（12 页，6 分钟，单人讲）。讲稿写在每页备注里。
// 用法：NODE_PATH=<装了 pptxgenjs 的 node_modules> node docs/defense/final/build_ppt.js
// 可选环境变量：PPT_FONT 换字体（预览时用本机有的中文字体），PPT_OUT 换输出路径。
// assets/ 取自学校“项目答辩”模板（封面、内容页底图、校徽）；figures/ 与 ../midterm/figures/ 是项目配图。
const fs = require("fs");
const path = require("path");
const pptxgen = require("pptxgenjs");
const JSZip = require("jszip");

const FONT = process.env.PPT_FONT || "Microsoft YaHei";
const OUT = process.env.PPT_OUT || path.join(__dirname, "结题答辩.pptx");
const asset = (f) => path.join(__dirname, "assets", f);
const fig = (f) => path.join(__dirname, "figures", f);
const mid = (f) => path.join(__dirname, "..", "midterm", "figures", f);

// 配色沿用模板主题，补浅底和文字灰；橙色比模板压深一档，保证白字看得清
const THEME = {
  dk1: "1B2433", lt1: "FFFFFF", dk2: "133878", lt2: "EDF2F9",
  accent1: "133878", accent2: "36AFCE", accent3: "C96A0B",
  accent4: "1D6FA9", accent5: "B74919", accent6: "8BC145",
};
const pres = new pptxgen();
pres.layout = "LAYOUT_WIDE"; // 13.33 x 7.5
pres.theme = { headFontFace: FONT, bodyFontFace: FONT };
pres.title = "基于机械臂的垃圾分拣系统 结题答辩";
const C = pres.SchemeColor;
const NAVY = C.accent1, CYAN = C.accent2, ORANGE = C.accent3, BLUE = C.accent4, RED = C.accent5, INK = C.text1, TINT = C.background2, WHITE = C.background1;
const MUTE = "5A6678", LINE = "C9D5E6";

pres.defineSlideMaster({
  title: "COVER",
  background: { path: asset("cover_bg.jpg") },
  objects: [
    { image: { path: asset("bjtu_logo.png"), x: 11.35, y: 5.7, w: 1.25, h: 1.25 } },
    { placeholder: { options: { name: "title", type: "title", x: 0.7, y: 5.3, w: 10.2, h: 0.8, fontSize: 36, bold: true, color: NAVY, align: "left", valign: "middle", margin: 0 }, text: "" } },
  ],
});
pres.defineSlideMaster({
  title: "CONTENT",
  background: { path: asset("content_bg.png") },
  objects: [
    { image: { path: asset("bjtu_logo.png"), x: 12.2, y: 0.12, w: 0.72, h: 0.72 } },
    { placeholder: { options: { name: "title", type: "title", x: 0.5, y: 0.15, w: 11.4, h: 0.7, fontSize: 28, bold: true, color: NAVY, align: "left", valign: "middle", margin: 0 }, text: "" } },
  ],
  slideNumber: { x: 12.35, y: 7.1, w: 0.6, h: 0.3, fontSize: 11, color: MUTE, align: "right" },
});

// ── 小工具 ──
const T = (s, text, x, y, w, h, o) => s.addText(text, Object.assign({ isTextBox: true, x, y, w, h, fontSize: 16, color: INK, valign: "middle", margin: 0 }, o));
const box = (s, x, y, w, h, fill, line) => s.addShape("roundRect", { x, y, w, h, rectRadius: 0.08, fill: { color: fill || TINT }, line: { color: line || fill || TINT, width: 1 } });
const rect = (s, x, y, w, h, fill, line) => s.addShape("rect", { x, y, w, h, fill: { color: fill }, line: { color: line || fill, width: 1 } });
const dot = (s, x, y, d, fill, label, fs_) => s.addText(label || "", { shape: "ellipse", x, y, w: d, h: d, fill: { color: fill }, fontSize: fs_ || 16, bold: true, color: WHITE, align: "center", valign: "middle", margin: 0 });
const arrow = (s, x, y, w, h, color) => s.addShape("rightArrow", { x, y, w, h, fill: { color: color || CYAN }, line: { color: color || CYAN } });
// 从 (x1,y1) 到 (x2,y2) 的直线，自动处理翻转
const seg = (s, x1, y1, x2, y2, o) => s.addShape("line", {
  x: Math.min(x1, x2), y: Math.min(y1, y2), w: Math.abs(x2 - x1), h: Math.abs(y2 - y1),
  flipV: (x2 - x1) * (y2 - y1) < 0, line: Object.assign({ color: NAVY, width: 1.5 }, o),
});
let section = "";
const startSection = (t) => { section = t; pres.addSection({ title: t }); };
const page = (title, notes) => {
  const s = pres.addSlide({ masterName: "CONTENT", sectionTitle: section });
  s.addText(title, { placeholder: "title" });
  s.addNotes(notes);
  return s;
};

// 图片按原始像素比例放进给定框内并居中
const SIZE = { "contour_fit.png": [1618, 880], "contour_fit_plain.png": [1618, 785], "gripper_fourbar.png": [1700, 1000], "ik_geometry.png": [1414, 1027], "layered_height_map.png": [2455, 714], "phone_parallax.png": [740, 767], "reach_map.png": [2125, 793], "route_astar.png": [1600, 1100], "arm_mesh.png": [1600, 1100], "arm_cloud.png": [1600, 1100], "arm_old.png": [1600, 1100], "map_flat.png": [732, 663], "map_height.png": [732, 663], "map_layered.png": [732, 663], "stack_frames.png": [1300, 1300], "stack_place.png": [1600, 1100], "stack_two_layers.jpg": [1380, 1020] };
const pic = (s, f, x, y, w, h, altText) => {
  const [a, b] = SIZE[f], k = Math.min(w / a, h / b);
  const r = { x: x + (w - a * k) / 2, y: y + (h - b * k) / 2, w: a * k, h: b * k };
  s.addImage(Object.assign({ path: fig(f), altText }, r));
  return r;
};
const cap = (s, text, x, y, w, o) => T(s, text, x, y, w, 0.32, Object.assign({ fontSize: 13, color: MUTE, align: "center" }, o));
// 每个专题页顶部的问题
const ask = (s, q) => {
  box(s, 0.6, 1.02, 12.1, 0.55);
  T(s, [{ text: "问题　", options: { color: ORANGE } }, { text: q }], 0.8, 1.02, 11.7, 0.55, { fontSize: 18, bold: true, color: NAVY });
};
// ── 1 封面 ──
{
  startSection("开场");
  const s = pres.addSlide({ masterName: "COVER", sectionTitle: section });
  s.addText("基于机械臂的垃圾分拣系统", { placeholder: "title" });
  T(s, "结题答辩", 0.7, 6.1, 10.2, 0.45, { fontSize: 20, color: BLUE });
  T(s, "赵杰雄　张浩然　刘子怡　王敏毓", 0.7, 6.65, 10.2, 0.4, { fontSize: 16, color: MUTE });
  s.addNotes("【0:00–0:05】\n各位老师好，我们的题目是基于机械臂的垃圾分拣系统。");
}

// ── 2 功能 ──
{
  const s = page("系统功能与验证情况", "【0:05–0:12】\n这是系统的主要功能：标定、识别、分拣、叠放和手势交互，都在实机上验证过。");
  const f = [
    ["网页操控", "实机", "关节遥控、姿态预览、任务启停", "浏览器 + 板载网关", fig("fn_web.png")],
    ["触碰标定", "实机", "指尖触碰二维码，建立坐标", "触地检测 + 地图配准", fig("fn_map.png")],
    ["垃圾识别", "实机 4 类", "识别四类垃圾贴纸方块", "YOLOv8n + NPU 推理", mid("yolo_detect_wrist_view.png")],
    ["分拣入桶", "4 / 4", "扫描、抓取、按类别投放", "多视角定位 + 路径规划", fig("fn_bin.png")],
    ["夹持判断", "实机 10 / 10", "判断方块有没有夹住", "夹爪停止角度回读", fig("gripper_fourbar.png")],
    ["多层叠放", "实机两层", "对准下层方块后松开", "分层地图 + 松爪前微调", fig("stack_two_layers.jpg")],
    ["手势交互", "实机", "手势启动，灯光反馈状态", "HRNet 分类 + 连续帧确认", null],
    ["仿真联调", "仿真", "上实机前先检查整套流程", "三维模型 + 舵机误差模拟", fig("sim_arm_scene.jpg")],
  ];
  const w = 2.9, h = 2.58, ih = 1.2;
  f.forEach(([t, v, d, k, img], i) => {
    const x = 0.6 + (i % 4) * (w + 0.167), y = 1.1 + Math.floor(i / 4) * (h + 0.16);
    box(s, x, y, w, h, TINT, LINE);
    if (img) s.addImage({ path: img, x: x + 0.1, y: y + 0.1, w: w - 0.2, h: ih, sizing: { type: "cover", w: w - 0.2, h: ih }, altText: t + "示意画面" });
    else ["握拳", "点赞", "OK", "手掌"].forEach((g, j) => s.addText(g, { shape: "roundRect", rectRadius: 0.08, x: x + 0.1 + (j % 2) * 1.38, y: y + 0.1 + Math.floor(j / 2) * 0.63, w: 1.32, h: 0.57, fill: { color: BLUE }, fontSize: 15, bold: true, color: WHITE, align: "center", valign: "middle", margin: 0 }));
    T(s, t, x + 0.13, y + 1.36, 1.2, 0.36, { fontSize: 17, bold: true, color: NAVY });
    T(s, v, x + 1.3, y + 1.36, w - 1.43, 0.36, { fontSize: 14, bold: true, color: v === "仿真" ? MUTE : ORANGE, align: "right" });
    T(s, d, x + 0.13, y + 1.75, w - 0.2, 0.34, { fontSize: 13 });
    T(s, k, x + 0.13, y + 2.11, w - 0.2, 0.34, { fontSize: 13, color: BLUE });
  });
}

// ── 3 架构 ──
{
  const s = page("系统架构与技术组成", "【0:12–0:20】\n系统分五层，从交互、流程、计算，到模型和设备。后面的重点，主要在计算这一层。");
  const L = [
    ["交互层", "浏览器、手机、板卡", [["网页控制台", "操控、任务、日志"], ["手机 App", "双摇杆，仿真联调"], ["手势指令", "连续帧确认后触发"], ["灯光与蜂鸣", "反馈状态和报警"]]],
    ["流程层", "板卡或电脑", [["流程脚本", "YAML 描述步骤"], ["步骤编排", "扫描、规划、执行、核对"], ["异常处理", "重试、跳过、停止"], ["会话记录", "统一日志，可回放"]]],
    ["计算层", "板卡或电脑", [["多视角定位", "二维码配准，联合求解"], ["碰撞地图", "高度分层，整臂点云"], ["位姿解算", "迭代逆解，误差补偿"], ["路径规划", "A* 搜索加优化"]]],
    ["模型层", "板卡 NPU", [["垃圾检测", "YOLOv8n，四类"], ["手势分类", "HRNet，四种手势"], ["语音识别", "WeNet"], ["官方垃圾模型", "YOLOv5s，用于对照"]]],
    ["设备层", "板卡，或仿真代替", [["机械臂控制", "限位、分段、角度回读"], ["腕部相机", "带时间戳的画面"], ["操作权管理", "单一控制，断开后停止"], ["仿真设备", "模拟机械臂和相机"]]],
  ];
  T(s, "运行位置", 10.95, 1.02, 1.75, 0.3, { fontSize: 13, bold: true, color: MUTE, align: "center" });
  L.forEach(([n, where, ms], i) => {
    const y = 1.36 + i * 1.02, h = 0.9, hot = n === "计算层";
    box(s, 0.6, y, 10.2, h, TINT);
    box(s, 0.6, y, 1.25, h, hot ? ORANGE : NAVY);
    T(s, n, 0.6, y, 1.25, h, { fontSize: 18, bold: true, color: WHITE, align: "center" });
    ms.forEach(([t, d], j) => {
      const x = 1.97 + j * 2.2;
      box(s, x, y + 0.08, 2.1, h - 0.16, WHITE, LINE);
      T(s, [{ text: t, options: { fontSize: 15, bold: true, color: NAVY, breakLine: true } }, { text: d, options: { fontSize: 12, color: MUTE } }], x + 0.03, y + 0.08, 2.04, h - 0.16, { align: "center" });
    });
    box(s, 10.95, y, 1.75, h, WHITE, hot ? ORANGE : LINE);
    T(s, where, 11.0, y, 1.65, h, { fontSize: 13, bold: true, color: hot ? ORANGE : BLUE, align: "center" });
  });
}

// 一行带过试过的方案：items = [[方案, 不用的原因], …]
const tried = (s, items) => {
  T(s, [{ text: "试过　", options: { bold: true, color: MUTE } }].concat(items.flatMap(([m, r], i) => [
    { text: (i ? "　　" : "") + m, options: { bold: true, color: INK } }, { text: "：" + r, options: { color: MUTE } }])),
    0.78, 1.63, 11.9, 0.4, { fontSize: 14 });
};
// 当前方案的步骤卡片：items = [步骤, 说明(可两行)]
const steps = (s, items, x, y, w, h) => {
  const gap = 0.14, ch = (h - gap * (items.length - 1)) / items.length;
  items.forEach(([t, d], i) => {
    const cy = y + i * (ch + gap);
    box(s, x, cy, w, ch);
    dot(s, x + 0.15, cy + 0.12, 0.38, C.accent1, String(i + 1));
    T(s, t, x + 0.68, cy + 0.1, w - 0.8, 0.42, { fontSize: 17, bold: true, color: NAVY });
    T(s, d, x + 0.68, cy + 0.5, w - 0.8, ch - 0.56, { fontSize: 14, valign: "top" });
  });
};

// ── 4 开发路线 ──
{
  const s = page("开发路线：由单步遥控到多层叠放", "【0:20–0:40】\n开发是一步步推进的：从单步遥控、单块抓取，到自动分拣、精确建模，再到多层叠放。专题一解决抓取和分拣时的定位，专题二讲精确建模，专题三讲多层叠放，专题四讲贯穿全程的 AI 联调。");
  const st = [
    ["单步遥控", "网页控制关节\n手机在旁观察", "活动范围不清楚", "phone_global_view.jpg"],
    ["单块抓取", "标定坐标\n逐块夹取", "不知道方块在哪", "virtual_cube.jpg"],
    ["自动分拣", "扫描全场\n连续抓放", "每次移动都有偏差", null],
    ["精确建模", "整臂点云\n绕障规划", "碰飞方块，途中碰撞", "arm_cloud.png"],
    ["多层叠放", "分层地图\n高度检验", "平面地图不够用", "stack_two_layers.jpg"],
  ];
  st.forEach(([t, d, q, f], i) => {
    const x = 0.6 + i * 2.44, w = 2.3;
    s.addText(t, { shape: i ? "chevron" : "homePlate", x: x - 0.05, y: 1.2, w: 2.48, h: 0.65, fill: { color: i === 4 ? ORANGE : NAVY }, fontSize: 18, bold: true, color: WHITE, align: "center", valign: "middle", margin: 0 });
    s.addImage({ path: f ? fig(f) : mid("yolo_detect_wrist_view.png"), x, y: 2.0, w, h: 1.4, sizing: { type: f && f.endsWith("png") ? "contain" : "cover", w, h: 1.4 }, altText: t + "阶段的画面" });
    box(s, x, 3.52, w, 0.8);
    T(s, d, x, 3.52, w, 0.8, { fontSize: 15, align: "center" });
    box(s, x, 4.42, w, 0.8, WHITE, LINE);
    T(s, [{ text: "遇到的问题", options: { color: MUTE, fontSize: 12, breakLine: true } }, { text: q, options: { color: RED, bold: true } }], x + 0.05, 4.42, w - 0.1, 0.8, { fontSize: 14, align: "center" });
  });
  // 专题与解决它的阶段对齐；AI 联调贯穿全程
  [["专题一　目标定位", 1, 2, BLUE, 5.34], ["专题二　真实建模", 3, 1, BLUE, 5.34], ["专题三　多层叠放", 4, 1, BLUE, 5.34], ["专题四　AI 联调（贯穿全程）", 0, 5, ORANGE, 5.9]].forEach(([t, k, n, c, y]) =>
    s.addText(t, { shape: "roundRect", rectRadius: 0.08, x: 0.6 + k * 2.44, y, w: n * 2.44 - 0.14, h: 0.46, fill: { color: c }, fontSize: 14, bold: true, color: WHITE, align: "center", valign: "middle", margin: 0 }));
}

// ── 5 定位 ──
startSection("专题一 目标定位");
{
  const s = page("专题一：基于触碰标定与虚拟方块的目标定位", "【0:40–1:20】\n第一个问题：看见了方块，怎么知道它的准确位置？\n我们分三步。先用指尖触碰地图二维码，建立真实基准。再让所有视角共用一张地图，一起求解，减小随机偏差。\n最后，方块大小已知，我们在画面上放一个虚拟方块，给它打分：外框和真实边缘重合得越多，分数越高。先转一圈找大致朝向，再在附近移动，然后不断缩小步长，直到分数不再提高，就得到中心和朝向。\n（可略）训练 YOLO 的合成图，也是用这种虚拟方块生成的。");
  ask(s, "看见方块后，如何得到它的准确位置和朝向？");
  tried(s, [["手机俯拍", "依赖外部设备，仅早期核对"], ["棋盘格标定", "结果不稳定"], ["旋转检测框", "朝向最多偏约 20°"]]);
  steps(s, [
    ["触碰标定，建立基准", "指尖触碰二维码，确定桌面和地图位置\n验证误差 1.4 mm"],
    ["所有视角联合求解", "共用一张地图，同时优化各视角位姿\n只见 1 个码时，误差 3.9 → 1.3 mm"],
    ["虚拟方块对齐", "先粗后细地调整，直到外框与真实边缘重合\nYOLO 的合成训练图也用虚拟方块生成"],
  ], 0.6, 2.2, 5.6, 4.2);
  const g = pic(s, "contour_fit_plain.png", 6.5, 2.6, 6.2, 3.35, "左图为检测框和虚拟方块的初始位置，右图为虚拟方块与真实边缘对齐后的结果");
  cap(s, "先猜一个位置", g.x, 2.2, g.w * 0.43, { fontSize: 15, bold: true, color: NAVY });
  cap(s, "外框与真实边缘重合", g.x + g.w * 0.57, 2.2, g.w * 0.43, { fontSize: 15, bold: true, color: NAVY });
  cap(s, "黄：检测框　红：虚拟方块初始位置　绿：对齐后（实机画面）", 6.5, 6.05, 6.2);
}

// ── 5 真实建模 ──
startSection("专题二 真实建模与规划");
{
  const s = page("专题二：从固定连杆模型到整臂点云的真实建模", "【1:20–1:55】\n第二个问题：位置准了，为什么还会碰飞方块，或者根本到不了？\n看这两张图，同一个姿态。旧模型只有几根固定的连杆，夹爪也是一根直杆，和实物差别很大。\n所以我们改用整臂点云，直接从三维模型表面取点，舵机外壳、相机支架都在里面，手指也按真实结构开合。\n有了它，仿真才有意义。（可略）仿真和规划共用同一套点云，还会加入舵机偏差和夹空，提前检查流程。");
  ask(s, "位置准确，为什么仍会碰飞方块，或者根本到不了？");
  [["旧：固定连杆模型", "6B7A90", "arm_old.png", "旧的固定连杆模型：细杆、两段方块和圆柱底座", "夹爪当成固定长度的直杆\n外形只用两段方块和圆柱代替\n舵机、支架的真实形状都被忽略"],
   ["新：整臂点云模型", BLUE, "arm_cloud.png", "同一姿态下的整臂点云模型", "从三维模型表面取约 2300 个点\n包含连杆、舵机外壳和相机支架\n手指按真实结构开合，逐点检查"]].forEach(([t, c, f, alt, d], i) => {
    const x = 0.6 + i * 4.2, w = 3.85;
    box(s, x, 1.75, w, 0.5, c);
    T(s, t, x, 1.75, w, 0.5, { fontSize: 18, bold: true, color: WHITE, align: "center" });
    box(s, x, 2.32, w, 2.75, WHITE, LINE);
    pic(s, f, x + 0.05, 2.36, w - 0.1, 2.65, alt);
    box(s, x, 5.15, w, 1.22);
    T(s, d, x + 0.2, 5.15, w - 0.3, 1.22, { fontSize: 15 });
  });
  arrow(s, 4.49, 3.55, 0.27, 0.3);
  // 右侧独立一栏：仿真的考虑
  box(s, 9.0, 1.75, 3.7, 4.62, WHITE, ORANGE);
  T(s, "仿真时考虑什么", 9.0, 1.83, 3.7, 0.45, { fontSize: 18, bold: true, color: ORANGE, align: "center" });
  [["外形", "与规划共用同一套点云\n检查手臂、夹爪和障碍"], ["舵机", "加入角度偏差、抖动\n和停不到位"], ["夹取", "可设置夹空\n检查流程能否正确处理"], ["边界", "不模拟推动和倾倒\n最后仍以实机为准"]].forEach(([k, d], i) => {
    const y = 2.4 + i * 0.97;
    box(s, 9.15, y, 3.4, 0.87);
    T(s, k, 9.27, y, 0.6, 0.87, { fontSize: 16, bold: true, color: NAVY });
    T(s, d, 9.92, y, 2.6, 0.87, { fontSize: 14 });
  });
}

// ── 6 夹取位姿与路径规划 ──
{
  const s = page("专题二：基于真实模型的夹取位姿求解与路径规划", "【1:55–2:25】\n夹取位姿是从方块反算的。先定指垫中心，再选俯仰角，退回到腕部，用三角形求出关节角。最后用真实夹爪验算，补回误差，检查碰撞。\n俯仰角放宽以后，可以抓的扇形范围也变大了。\n路径规划用 A 星搜索加优化，（可略）优先选路程短、离障碍远的路线，再去掉多余拐点，用整臂点云复检。");
  ask(s, "有了真实模型，怎样保证抓得到、走得通？");
  T(s, "夹取位姿：由方块反算 J1 至 J5", 0.6, 1.66, 7, 0.36, { fontSize: 16, bold: true, color: NAVY });
  pic(s, "ik_geometry.png", 0.6, 2.02, 3.0, 2.08, "逆解几何：由方块位置和俯仰角退回到腕部，再求大臂和小臂的角度");
  [["定目标", "指垫中心对准\n方块中心\n爪口对齐侧面"], ["退到腕部", "选一个俯仰角\n沿夹爪方向\n退回 J4 位置"], ["求关节角", "J1 定方向\n三角形求 J2、J3\nJ4 补足俯仰\nJ5 对齐朝向"], ["验算筛选", "用真实夹爪验算\n补回误差再算\n点云查碰撞\n选倾斜小、余量大"]].forEach(([t, d], i) => {
    const x = 3.8 + i * 2.26, w = 2.1;
    box(s, x, 2.08, w, 1.98, i === 3 ? TINT : WHITE, i === 3 ? BLUE : LINE);
    dot(s, x + 0.12, 2.17, 0.32, NAVY, String(i + 1));
    T(s, t, x + 0.52, 2.13, w - 0.55, 0.4, { fontSize: 16, bold: true, color: NAVY });
    T(s, d, x + 0.14, 2.58, w - 0.18, 1.42, { fontSize: 14, valign: "top" });
    if (i < 3) arrow(s, x + w + 0.01, 2.97, 0.14, 0.18);
  });
  box(s, 0.6, 4.2, 6.75, 2.22, WHITE, LINE);
  T(s, [{ text: "可抓范围　", options: { bold: true, fontSize: 16, color: NAVY } }, { text: "放宽俯仰角，约 910 → 1100 cm²（模型计算）", options: { fontSize: 14 } }], 0.78, 4.23, 6.5, 0.36, {});
  pic(s, "reach_map.png", 0.75, 4.56, 6.45, 1.84, "桌面可抓范围：俯仰角限制在 130 到 170 度，与放宽到 80 到 200 度的对比");
  box(s, 7.55, 4.2, 5.15, 2.22, WHITE, LINE);
  T(s, "路径规划：A* 加优化", 7.73, 4.23, 4.8, 0.36, { fontSize: 16, bold: true, color: NAVY });
  T(s, [{ text: "A* 搜索", options: { bold: true, color: BLUE, breakLine: true } }, { text: "路程短、转动少\n离障碍远的优先", options: { breakLine: true } }, { text: "路径优化", options: { bold: true, color: ORANGE, breakLine: true } }, { text: "去掉多余拐点\n整臂点云复检" }], 7.73, 4.62, 2.0, 1.72, { fontSize: 14, valign: "top" });
  pic(s, "route_astar.png", 9.7, 4.28, 2.95, 1.82, "红线直接穿过障碍，绿线为规划得到的绕行路径");
  cap(s, "红：直接移动　绿：规划路径（仿真）", 9.5, 6.08, 3.2, { fontSize: 12 });
}

// ── 7 叠放 ──
startSection("专题三 多层叠放");
{
  const s = page("专题三：面向多层叠放的地图升级与高度检验", "【2:25–3:10】\n第三个问题是叠放。原来的地图是平面的，默认方块都在桌面上，叠起来就不够用了。\n所以我们先给每个位置加上高度，再分层记录，拿走上层，下层还在。\n高度从固定值变成了要检查的量：识别时，判断方块在第几层；移动时，判断这个高度能不能通过；放置时，先对准方块，松爪前再读一次实际角度，偏了就微调。\n目前两层在实机完成，三层和层数识别在仿真完成。");
  ask(s, "方块叠起来以后，原来的地图为什么不够用？");
  T(s, "地图升级：把高度加进来", 0.6, 1.66, 8, 0.36, { fontSize: 16, bold: true, color: NAVY });
  [["平面地图", "map_flat.png", "只有位置和朝向\n默认方块都在桌面", "叠起来就认不出", "6B7A90"],
   ["高度地图", "map_height.png", "每格记录顶面高度\n可以从上方越过", "拿走上层，下层也消失", BLUE],
   ["分层地图", "map_layered.png", "上层和下层分开记录\n拿走上层，下层还在", "可以逐层取放", ORANGE]].forEach(([t, f, d, q, c], i) => {
    const x = 0.6 + i * 4.15, w = 3.8;
    box(s, x, 2.05, w, 1.95, WHITE, LINE);
    pic(s, f, x + 0.06, 2.2, 1.55, 1.65, t + "的示意");
    T(s, t, x + 1.75, 2.12, w - 1.8, 0.4, { fontSize: 17, bold: true, color: c });
    T(s, d, x + 1.75, 2.54, w - 1.78, 0.68, { fontSize: 14, valign: "top" });
    T(s, q, x + 1.75, 3.35, w - 1.78, 0.5, { fontSize: 14, bold: true, color: i === 2 ? NAVY : RED });
    if (i < 2) arrow(s, x + w + 0.06, 2.9, 0.23, 0.24);
  });
  T(s, "高度检验：识别、移动、放置都检查 z 轴", 0.6, 4.08, 8, 0.36, { fontSize: 16, bold: true, color: NAVY });
  [["在第几层？", "分别假设在 1、2、3 层\n投影后与画面比对\n选最吻合的一层（仿真）"], ["能不能通过？", "手臂点云逐点检查\n比该处方块更高\n并留出余量才通过"], ["放准了吗？", "对准方块，反算夹爪\n松爪前读回实际角度\n偏了就先微调"]].forEach(([t, d], i) => {
    const x = 0.6 + i * 2.85, w = 2.7;
    box(s, x, 4.48, w, 1.92);
    dot(s, x + 0.14, 4.6, 0.34, NAVY, String(i + 1));
    T(s, t, x + 0.58, 4.57, w - 0.6, 0.4, { fontSize: 17, bold: true, color: NAVY });
    T(s, d, x + 0.16, 5.05, w - 0.2, 1.25, { fontSize: 14, valign: "top" });
  });
  s.addImage({ path: fig("stack_two_layers.jpg"), x: 9.2, y: 4.48, w: 1.65, h: 1.55, sizing: { type: "cover", w: 1.65, h: 1.55 }, altText: "两层叠放的实机照片" });
  cap(s, "两层（实机）", 9.2, 6.08, 1.65);
  pic(s, "stack_place.png", 10.95, 4.48, 1.8, 1.55, "把第三块方块放到塔顶的机械臂姿态");
  cap(s, "三层（仿真）", 10.95, 6.08, 1.8);
}

// ── 8 多信道与标准信源 ──
startSection("专题四 AI 联调");
{
  const s = page("专题四：基于多信道与标准信源的 AI 联调", "【3:10–4:20】\n前面这些问题，都是我们和 AI 一起调出来的。这里最关键的一点是：AI 不接触现场，只能根据我们给的信息推理。信息有缺口，它就会用看起来合理的猜测补上。\n所以首先要给它足够多的信道。腕部相机看得到方块，看不到手臂整体；舵机回读知道角度，不知道有没有碰到东西。所以早期我们还架了手机，从旁边看全局。（可略）声音、碰撞这些现象，就由人来补充。\n信道多了，还要能互相比较。地图二维码的编号、尺寸和位置都是已知的，它就是现场的一把尺子。\n这样描述现象，就不只是一句“没夹住”，而是同一时刻的图片、角度、指令和人的观察。几个信道一致，结论更可信；互相矛盾，矛盾的地方就是线索。");
  ask(s, "AI 不接触现场，怎样让它了解真实的物理状态？");
  const ch = [["手机俯拍（早期）", "手臂和桌面的全局", "细节，斜看有视差", "phone_global_view.jpg"], ["腕部相机", "方块、贴纸和二维码", "手臂整体和画面外", null], ["舵机回读", "每个关节的实际角度", "是否碰到、夹偏", "arm_mesh.png"], ["人的观察", "声音、碰撞、弹飞", "精确的数值", "Q"]];
  ch.forEach(([t, see, no, f], i) => {
    const x = 0.6 + i * 3.07, w = 2.89;
    box(s, x, 1.75, w, 2.6);
    T(s, t, x, 1.8, w, 0.38, { fontSize: 16, bold: true, color: NAVY, align: "center" });
    if (f === "Q") {
      box(s, x + 0.15, 2.22, w - 0.3, 1.2, WHITE, LINE);
      T(s, "“夹爪合拢时，\n方块被向外弹开”", x + 0.15, 2.22, w - 0.3, 1.2, { fontSize: 15, color: BLUE, bold: true, align: "center" });
    } else if (f === "arm_mesh.png") {
      box(s, x + 0.15, 2.22, w - 0.3, 1.2, WHITE, LINE);
      pic(s, f, x + 0.2, 2.24, w - 0.4, 1.16, "由舵机角度得到的机械臂姿态");
    } else s.addImage({ path: f ? fig(f) : mid("yolo_detect_wrist_view.png"), x: x + 0.15, y: 2.22, w: w - 0.3, h: 1.2, sizing: { type: "cover", w: w - 0.3, h: 1.2 }, altText: t });
    T(s, [{ text: "能知道　", options: { bold: true, color: BLUE } }, { text: see, options: { breakLine: true } }, { text: "不知道　", options: { bold: true, color: RED } }, { text: no }], x + 0.15, 3.5, w - 0.25, 0.78, { fontSize: 14 });
    seg(s, x + w / 2, 4.35, x + w / 2, 4.6, { color: MUTE, width: 1.5, endArrowType: "triangle" });
  });
  box(s, 0.6, 4.62, 12.1, 0.62, ORANGE);
  T(s, [{ text: "标准信源：地图二维码　", options: { bold: true, fontSize: 18 } }, { text: "编号、尺寸、位置已知，让各信道在同一坐标系中比较", options: { fontSize: 15 } }], 0.6, 4.62, 12.1, 0.62, { color: WHITE, align: "center" });
  seg(s, 3.55, 5.24, 3.55, 5.5, { color: MUTE, width: 1.5, endArrowType: "triangle" });
  box(s, 0.6, 5.52, 5.9, 0.88, NAVY);
  T(s, [{ text: "一次现象 = 一组同一时刻的证据", options: { bold: true, fontSize: 17, breakLine: true } }, { text: "图片 + 实际角度 + 发出的指令 + 人的描述", options: { fontSize: 14 } }], 0.6, 5.52, 5.9, 0.88, { color: WHITE, align: "center" });
  arrow(s, 6.56, 5.85, 0.24, 0.24);
  box(s, 6.9, 5.52, 2.8, 0.88, WHITE, LINE);
  T(s, [{ text: "信道一致", options: { bold: true, color: NAVY, fontSize: 16, breakLine: true } }, { text: "结论更可信", options: { fontSize: 14 } }], 6.9, 5.52, 2.8, 0.88, { align: "center" });
  box(s, 9.9, 5.52, 2.8, 0.88, WHITE, LINE);
  T(s, [{ text: "信道矛盾", options: { bold: true, color: RED, fontSize: 16, breakLine: true } }, { text: "矛盾处就是线索", options: { fontSize: 14 } }], 9.9, 5.52, 2.8, 0.88, { align: "center" });
}

// ── 9 置信度 ──
{
  const s = page("专题四：从猜测到结论的置信度提升", "【4:20–5:35】\n有了证据，AI 很快就能给出解释。但解释不等于结论，中间有一个置信度逐步提高的过程。\n猜测，只能用来设计试验；计算成立，才去改程序；回放和仿真通过，才低速上实机；实机重复成功，才写成默认规则。证据到哪一级，权限就给到哪一级。\n举个例子，五号舵机的转动上限。最初只是一句经验，说转多了会挡住相机，我们就设了上限，结果很多朝向都抓不了。后来计算发现，遮挡只影响拍照，于是放宽了。可是实机一试，转到原上限附近，舵机就停住了，最后还是按实测重新设定。\n这说明两件事。第一，结论越晚推翻，代价越大，所以要记下来源和适用条件。第二，放宽比收紧风险更大，一定要靠实机逐步验证。");
  ask(s, "AI 给出的解释，什么时候才能当作结论？");
  const lv = [["猜测", "设计试验"], ["计算成立", "修改程序"], ["回放与仿真通过", "低速上实机"], ["实机单次成功", "换条件重复"], ["重复成功", "写成默认规则"]];
  lv.forEach(([t, d], i) => {
    const x = 0.6 + i * 2.44, w = 2.34, y = 2.95 - i * 0.27, bot = 3.98;
    s.addShape("rect", { x, y, w, h: bot - y, fill: { color: i === 4 ? ORANGE : i < 2 ? BLUE : NAVY } });
    T(s, [{ text: t, options: { bold: true, fontSize: 17, breakLine: true } }, { text: "允许：" + d, options: { fontSize: 14 } }], x, y + 0.08, w, 0.85, { color: WHITE, align: "center" });
  });
  T(s, "置信度越高，开放的权限越大", 0.6, 1.72, 6.0, 0.4, { fontSize: 15, bold: true, color: MUTE });
  T(s, "例：5 号舵机的转动上限", 0.6, 4.1, 6.0, 0.38, { fontSize: 16, bold: true, color: RED });
  [["口头经验", "转多了会挡住相机\n于是设了上限"], ["影响累积", "规划都受它限制\n很多朝向抓不了"], ["计算推翻", "遮挡只影响拍照\n于是放宽范围"], ["实机试探", "转到原上限附近\n舵机就停住了"], ["按实测设定", "重新收紧，并记录\n来源和适用条件"]].forEach(([t, d], i) => {
    const x = 0.6 + i * 2.44, w = 2.2;
    box(s, x, 4.5, w, 1.12, i === 4 ? TINT : WHITE, LINE);
    T(s, t, x, 4.53, w, 0.38, { fontSize: 15, bold: true, color: i === 3 ? RED : NAVY, align: "center" });
    T(s, d, x, 4.9, w, 0.66, { fontSize: 14, align: "center" });
    if (i < 4) arrow(s, x + w + 0.03, 4.97, 0.18, 0.2);
  });
  [["推翻的成本", "依赖它的程序越多，越晚推翻代价越大"], ["放宽的风险", "收紧错了少些能力，放宽错了可能损坏设备"]].forEach(([t, d], i) => {
    const x = 0.6 + i * 6.12;
    box(s, x, 5.78, 5.98, 0.62, NAVY);
    T(s, [{ text: t + "　", options: { bold: true, color: C.accent2, fontSize: 16 } }, { text: d, options: { fontSize: 14 } }], x, 5.78, 5.98, 0.62, { color: WHITE, align: "center" });
  });
}

// ── 11 分工 ──
startSection("分工与总结");
{
  const s = page("人员分工", "【5:35–5:42】\n我们四个人分硬件和前端两组，各负责一块，工作量各占四分之一。");
  [["硬件组", [["赵杰雄", "感知与执行", ["检测模型与板上推理", "多视角定位与路径解算", "整臂建模、多层叠放、仿真", "流程编排与系统集成"]],
              ["张浩然", "外设与交互", ["垃圾桶制作与标定", "灯光蜂鸣、堵转保护", "手势交互与预设动作", "上板部署与实机调参"]]], NAVY],
   ["前端组", [["刘子怡", "电脑端前端", ["板载网关与对外服务", "控制面板与三维视图", "流程脚本编辑", "定时启动与告警页"]],
              ["王敏毓", "手机端与数据", ["手机 App 与双摇杆", "分拣记录与统计", "数据导出", "前端测试与日志回放"]]], BLUE],
  ].forEach(([g, ps, c], k) => {
    const gx = 0.6 + k * 6.15;
    box(s, gx, 1.15, 5.95, 0.5, c);
    T(s, g, gx, 1.15, 5.95, 0.5, { fontSize: 18, bold: true, color: WHITE, align: "center" });
    ps.forEach(([n, r, w], i) => {
      const x = gx + i * 3.04, cw = 2.91;
      box(s, x, 1.8, cw, 4.35, TINT, LINE);
      T(s, n, x + 0.2, 1.95, 1.5, 0.5, { fontSize: 22, bold: true, color: NAVY });
      T(s, "25%", x + 1.6, 1.95, 1.12, 0.5, { fontSize: 24, bold: true, color: ORANGE, align: "right" });
      T(s, r, x + 0.2, 2.47, cw - 0.4, 0.36, { fontSize: 15, bold: true, color: BLUE });
      w.forEach((t, j) => {
        box(s, x + 0.12, 3.0 + j * 0.76, cw - 0.24, 0.66, WHITE, LINE);
        T(s, t, x + 0.2, 3.0 + j * 0.76, cw - 0.4, 0.66, { fontSize: 14, align: "center" });
      });
    });
  });
}

// ── 12 总结 ──
{
  const s = page("总结：实物建模与 AI 联调", "【5:42–5:55】\n总结三点：按实物建立模型，用多个信道取得证据，再按置信度决定下一步。\n我的介绍到这里，谢谢各位老师。");
  const X = [0.6, 2.75, 6.05, 9.15], W2 = [2.0, 3.05, 2.85, 3.55];
  ["", "最初方案", "暴露的问题", "最终方案"].forEach((t, i) => t && T(s, t, X[i], 1.15, W2[i], 0.35, { fontSize: 15, bold: true, color: MUTE, align: "center" }));
  [["目标定位", "手机俯拍、棋盘格标定", "视差、视角接近平行", "触碰标定、联合求解"], ["真实建模", "固定连杆、简化外形", "碰飞方块、误拒姿态", "整臂点云、A* 加优化"], ["多层叠放", "平面地图、固定高度", "叠层认不出、易放偏", "分层地图、高度检验"], ["AI 联调", "口头描述、凭经验判断", "信息不全、经验当事实", "多信道取证、逐级验证"]].forEach((r, i) => {
    const y = 1.55 + i * 0.78;
    r.forEach((t, j) => s.addText(t, { shape: "roundRect", rectRadius: 0.08, x: X[j], y, w: W2[j], h: 0.52, fill: { color: j === 0 ? NAVY : j === 3 ? TINT : WHITE }, line: { color: j === 0 ? NAVY : LINE, width: 1 }, fontSize: 16, bold: j === 0 || j === 3, color: j === 0 ? WHITE : j === 2 ? RED : j === 3 ? NAVY : INK, align: "center", valign: "middle", margin: 2 }));
    [5.82, 8.92].forEach((x) => arrow(s, x + 0.03, y + 0.18, 0.15, 0.16));
  });
  [["按实物建模", "用真实接触和记录检验"], ["用多信道取证", "以二维码为共同标准"], ["按置信度行动", "证据到哪一级，权限到哪一级"]].forEach(([a, b], i) => {
    const x = 0.6 + i * 4.1;
    box(s, x, 4.8, 3.9, 1.1, NAVY);
    T(s, a, x, 4.87, 3.9, 0.5, { fontSize: 20, bold: true, color: WHITE, align: "center" });
    T(s, b, x, 5.34, 3.9, 0.42, { fontSize: 15, color: WHITE, align: "center" });
  });
  T(s, "谢谢各位老师，欢迎提问", 0.6, 6.05, 12.1, 0.4, { fontSize: 18, color: BLUE, bold: true, align: "center" });
}

(async () => {
  await pres.writeFile({ fileName: OUT });
  // pptxgenjs 不能写主题色和东亚字体，生成后补进主题文件
  const zip = await JSZip.loadAsync(fs.readFileSync(OUT), { createFolders: false });
  for (const f of Object.keys(zip.files).filter((k) => /^ppt\/theme\/theme\d+\.xml$/.test(k))) {
    let xml = await zip.file(f).async("string");
    for (const [k, v] of Object.entries(THEME)) xml = xml.replace(new RegExp(`<a:${k}>[\\s\\S]*?</a:${k}>`), `<a:${k}><a:srgbClr val="${v}"/></a:${k}>`);
    xml = xml.replace(/<a:ea typeface=""\/>/g, `<a:ea typeface="${FONT}"/>`).replace(/(<a:font script="Hans" typeface=")[^"]*"/g, `$1${FONT}"`);
    zip.file(f, xml);
  }
  Object.keys(zip.files).filter((k) => zip.files[k].dir).forEach((k) => delete zip.files[k]);
  fs.writeFileSync(OUT, await zip.generateAsync({ type: "nodebuffer", compression: "DEFLATE" }));
  console.log("wrote", OUT);
})();

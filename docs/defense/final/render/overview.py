"""把各图拼成带编号的总览，供挑选。用法：uv run --with pillow python overview.py"""
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont
F = Path(__file__).resolve().parent.parent / "figures"
N = [("phone_parallax", "1 手机俯拍视差（早期核对）"), ("contour_fit", "2 立方体轮廓反算（实拍）"),
     ("gripper_fourbar", "3 平行四连杆：张开与夹住"), ("ik_geometry", "4 逆运动学几何"),
     ("arm_mesh", "5 三维模型：抓取姿态"), ("arm_cloud", "6 同一姿态的碰撞点云"),
     ("reach_map", "7 可抓取范围"), ("route_astar", "8 绕障路径（红：直接走，绿：A*）"),
     ("layered_height_map", "9 分层高度图"), ("stack_place", "10 三层放置位姿（仿真）"),
     ("stack_frames", "11 夹爪与方块坐标系"), ("scan_views", "12 扫描视角（蓝）与测高视角（橙）"),
     ("height_hypotheses", "13 层高假设的投影（仿真）")]
w, h = 900, 640
c = Image.new("RGB", (2 * w, h * ((len(N) + 1) // 2)), "white"); d = ImageDraw.Draw(c)
ft = ImageFont.truetype("/System/Library/Fonts/Hiragino Sans GB.ttc", 30)
for i, (n, t) in enumerate(N):
    x, y = i % 2 * w, i // 2 * h
    im = Image.open(F / f"{n}.png").convert("RGBA"); im.thumbnail((w - 60, h - 90))
    c.paste(im, (x + (w - im.width) // 2, y + 65), im); d.text((x + 30, y + 16), t, fill="#133878", font=ft)
c.save(F / "overview.jpg", quality=90)

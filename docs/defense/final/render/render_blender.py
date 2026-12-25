"""把 scenes.py 写出的场景 JSON 渲染成 PNG：Blender -b -P render_blender.py -- 场景目录 输出目录 [采样数] [场景名...]"""
import json
import math
import sys
from pathlib import Path

import bmesh
import bpy
from mathutils import Vector

argv = sys.argv[sys.argv.index("--") + 1:]
src, dst, samples, names = Path(argv[0]), Path(argv[1]), int(argv[2]) if len(argv) > 2 else 64, argv[3:]


def lin(h):
    c = [int(h[i:i + 2], 16) / 255 for i in (0, 2, 4)]
    return [v / 12.92 if v <= 0.04045 else ((v + 0.055) / 1.055) ** 2.4 for v in c]


def mat(color, alpha=1.0, rough=0.45):
    key = f"{color}_{alpha}"
    m = bpy.data.materials.get(key)
    if m is None:
        m = bpy.data.materials.new(key)
        m.use_nodes = True
        b = m.node_tree.nodes["Principled BSDF"]
        b.inputs["Base Color"].default_value = (*lin(color), 1)
        b.inputs["Roughness"].default_value = rough
        b.inputs["Alpha"].default_value = alpha
    return m


def add(me, color, alpha):
    o = bpy.data.objects.new("o", me)
    me.materials.append(mat(color, alpha))
    bpy.context.collection.objects.link(o)
    return o


def bevel(o, w):
    if w > 0:
        m = o.modifiers.new("b", "BEVEL")
        m.width, m.segments, m.limit_method = w, 4, "ANGLE"


def build(it):
    k, color, a = it["kind"], it["color"], it.get("alpha", 1.0)
    me = bpy.data.meshes.new(k)
    if k == "mesh":
        me.from_pydata(it["v"], [], it["f"])
        me.shade_smooth()
        o = add(me, color, a)
        me.set_sharp_from_angle(angle=math.radians(30))
    elif k == "box":
        x, y, z = it["half"]
        me.from_pydata([(i * x, j * y, l * z) for i in (-1, 1) for j in (-1, 1) for l in (-1, 1)], [],
                       [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)])
        o = add(me, color, a)
        o.location = it["c"]
        if "rot" in it:
            from mathutils import Matrix
            o.rotation_euler = Matrix(it["rot"]).to_euler()
        else:
            o.rotation_euler[2] = math.radians(it["yaw"])
        bevel(o, it.get("bevel", 0))
    elif k == "prism":
        n = len(it["poly"])
        v = [(*p, it["z0"]) for p in it["poly"]] + [(*p, it["z1"]) for p in it["poly"]]
        me.from_pydata(v, [], [list(range(n))[::-1], list(range(n, 2 * n))] + [(i, (i + 1) % n, n + (i + 1) % n, n + i) for i in range(n)])
        o = add(me, color, a)
        bm = bmesh.new(); bm.from_mesh(me); bmesh.ops.recalc_face_normals(bm, faces=bm.faces); bm.to_mesh(me); bm.free()
        bevel(o, it.get("bevel", 0))
    elif k == "cloud":
        bm = bmesh.new()
        bmesh.ops.create_icosphere(bm, subdivisions=2, radius=it["r"])
        bv = [v.co.copy() for v in bm.verts]
        bf = [[v.index for v in f.verts] for f in bm.faces]
        bm.free()
        V, F = [], []
        for p in it["p"]:
            n = len(V)
            V += [Vector(p) + b for b in bv]
            F += [[i + n for i in f] for f in bf]
        me.from_pydata(V, [], F)
        me.shade_smooth()
        add(me, color, a)
    elif k == "tube":
        cu = bpy.data.curves.new("c", "CURVE")
        cu.dimensions, cu.bevel_depth, cu.bevel_resolution, cu.use_fill_caps = "3D", it["r"], 4, True
        sp = cu.splines.new("POLY")
        sp.points.add(len(it["p"]) - 1)
        for q, p in zip(sp.points, it["p"]):
            q.co = (*p, 1)
        o = bpy.data.objects.new("t", cu)
        cu.materials.append(mat(color, a))
        bpy.context.collection.objects.link(o)


for f in sorted(src.glob("*.json")):
    if names and f.stem not in names:
        continue
    d = json.loads(f.read_text())
    bpy.ops.wm.read_factory_settings(use_empty=True)
    sc = bpy.context.scene
    for it in d["items"]:
        build(it)
    if d["ground"]:                       # 只接收阴影，背景保持透明
        me = bpy.data.meshes.new("g")
        z = d["table"] - 0.0012
        me.from_pydata([(-3, -3, z), (3, -3, z), (3, 3, z), (-3, 3, z)], [], [(0, 1, 2, 3)])
        add(me, "FFFFFF", 1).is_shadow_catcher = True
    c = d["cam"]
    cam = bpy.data.objects.new("cam", bpy.data.cameras.new("cam"))
    sc.collection.objects.link(cam)
    sc.camera = cam
    cam.location = c["loc"]
    cam.rotation_euler = (Vector(c["at"]) - Vector(c["loc"])).to_track_quat("-Z", "Y").to_euler()
    cam.data.clip_start = 0.01
    if "ortho" in c:
        cam.data.type, cam.data.ortho_scale = "ORTHO", c["ortho"]
    else:
        cam.data.lens = c.get("lens", 50)
    at = Vector(c["at"])
    for off, energy, size in (((0.6, -0.5, 1.0), 8, 0.6), ((-0.8, -0.3, 0.7), 3, 0.8), ((0.1, 0.9, 0.9), 4, 0.6)):
        l = bpy.data.objects.new("l", bpy.data.lights.new("l", "AREA"))
        l.data.energy, l.data.size = energy, size
        l.location = at + Vector(off)
        l.rotation_euler = (-Vector(off)).to_track_quat("-Z", "Y").to_euler()
        sc.collection.objects.link(l)
    w = bpy.data.worlds.new("w")
    sc.world = w
    w.use_nodes = True
    w.node_tree.nodes["Background"].inputs[0].default_value = (1, 1, 1, 1)
    w.node_tree.nodes["Background"].inputs[1].default_value = 0.5
    sc.render.engine = "CYCLES"
    pr = bpy.context.preferences.addons["cycles"].preferences
    try:
        pr.compute_device_type = "METAL"
        pr.get_devices()
        for dev in pr.devices:
            dev.use = True
        sc.cycles.device = "GPU"
    except Exception as e:                # noqa: BLE001
        print("CPU", e)
    sc.cycles.samples, sc.cycles.use_denoising, sc.cycles.transparent_max_bounces = samples, True, 24
    sc.render.film_transparent = True
    sc.view_settings.view_transform = "Standard"
    sc.render.resolution_x, sc.render.resolution_y = d["size"]
    sc.render.image_settings.file_format, sc.render.image_settings.color_mode = "PNG", "RGBA"
    sc.render.filepath = str(dst / f"{f.stem}.png")
    bpy.ops.render.render(write_still=True)
    print("rendered", f.stem)

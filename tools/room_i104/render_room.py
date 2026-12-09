"""Blender: renders of the room USD (imported back: checks the export) -> PNGs.

    $BL -b --factory-startup -P tools/room_i104/render_room.py -- <room_i104_flat.usda> <out_dir> [--samples 64]

view_top.png: orthographic from above with the ceiling hidden (the plan, metres grid in views.json); view_in_<k>.png:
eye-level views (1.5 m) from the points in VIEWS, Cycles with the room's own tube lights plus a weak world.
"""
import json
import math
import os
import sys

import bpy
from mathutils import Euler, Vector

argv = sys.argv[sys.argv.index("--") + 1:]
USD, OUT = os.path.abspath(argv[0]), os.path.abspath(argv[1])
SAMPLES = int(argv[argv.index("--samples") + 1]) if "--samples" in argv else 64
os.makedirs(OUT, exist_ok=True)
VIEWS = [((2.0, 10.8, 1.5), (1.0, -2.0, 1.0)), ((7.5, -1.0, 1.5), (-1.0, 9.0, 1.0)), ((0.0, -16.0, 1.5), (3.0, 3.0, 1.0)),
         ((-2.5, 3.0, 1.5), (6.0, 3.0, 1.0))]

bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.wm.usd_import(filepath=USD, import_guide=False)
sc = bpy.context.scene
for L in bpy.data.lights:          # the USD's tube intensity is set for RTX (build_room.py); 60 W each for Cycles
    if L.type == "AREA":
        L.energy = 60.0
sc.render.engine = "CYCLES"; sc.cycles.samples = SAMPLES; sc.cycles.use_denoising = True
try:
    prefs = bpy.context.preferences.addons["cycles"].preferences
    prefs.compute_device_type = "OPTIX"; prefs.get_devices()
    for d in prefs.devices:
        d.use = d.type == "OPTIX"
    sc.cycles.device = "GPU"
except Exception:
    pass
sc.view_settings.view_transform = "AgX"
w = bpy.data.worlds.new("w"); sc.world = w; w.use_nodes = True
w.node_tree.nodes["Background"].inputs["Strength"].default_value = 0.15
cam = bpy.data.objects.new("cam", bpy.data.cameras.new("cam")); sc.collection.objects.link(cam); sc.camera = cam
ceil = [o for o in bpy.data.objects if o.name.startswith("ceiling")]
xs = [v for o in bpy.data.objects if o.type == "MESH" and o.name.startswith("floor") for v in [(o.matrix_world @ c.co).x for c in o.data.vertices]]
ys = [v for o in bpy.data.objects if o.type == "MESH" and o.name.startswith("floor") for v in [(o.matrix_world @ c.co).y for c in o.data.vertices]]
cx, cy = 0.5 * (min(xs) + max(xs)), 0.5 * (min(ys) + max(ys))
span = max(max(xs) - min(xs), max(ys) - min(ys)) + 1.0
# top
for o in ceil:
    o.hide_render = True
sc.render.resolution_x, sc.render.resolution_y = 900, 1800
cam.data.type = "ORTHO"; cam.data.ortho_scale = span
cam.location = (cx, cy, 20); cam.rotation_euler = (0, 0, 0)
sun = bpy.data.objects.new("sun", bpy.data.lights.new("sun", "SUN")); sun.data.energy = 2.0; sc.collection.objects.link(sun)
sc.render.filepath = os.path.join(OUT, "view_top.png"); bpy.ops.render.render(write_still=True)
json.dump({"center": [cx, cy], "m_per_px": span / 1800, "size": [900, 1800]}, open(os.path.join(OUT, "views.json"), "w"))
sun.hide_render = True
for o in ceil:
    o.hide_render = False
sc.render.resolution_x, sc.render.resolution_y = 1280, 720
cam.data.type = "PERSP"; cam.data.lens = 16
for k, (eye, tgt) in enumerate(VIEWS):
    cam.location = eye
    d = Vector(tgt) - Vector(eye)
    cam.rotation_euler = d.to_track_quat("-Z", "Y").to_euler()
    sc.render.filepath = os.path.join(OUT, f"view_in_{k}.png"); bpy.ops.render.render(write_still=True)
print("[render_room] done", OUT)

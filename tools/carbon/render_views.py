"""Blender: render the assembled car (carbon.usda imported back into Blender: checks the USD round trip) from three views.

    $BL -b --factory-startup -P tools/carbon/render_views.py -- <carbon.usda> <out_dir> [--samples 64] [--size 1600 1000]

Writes <out>/view_34.png (perspective, front-left from above), <out>/view_top.png and <out>/view_side.png (orthographic, the
car frame's x to the right; top: y up, side: z up), and <out>/views.json with each orthographic camera's centre and scale
(metres per pixel), so labels and dimensions can be drawn on the images in car coordinates. Cycles (GPU if one is found).
``--hide name1,name2,...``: parts (spec names) not rendered, e.g. the sensor payload to show the chassis; ``--tag`` suffix of
the file names.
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
W, H = (int(v) for v in argv[argv.index("--size") + 1:argv.index("--size") + 3]) if "--size" in argv else (1600, 1000)
HIDE = argv[argv.index("--hide") + 1].split(",") if "--hide" in argv else []
TAG = argv[argv.index("--tag") + 1] if "--tag" in argv else ""
os.makedirs(OUT, exist_ok=True)

bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.wm.usd_import(filepath=USD)
for o in bpy.data.objects:
    if o.name.split(".")[0] in HIDE:
        o.hide_render = True
sc = bpy.context.scene
sc.render.engine = "CYCLES"
sc.cycles.samples = SAMPLES
sc.cycles.use_denoising = True
try:
    prefs = bpy.context.preferences.addons["cycles"].preferences
    for kind in ("OPTIX", "CUDA"):
        try:
            prefs.compute_device_type = kind
            prefs.get_devices()
            if any(d.type == kind for d in prefs.devices):
                for d in prefs.devices:
                    d.use = d.type == kind
                sc.cycles.device = "GPU"
                break
        except TypeError:
            continue
except KeyError:
    pass
sc.render.resolution_x, sc.render.resolution_y = W, H
sc.render.film_transparent = False
sc.view_settings.view_transform = "AgX"

world = bpy.data.worlds.new("w"); sc.world = world
world.use_nodes = True
world.node_tree.nodes["Background"].inputs["Color"].default_value = (0.92, 0.92, 0.9, 1)
world.node_tree.nodes["Background"].inputs["Strength"].default_value = 0.45
sun = bpy.data.objects.new("sun", bpy.data.lights.new("sun", "SUN"))
sun.data.energy = 1.6
sun.rotation_euler = Euler((math.radians(35), math.radians(15), math.radians(30)))
sc.collection.objects.link(sun)
for nm, loc, rot, e, size in (("softbox_key", (0.6, -0.6, 0.9), (math.radians(45), 0, math.radians(45)), 18.0, 0.8),
                              ("softbox_fill", (-0.7, 0.5, 0.6), (math.radians(60), 0, math.radians(-125)), 9.0, 1.0)):
    L = bpy.data.objects.new(nm, bpy.data.lights.new(nm, "AREA")); L.data.energy = e; L.data.size = size
    L.location = loc; L.rotation_euler = Euler(rot); sc.collection.objects.link(L)
# floor: light grey, catches the shadows (at the wheels' contact, z = -0.0525)
bpy.ops.mesh.primitive_plane_add(size=4, location=(0, 0, -0.0525))
floor = bpy.context.active_object
fm = bpy.data.materials.new("floor"); fm.use_nodes = True
fm.node_tree.nodes["Principled BSDF"].inputs["Base Color"].default_value = (0.8, 0.8, 0.78, 1)
floor.data.materials.append(fm)

cam = bpy.data.objects.new("cam", bpy.data.cameras.new("cam"))
sc.collection.objects.link(cam); sc.camera = cam
views = {}


def shoot(name, loc, rot, ortho=None, lens=50):
    cam.location = Vector(loc); cam.rotation_euler = Euler(rot)
    if ortho:
        cam.data.type = "ORTHO"; cam.data.ortho_scale = ortho
        views[name] = {"center": list(loc[:2]) if name == "top" else [loc[0], loc[2]], "m_per_px": ortho / W, "size": [W, H]}
    else:
        cam.data.type = "PERSP"; cam.data.lens = lens
    floor.hide_render = name == "top"
    sc.render.filepath = os.path.join(OUT, f"view_{name}{TAG}.png")
    bpy.ops.render.render(write_still=True)


shoot("34", (0.62, 0.55, 0.36), (math.radians(64), 0, math.radians(131)), lens=38)
shoot("top", (0.0, 0.0, 1.0), (0, 0, 0), ortho=0.62)
shoot("side", (0.0, -1.0, 0.075), (math.radians(90), 0, 0), ortho=0.62)
json.dump(views, open(os.path.join(OUT, f"views{TAG}.json"), "w"), indent=1)
print("[render_views] done", OUT)

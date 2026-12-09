"""Blender: room I104 shell (floor, walls with the doorway, pillars, ceiling slab, lights) + the object assets -> USD.

    $BL -b --factory-startup -P tools/room_i104/build_room.py -- <out_dir> [--objects objects.json] [--ducts] [--tube-intensity 3000]

Reads room_spec.json (walls, pillars, openings from the lidar map; sim2real scripts/room/) and, with --objects, the object
list (each object's own USD, made by build_objects.py into <out_dir>/objects/, referenced in place: its visual subtree under
/root/visual/objects/<name>, its collision subtree under /root/collision/objects/<name>, translate centre + rotateZ yaw;
with --ducts also the floor ducts as mapped on 2026-11-26 at the origin; by default the floor is clear, tracks are laid
with --track as wanted). Layout of the USD as the hall worlds
(unicorn_sim/worlds/hall): /root/visual (everything the cameras and the ray-cast lidars see, objects included),
/root/collision (static triangle meshes, purpose guide: floor_col, wall_*_col, pillar_*_col, the objects' own),
/root/lights. metersPerUnit 1, Z up, UsdPreviewSurface (skill blender-usd-isaac). Writes <out>/room_i104_flat.usda.
"""
import json
import math
import os
import shutil
import sys

import bpy
import bmesh
from mathutils import Vector

HERE = os.path.dirname(os.path.abspath(__file__))
argv = sys.argv[sys.argv.index("--") + 1:]
OUT = os.path.abspath(argv[0])
OBJ = argv[argv.index("--objects") + 1] if "--objects" in argv else None
LIGHT_W = 60.0    # Blender watts of a tube (its own renders); the USD gets TUBE_INTENSITY
DUCTS = "--ducts" in argv   # the 11-26 duct arrangement; off by default: the user lays tracks as wanted (2026-11-26)
# RTX: RectLight intensity of each tube (normalize on). Blender's export gives 60 W -> 19.1, far too dim in Isaac (the
# room then lives on the RacingSim dome light); 3000 looks like the frames (bright tubes, lit floor), 2026-11-26.
TUBE_INTENSITY = float(argv[argv.index("--tube-intensity") + 1]) if "--tube-intensity" in argv else 3000.0
SPEC = json.load(open(os.path.join(HERE, "room_spec.json")))
os.makedirs(os.path.join(OUT, "textures"), exist_ok=True)
_floor = "floor_epoxy_" if "--procedural-floor" in argv else "floor_photo_"
for f in [f for f in os.listdir(os.path.join(HERE, "textures")) if f.startswith((_floor, "wall_"))]:   # the objects' own: build_objects.py
    shutil.copyfile(os.path.join(HERE, "textures", f), os.path.join(OUT, "textures", f))

bpy.ops.wm.read_factory_settings(use_empty=True)
C = bpy.context.collection
groups = {}
for gname in ("visual", "collision", "lights"):
    e = bpy.data.objects.new(gname, None); C.objects.link(e); groups[gname] = e


def mat_const(name, col, rough, metal=0.0):
    m = bpy.data.materials.new(name); m.use_nodes = True
    b = m.node_tree.nodes["Principled BSDF"]
    b.inputs["Base Color"].default_value = (*col, 1); b.inputs["Roughness"].default_value = rough
    b.inputs["Metallic"].default_value = metal
    return m


def mat_tex(name, albedo, rough=None, rough_const=0.5):
    m = bpy.data.materials.new(name); m.use_nodes = True
    nt = m.node_tree; b = nt.nodes["Principled BSDF"]
    t = nt.nodes.new("ShaderNodeTexImage"); t.image = bpy.data.images.load(os.path.join(OUT, "textures", albedo))
    nt.links.new(t.outputs["Color"], b.inputs["Base Color"])
    if rough:
        r = nt.nodes.new("ShaderNodeTexImage"); r.image = bpy.data.images.load(os.path.join(OUT, "textures", rough))
        r.image.colorspace_settings.name = "Non-Color"; nt.links.new(r.outputs["Color"], b.inputs["Roughness"])
    else:
        b.inputs["Roughness"].default_value = rough_const
    return m


# floor: tile from the bag's camera frames (sim2real scripts/room/floor_texture.py, floor_photo.json), 4 m; the procedural
# floor_epoxy_* stays for --procedural-floor
FLOOR = ("floor_epoxy_albedo.png", "floor_epoxy_rough.png") if "--procedural-floor" in argv else ("floor_photo_albedo.png", "floor_photo_rough.png")
M = {"floor": mat_tex("floor_epoxy", *FLOOR),
     "wall": mat_tex("wall_paint", "wall_paint_albedo.png", rough_const=0.85),
     "ceiling": mat_const("ceiling_dark", (0.33, 0.33, 0.34), 0.9),   # services, trays, pipes: mid grey overall
     "skirting": mat_const("skirting", (0.25, 0.25, 0.26), 0.6),
     "door_frame": mat_const("door_frame", (0.55, 0.55, 0.57), 0.5, 0.6),
     "collision": mat_const("collision", (1, 0, 1), 1.0)}


def mesh_obj(name, verts, faces, parent, mat, uv=None):
    me = bpy.data.meshes.new(name); me.from_pydata(verts, [], faces)
    if uv:
        layer = me.uv_layers.new(name="st")
        for poly in me.polygons:
            for li in poly.loop_indices:
                layer.data[li].uv = uv(Vector(verts[me.loops[li].vertex_index]))
    me.update()
    o = bpy.data.objects.new(name, me); C.objects.link(o); o.parent = groups[parent]
    o.data.materials.append(mat)
    return o


def box(name, x0, x1, y0, y1, z0, z1, parent, mat, uv_tile=None):
    v = [(x, y, z) for x in (x0, x1) for y in (y0, y1) for z in (z0, z1)]
    f = [(0, 2, 3, 1), (4, 5, 7, 6), (0, 1, 5, 4), (2, 6, 7, 3), (0, 4, 6, 2), (1, 3, 7, 5)]
    uv = None
    if uv_tile:
        def uv(p, t=uv_tile):   # box mapping: the two largest extents of the face
            return ((p.x + p.y) / t, p.z / t)
    return mesh_obj(name, v, f, parent, mat, uv)


def polygon_slab(name, poly, z0, z1, parent, mat, tile):
    """Slab of a (possibly concave) polygon: caps by mathutils' tessellation (bmesh's triangulate bridged the L's notch)."""
    from mathutils.geometry import tessellate_polygon
    tris = tessellate_polygon([[Vector((x, y, 0)) for x, y in poly]])
    n_ = len(poly)
    bm = bmesh.new()
    top = [bm.verts.new((x, y, z1)) for x, y in poly]
    for t in tris:
        bm.faces.new([top[i] for i in t])
    if z0 != z1:
        bot = [bm.verts.new((x, y, z0)) for x, y in poly]
        for t in tris:
            bm.faces.new([bot[i] for i in reversed(t)])
        for i in range(n_):
            j = (i + 1) % n_
            bm.faces.new([bot[i], bot[j], top[j], top[i]])
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
    me = bpy.data.meshes.new(name); bm.to_mesh(me); bm.free()
    layer = me.uv_layers.new(name="st")
    for poly_ in me.polygons:
        for li in poly_.loop_indices:
            p = me.vertices[me.loops[li].vertex_index].co
            layer.data[li].uv = (p.x / tile, p.y / tile)
    o = bpy.data.objects.new(name, me); C.objects.link(o); o.parent = groups[parent]; o.data.materials.append(mat)
    return o


poly = SPEC["polygon"]
H = SPEC["wall_height"]; T = SPEC["wall_thickness"]; ZC = SPEC["ceiling_z"]
# floor (top at z 0, 5 cm slab) and its collider
polygon_slab("floor", poly, -0.05, 0.0, "visual", M["floor"], 4.0)
polygon_slab("floor_col", poly, -0.05, 0.0, "collision", M["collision"], 4.0)
# ceiling slab
polygon_slab("ceiling", poly, ZC, ZC + 0.2, "visual", M["ceiling"], 4.0)
# walls: each polygon edge pushed outward by T, split at openings
n = len(poly)
area2 = sum(poly[i][0] * poly[(i + 1) % n][1] - poly[(i + 1) % n][0] * poly[i][1] for i in range(n))
ccw = area2 > 0
openings = SPEC["openings"]
wall_names = {w["name"]: w for w in SPEC["walls"]}
for i in range(n):
    p, q = Vector((*poly[i], 0)), Vector((*poly[(i + 1) % n], 0))
    d = (q - p).normalized()
    out = Vector((d.y, -d.x, 0)) if ccw else Vector((-d.y, d.x, 0))
    # which spec wall is this edge (same axis and position)
    horiz = abs(d.y) < 1e-6
    wname = next((w["name"] for w in SPEC["walls"] if (w["axis"] == "y") == horiz and
                  abs(w["pos"] - (p.y if horiz else p.x)) < 1e-3), f"e{i}")
    a0, a1 = (min(p.x, q.x), max(p.x, q.x)) if horiz else (min(p.y, q.y), max(p.y, q.y))
    cuts = sorted([o["span"] + [o["height"]] for o in openings if o["wall"] == wname])
    segs, t = [], a0 - T
    for c0, c1, hz in cuts:
        segs.append((t, c0, 0.0, H)); segs.append((c0, c1, hz, H)); t = c1
    segs.append((t, a1 + T, 0.0, H))
    pos = p.y if horiz else p.x
    for k, (s0, s1, z0, z1) in enumerate(segs):
        o0 = pos + (out.y if horiz else out.x) * 0.0
        o1 = pos + (out.y if horiz else out.x) * T
        lo, hi = min(o0, o1), max(o0, o1)
        args = (s0, s1, lo, hi) if horiz else (lo, hi, s0, s1)
        nm = f"wall_{wname}_{k}"
        box(nm, *args, z0, z1, "visual", M["wall"], uv_tile=2.0)
        box(nm + "_col", *args, z0, z1, "collision", M["collision"])
        if z0 == 0.0:      # skirting board 8 cm, 1 cm proud of the wall
            sk = (pos - (out.y if horiz else out.x) * 0.01)
            slo, shi = min(sk, pos), max(sk, pos)
            box(nm + "_skirting", *((s0, s1, slo, shi) if horiz else (slo, shi, s0, s1)), 0.0, 0.08, "visual", M["skirting"])
    for c0, c1, hz in cuts:          # door frame (aluminium) around the opening
        for s in (c0, c1 - 0.05):
            box(f"door_frame_{wname}_{s:.2f}", *((s, s + 0.05, pos - 0.02, pos + T) if horiz else (pos - 0.02, pos + T, s, s + 0.05)),
                0.0, hz, "visual", M["door_frame"])
for k, pl in enumerate(SPEC["pillars"]):
    x0, x1, y0, y1 = pl["box"]
    box(f"pillar_{k:02d}_{pl['wall']}", x0, x1, y0, y1, 0.0, H, "visual", M["wall"], uv_tile=2.0)
    box(f"pillar_{k:02d}_{pl['wall']}_col", x0, x1, y0, y1, 0.0, H, "collision", M["collision"])
# lights: rows of tube lights under the services (the frames show long LED tubes), area lights 1.2 x 0.06 m
xs = [poly_[0] for poly_ in poly]; ys = [poly_[1] for poly_ in poly]
k = 0
y = min(ys) + 1.2
while y < max(ys) - 0.6:
    x = min(xs) + 1.2
    while x < max(xs) - 0.6:
        # inside the polygon (ray casting)
        c = False
        for i in range(n):
            (x1_, y1_), (x2_, y2_) = poly[i], poly[(i + 1) % n]
            if (y1_ > y) != (y2_ > y) and x < (x2_ - x1_) * (y - y1_) / (y2_ - y1_) + x1_:
                c = not c
        if c:
            L = bpy.data.lights.new(f"tube_{k:03d}", "AREA"); L.shape = "RECTANGLE"; L.size = 1.2; L.size_y = 0.06
            L.energy = LIGHT_W
            o = bpy.data.objects.new(f"tube_{k:03d}", L); C.objects.link(o); o.parent = groups["lights"]
            o.location = (x, y, 3.05); o.rotation_euler = (0, 0, math.pi / 2); k += 1
        x += 2.4
    y += 2.4
print(f"[build_room] {k} tube lights")
# objects (separate USDs): placeholders that build_usd_refs() replaces with references after the export
obj_list = json.load(open(OBJ))["objects"] if OBJ else []
out_usd = os.path.join(OUT, "room_i104_flat.usda")
bpy.ops.wm.usd_export(filepath=out_usd, selected_objects_only=False, export_materials=True, generate_preview_surface=True,
                      generate_materialx_network=False, convert_orientation=False, convert_scene_units="METERS",
                      export_textures_mode="KEEP", relative_paths=True, root_prim_path="/root", export_uvmaps=True,
                      export_normals=True, export_lights=True)
# physics on the collision meshes, purpose guide; object references
from pxr import Sdf, Usd, UsdGeom, UsdPhysics  # noqa: E402  (Blender's pxr)

st = Usd.Stage.Open(out_usd)
for prim in st.Traverse():
    if prim.IsA(UsdGeom.Mesh) and str(prim.GetPath()).startswith("/root/collision/"):
        UsdGeom.Imageable(prim).CreatePurposeAttr(UsdGeom.Tokens.guide)
        UsdPhysics.CollisionAPI.Apply(prim)
        UsdPhysics.MeshCollisionAPI.Apply(prim).CreateApproximationAttr("none")
for prim in st.Traverse():
    if prim.IsA(UsdGeom.Mesh):
        UsdGeom.Mesh(prim).CreateDoubleSidedAttr(True)
    if prim.GetTypeName() == "RectLight" and str(prim.GetPath()).startswith("/root/lights/"):
        prim.GetAttribute("inputs:intensity").Set(TUBE_INTENSITY)
objs = UsdGeom.Xform.Define(st, "/root/visual/objects")
cols = UsdGeom.Xform.Define(st, "/root/collision/objects")
n_ref = 0
for ob in obj_list + ([{"name": "ducts", "center": [0.0, 0.0], "yaw_deg": 0.0}] if OBJ and DUCTS else []):
    if not ob.get("model", True):
        continue
    asset = f"./objects/{ob['name']}/{ob['name']}.usda"
    if not os.path.exists(os.path.join(OUT, asset)):
        raise FileNotFoundError(f"{asset}: run build_objects.py first")
    for scope, sub in (("visual", "visual"), ("collision", "collision")):
        x = UsdGeom.Xform.Define(st, f"/root/{scope}/objects/{ob['name']}")
        x.AddTranslateOp().Set((ob["center"][0], ob["center"][1], 0.0))
        x.AddRotateZOp().Set(ob["yaw_deg"])
        x.GetPrim().GetReferences().AddReference(asset, f"/{ob['name']}/{sub}")
        if scope == "collision":
            UsdGeom.Imageable(x.GetPrim()).CreatePurposeAttr(UsdGeom.Tokens.guide)
    n_ref += 1
st.GetRootLayer().customLayerData = {"licence": "own work (MIT, UNICORN Racing (HMCLab, UNIST))",
                                     "source": "sim-assets tools/room_i104 (room_spec.json from the lab's MID-360 map)"}
st.GetRootLayer().Save()
print(f"[build_room] wrote {out_usd}: {len(SPEC['pillars'])} pillars, {len(openings)} openings, {n_ref} object assets referenced")

"""Blender: a rigged walking-person avatar (UsdSkel) from a height and clothing colours -> USD for unicorn_sim.worlds.people.

    $BL -b --factory-startup -P tools/people/build_avatar.py -- <spec.json> <out.usda>

spec.json: {"name": "...", "height_m": 1.92, "build": 1.0 (girth factor), "colours_srgb": {"top": [r, g, b], "pants": ..,
"shoes": .., "hair": .., "skin": ..}}.
Skeleton (model frame: x forward, y left, z up, feet on z = 0, arms down in a slight A): joint heights as fractions of
the height (adult averages: hip joint 0.51 H, knee 0.285 H, ankle 0.045 H, shoulder 0.815 H, elbow 0.63 H, wrist
0.485 H, head top 1.0 H). Body: a Skin modifier on the joint tree (radii per joint, wider than deep on the torso), two
levels of subdivision; materials by the nearest bone segment and height (top: torso and arms to the wrist, pants: below
0.50 H on the torso and the legs, shoes: the feet, hair: the top and back of the head, skin: face, neck, hands).
Weights: each vertex to the bones of its two nearest segments (soft by distance). One bone per segment (named after its
start joint), exported as a UsdSkel Skeleton; a SkelAnimation (rest pose) is bound so that the runtime can write the
joints' local rotations each frame. customLayerData: height, joint rest positions, capsule radii (the lidar proxy).
"""
import json
import math
import os
import sys

import bmesh
import bpy
import numpy as np
from mathutils import Vector

argv = sys.argv[sys.argv.index("--") + 1:]
SPEC = json.load(open(argv[0]))
OUT = os.path.abspath(argv[1])
H = float(SPEC["height_m"])
G = float(SPEC.get("build", 1.0))
NAME = SPEC.get("name", "person")

# joint: (parent, (x, y, z) as fractions of H); left = +y
J = {"pelvis": (None, (0.0, 0.0, 0.53)), "spine": ("pelvis", (0.0, 0.0, 0.62)), "chest": ("spine", (0.0, 0.0, 0.73)),
     "neck": ("chest", (0.0, 0.0, 0.845)), "head": ("neck", (0.005, 0.0, 0.905)), "head_top": ("head", (0.0, 0.0, 0.995))}
for s, sg in (("l", 1), ("r", -1)):
    J.update({f"{s}_shoulder": ("chest", (0.0, sg * 0.112, 0.812)), f"{s}_elbow": (f"{s}_shoulder", (-0.005, sg * 0.128, 0.628)),
              f"{s}_wrist": (f"{s}_elbow", (0.01, sg * 0.138, 0.487)), f"{s}_hand": (f"{s}_wrist", (0.012, sg * 0.142, 0.39)),
              f"{s}_hip": ("pelvis", (0.0, sg * 0.05, 0.51)), f"{s}_knee": (f"{s}_hip", (0.005, sg * 0.05, 0.285)),
              f"{s}_ankle": (f"{s}_knee", (-0.005, sg * 0.05, 0.045)), f"{s}_toe": (f"{s}_ankle", (0.105, sg * 0.055, 0.012)),
              f"{s}_heel": (f"{s}_ankle", (-0.035, sg * 0.05, 0.012))})
P = {k: Vector(v[1]) * H for k, v in J.items()}
# skin radii (m) per joint: (across = y, depth = x)
R = {"pelvis": (0.17, 0.13), "spine": (0.16, 0.125), "chest": (0.18, 0.135), "neck": (0.06, 0.06), "head": (0.085, 0.10),
     "head_top": (0.065, 0.075)}
for s in ("l", "r"):
    R.update({f"{s}_shoulder": (0.07, 0.07), f"{s}_elbow": (0.058, 0.058), f"{s}_wrist": (0.042, 0.038), f"{s}_hand": (0.042, 0.022),
              f"{s}_hip": (0.1, 0.1), f"{s}_knee": (0.066, 0.066), f"{s}_ankle": (0.048, 0.048), f"{s}_toe": (0.045, 0.032),
              f"{s}_heel": (0.04, 0.034)})
R = {k: (a * G * H / 1.75, b * G * H / 1.75) for k, (a, b) in R.items()}
LEAF = {"head_top", "l_hand", "r_hand", "l_toe", "r_toe", "l_heel", "r_heel"}
BONES = [k for k in J if k not in LEAF]                      # bone k spans joint k -> its first child
CHILD = {"pelvis": "spine", "spine": "chest", "chest": "neck", "neck": "head", "head": "head_top"}
for s in ("l", "r"):
    CHILD.update({f"{s}_shoulder": f"{s}_elbow", f"{s}_elbow": f"{s}_wrist", f"{s}_wrist": f"{s}_hand",
                  f"{s}_hip": f"{s}_knee", f"{s}_knee": f"{s}_ankle", f"{s}_ankle": f"{s}_toe"})
SEGS = [(J[k][0], k) for k in J if J[k][0]]                   # (parent joint, joint); driven by the parent's bone

bpy.ops.wm.read_factory_settings(use_empty=True)
C = bpy.context.collection
# --- body: skin modifier on the joint tree
names = list(J)
me = bpy.data.meshes.new("body_src")
me.from_pydata([tuple(P[k]) for k in names], [(names.index(J[k][0]), names.index(k)) for k in names if J[k][0]], [])
src = bpy.data.objects.new("body_src", me); C.objects.link(src)
skin = src.modifiers.new("skin", "SKIN"); skin.branch_smoothing = 0.6
for i, k in enumerate(names):
    v = me.skin_vertices[0].data[i]
    v.radius = (R[k][0], R[k][1])
    v.use_root = k == "pelvis"
sub = src.modifiers.new("sub", "SUBSURF"); sub.levels = 2; sub.render_levels = 2
dg = bpy.context.evaluated_depsgraph_get()
body_me = bpy.data.meshes.new_from_object(src.evaluated_get(dg))
bpy.data.objects.remove(src)
body = bpy.data.objects.new(NAME, body_me); C.objects.link(body)


def seg_dist(p, a, b):
    ab = b - a
    t = max(0.0, min(1.0, (p - a).dot(ab) / max(ab.length_squared, 1e-12)))
    return (p - (a + t * ab)).length, t


def srgb2lin(c):
    return tuple(x / 12.92 if x <= 0.04045 else ((x + 0.055) / 1.055) ** 2.4 for x in c)


COL = SPEC["colours_srgb"]
HEM = float(SPEC.get("hem", 0.50))          # where the top ends, fraction of H
mats = {}
for k, rough in (("top", 0.95), ("pants", 0.8), ("shoes", 0.6), ("hair", 0.7), ("skin", 0.55)):
    m = bpy.data.materials.new(f"{NAME}_{k}"); m.use_nodes = True
    b = m.node_tree.nodes["Principled BSDF"]
    b.inputs["Base Color"].default_value = (*srgb2lin(COL[k]), 1); b.inputs["Roughness"].default_value = rough
    body.data.materials.append(m); mats[k] = len(mats)


def region(p, seg):
    a, b = seg
    if b in ("head", "head_top") or a == "head":
        hc = P["head"]
        if p.z > P["head"].z + 0.035 * H / 1.75 or (p.x < hc.x - 0.03 and p.z > P["neck"].z + 0.02):
            return "hair"
        return "skin"
    if b == "neck" or a == "neck":
        return "skin" if p.z > P["neck"].z - 0.01 else "top"
    if a.endswith("_wrist"):
        return "skin"
    if a.endswith("_ankle") or b.endswith("_ankle") and p.z < 0.07 * H:
        return "shoes"
    if a.endswith(("_hip", "_knee")):
        return "pants"
    return "pants" if p.z < HEM * H else "top"     # torso: a straight hem


V = [v.co.copy() for v in body.data.vertices]
nearest = []
for p in V:
    d = sorted((seg_dist(p, P[a], P[b])[0], (a, b)) for a, b in SEGS)
    nearest.append(d)
for poly in body.data.polygons:
    c = sum((V[i] for i in poly.vertices), Vector()) / len(poly.vertices)
    d = min((seg_dist(c, P[a], P[b])[0], (a, b)) for a, b in SEGS)
    poly.material_index = mats[region(c, d[1])]
    poly.use_smooth = True
# --- armature: bone per non-leaf joint, head at the joint, tail at its child (or 5 cm along the parent's direction)
arm_data = bpy.data.armatures.new(f"{NAME}_skeleton")
arm = bpy.data.objects.new(f"{NAME}_rig", arm_data); C.objects.link(arm)
bpy.context.view_layer.objects.active = arm
bpy.ops.object.mode_set(mode="EDIT")
eb = {}
for k in BONES:
    b = arm_data.edit_bones.new(k)
    b.head = P[k]
    tail = P[CHILD[k]] if k in CHILD else P[k] + Vector((0, 0, 0.05))
    b.tail = tail if (tail - P[k]).length > 1e-3 else P[k] + Vector((0, 0, 0.05))
    eb[k] = b
for k in BONES:
    p = J[k][0]
    if p:
        eb[k].parent = eb[p]
        eb[k].use_connect = False
bpy.ops.object.mode_set(mode="OBJECT")
# --- weights: two nearest segments, soft by distance; a segment is driven by its start joint's bone
groups = {k: body.vertex_groups.new(name=k) for k in BONES}
for i, d in enumerate(nearest):
    (d0, s0), (d1, s1) = d[0], d[1]
    b0, b1 = s0[0], s1[0]
    w1 = math.exp(-(d1 - d0) / (0.012 * H / 1.75))
    tot = 1.0 + w1
    groups[b0].add([i], 1.0 / tot, "ADD")
    if b1 != b0:
        groups[b1].add([i], w1 / tot, "ADD")
    else:
        groups[b0].add([i], w1 / tot, "ADD")
body.parent = arm
mod = body.modifiers.new("arm", "ARMATURE"); mod.object = arm
bpy.ops.wm.usd_export(filepath=OUT, selected_objects_only=False, export_materials=True, generate_preview_surface=True,
                      generate_materialx_network=False, convert_orientation=False, convert_scene_units="METERS",
                      export_armatures=True, export_animation=False, root_prim_path=f"/{NAME}", export_normals=True,
                      relative_paths=True)
# --- SkelAnimation in the rest pose + metadata
from pxr import Gf, Sdf, Usd, UsdGeom, UsdSkel  # noqa: E402

st = Usd.Stage.Open(OUT)
skel = next(UsdSkel.Skeleton(p) for p in st.Traverse() if p.IsA(UsdSkel.Skeleton))
joints = list(skel.GetJointsAttr().Get())
rest = skel.GetRestTransformsAttr().Get()
anim = UsdSkel.Animation.Define(st, skel.GetPath().GetParentPath().AppendChild("walk"))
anim.CreateJointsAttr(joints)
tr, rot, sc = [], [], []
for m in rest:
    m = Gf.Matrix4d(m)
    tr.append(Gf.Vec3f(m.ExtractTranslation()))
    q = m.ExtractRotationQuat()
    rot.append(Gf.Quatf(q.GetReal(), Gf.Vec3f(q.GetImaginary())))
    sc.append(Gf.Vec3h(1, 1, 1))
anim.CreateTranslationsAttr(tr); anim.CreateRotationsAttr(rot); anim.CreateScalesAttr(sc)
UsdSkel.BindingAPI.Apply(skel.GetPrim()).CreateAnimationSourceRel().SetTargets([anim.GetPath()])
for p in st.Traverse():
    if p.IsA(UsdGeom.Mesh):
        UsdGeom.Mesh(p).CreateDoubleSidedAttr(True)
UsdGeom.SetStageUpAxis(st, UsdGeom.Tokens.z); UsdGeom.SetStageMetersPerUnit(st, 1.0)
st.SetDefaultPrim(st.GetPrimAtPath(f"/{NAME}"))
caps = {}
for a, b in SEGS:
    ra = max(R[a]) if a in R else 0.05
    rb = max(R[b]) if b in R else 0.05
    caps[f"{a}-{b}"] = [a, b, round(0.5 * (ra + rb), 4)]
st.GetRootLayer().customLayerData = {
    "licence": "own work (MIT, UNICORN Racing (HMCLab, UNIST))", "height_m": H,
    "joints": json.dumps({k: {"parent": J[k][0], "rest": [round(c, 5) for c in P[k]]} for k in J}),
    "bones": json.dumps(BONES), "capsules": json.dumps(caps), "skeleton": str(skel.GetPath()), "animation": str(anim.GetPath())}
st.GetRootLayer().Save()
print(f"[build_avatar] {OUT}: {len(body.data.vertices)} vertices, {len(BONES)} bones, skeleton {skel.GetPath()}")

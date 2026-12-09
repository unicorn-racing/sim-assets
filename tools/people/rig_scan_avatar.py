"""Blender: a scanned / generated person mesh (GLB, e.g. TRELLIS.2 from one photo, standing in a T pose) -> rigged UsdSkel
avatar for unicorn_sim.worlds.people.

    $BL -b --factory-startup -P tools/people/rig_scan_avatar.py -- <person.glb> <out_dir> --name <name> --height 1.92 \
        [--faces 60000] [--arm-hang-deg 8] [--lower-deg 75] [--shoulder-out 1.1] [--shoulder-down 0.05] [--no-heat]

1. Import, join, apply transforms. Up = +z (glTF import). The arm span is the widest horizontal extent: that axis is
   left-right; the front is found from the feet (the lowest slice reaches further forward than the ankles). Turned so
   the front is +x and the person's left is +y; scaled to --height; feet on z = 0, centred on the legs.
2. Joints from the shape: crotch = the highest slice where the legs are still two blobs; legs' centres below it give the
   hip, knee (0.285 H) and ankle (0.045 H) y; the arm line = the slice with the widest span; wrists = arm tips minus a
   hand (0.108 H); shoulders where the torso's half-width is at the arm line; elbows half-way; neck, head from the height
   (0.845 H, 0.905 H) at the head's centre; pelvis just above the crotch; spine, chest between. Same joint names as
   build_avatar.py, so unicorn_sim.worlds.people drives it as it is.
3. Weights: Blender's bone heat (automatic weights) solved on a voxel remesh of the body (generated meshes are not
   closed: bone heat fails on them) and copied over; vertices still without a weight get two-nearest-segment weights. Then the
   arms are lowered (--lower-deg, 75) with the forearms twisted so the palms face the body (50 deg at the elbow, 40 at
   the wrist) and that pose is baked as the rest pose: the walk turns the arms much less.
4. Export UsdSkel + rest-pose SkelAnimation; textures written as plain PNGs (Blender's PNG chunks broke Isaac RTX);
   customLayerData: joints, capsules, arm_down_deg (T pose -> arms hang at --arm-hang-deg).
"""
import json
import math
import os
import struct
import sys
import zlib

import bmesh
import bpy
import numpy as np
from mathutils import Matrix, Vector

argv = sys.argv[sys.argv.index("--") + 1:]
GLB, OUT = os.path.abspath(argv[0]), os.path.abspath(argv[1])


def opt(k, d):
    return type(d)(argv[argv.index(k) + 1]) if k in argv else d


NAME = opt("--name", "person_scan"); H = opt("--height", 1.92); NF = opt("--faces", 60000); HANG = opt("--arm-hang-deg", 8.0)
TEX = os.path.join(OUT, "textures"); os.makedirs(TEX, exist_ok=True)


def write_png(path, rgb):
    arr = (np.clip(rgb, 0, 1) * 255 + 0.5).astype(np.uint8)
    h, w, _ = arr.shape
    raw = b"".join(b"\x00" + arr[r].tobytes() for r in range(h))

    def chunk(t, d):
        return struct.pack(">I", len(d)) + t + d + struct.pack(">I", zlib.crc32(t + d) & 0xFFFFFFFF)
    with open(path, "wb") as f:
        f.write(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
                + chunk(b"IDAT", zlib.compress(raw, 6)) + chunk(b"IEND", b""))


bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.import_scene.gltf(filepath=GLB)
meshes = [o for o in bpy.data.objects if o.type == "MESH"]
for o in meshes:
    o.data.transform(o.matrix_world); o.matrix_world = Matrix.Identity(4); o.parent = None
for o in [o for o in bpy.data.objects if o.type != "MESH"]:
    bpy.data.objects.remove(o)
body = meshes[0]
if len(meshes) > 1:
    with bpy.context.temp_override(active_object=body, selected_editable_objects=meshes, selected_objects=meshes):
        bpy.ops.object.join()
me = body.data
V = np.array([v.co[:] for v in me.vertices])
# --- 1) orientation and scale
z0, z1 = V[:, 2].min(), V[:, 2].max()
ext = V[:, :2].max(0) - V[:, :2].min(0)
lat = int(np.argmax(ext)); fwd = 1 - lat                      # arm span along `lat`
h_ = z1 - z0
low = V[V[:, 2] < z0 + 0.03 * h_]; ank = V[(V[:, 2] > z0 + 0.06 * h_) & (V[:, 2] < z0 + 0.10 * h_)]
sgn = 1.0 if (low[:, fwd].mean() - ank[:, fwd].mean()) > 0 else -1.0
f = np.zeros(3); f[fwd] = sgn                                  # front in the file's frame
up = np.array([0, 0, 1.0]); left = np.cross(up, f)             # x = front, y = left, z = up
R = np.vstack([f, left, up])                                   # rows: new axes
s = H / h_
M = Matrix([[*(s * R[0]), 0], [*(s * R[1]), 0], [*(s * R[2]), 0], [0, 0, 0, 1]])
me.transform(M)
V = np.array([v.co[:] for v in me.vertices])
V[:, 2] -= V[:, 2].min()
legs = V[(V[:, 2] > 0.15 * H) & (V[:, 2] < 0.35 * H)]
V[:, 0] -= legs[:, 0].mean(); V[:, 1] -= legs[:, 1].mean()
for i, v in enumerate(me.vertices):
    v.co = Vector(V[i])
me.update()
# decimate
if len(me.polygons) > NF:
    d = body.modifiers.new("dec", "DECIMATE"); d.ratio = NF / len(me.polygons)
    with bpy.context.temp_override(active_object=body, object=body):
        bpy.ops.object.modifier_apply(modifier="dec")
me = body.data
V = np.array([v.co[:] for v in me.vertices])
print(f"[rig] {len(V)} vertices, {len(me.polygons)} faces, front axis {fwd}{'+' if sgn > 0 else '-'}, scale {s:.3f}")


# --- 2) joints from the shape
def blobs_y(zc, band=0.01):
    """y-intervals of the slice at height zc (gaps > 4 cm split)."""
    y = np.sort(V[np.abs(V[:, 2] - zc) < band, 1])
    if len(y) == 0:
        return []
    cut = np.flatnonzero(np.diff(y) > 0.04)
    starts = np.r_[y[0], y[cut + 1]]; ends = np.r_[y[cut], y[-1]]
    return list(zip(starts, ends))


crotch = None
for zc in np.arange(0.30 * H, 0.60 * H, 0.005):
    b = [iv for iv in blobs_y(zc) if iv[1] - iv[0] > 0.05]
    if len(b) >= 2 and all(abs(iv[0] + iv[1]) / 2 < 0.35 for iv in b[:2]):
        crotch = zc
    elif crotch is not None and len(b) < 2:
        break
crotch = max(crotch or 0.0, 0.46 * H)      # loose trousers close the leg gap early: not below the usual 0.46 H


def leg_centre(zc, side):
    pts = V[(np.abs(V[:, 2] - zc) < 0.01) & (np.sign(V[:, 1]) == side) & (np.abs(V[:, 1]) < 0.3)]
    return np.array([pts[:, 0].mean(), pts[:, 1].mean(), zc]) if len(pts) else np.array([0, side * 0.1, zc])


span = []
for zc in np.arange(0.65 * H, 0.90 * H, 0.005):
    sl = V[np.abs(V[:, 2] - zc) < 0.006]
    if len(sl):
        span.append((sl[:, 1].max() - sl[:, 1].min(), zc))
arm_w, arm_z = max(span)
J = {}
P = {}
for sd, sg in (("l", 1), ("r", -1)):
    hip = leg_centre(crotch - 0.06, sg); knee = leg_centre(0.285 * H, sg); ank = leg_centre(0.05 * H, sg)
    P[f"{sd}_hip"] = np.array([hip[0], hip[1], max(crotch + 0.03, 0.50 * H)])
    P[f"{sd}_knee"] = knee; P[f"{sd}_ankle"] = ank
    P[f"{sd}_toe"] = np.array([ank[0] + 0.105 * H * 0.9, ank[1], 0.015]); P[f"{sd}_heel"] = np.array([ank[0] - 0.04, ank[1], 0.015])
    arm = V[(np.abs(V[:, 2] - arm_z) < 0.04) & (sg * V[:, 1] > 0)]
    tip = arm[np.argmax(sg * arm[:, 1])]
    torso = V[(np.abs(V[:, 2] - (arm_z - 0.12)) < 0.01)]
    tor_half = np.percentile(np.abs(torso[:, 1]), 90) if len(torso) else 0.2
    # shoulder pivot at the outer edge of the torso, a little below the top of the arm (the joint centre, not the
    # collar): a pivot further in made the shoulders bulge when the arms came down
    sh = np.array([0.0, sg * tor_half * opt("--shoulder-out", 1.1), arm_z - opt("--shoulder-down", 0.05)])
    wr = np.array([tip[0], tip[1] - sg * 0.108 * H, arm_z])
    P[f"{sd}_shoulder"] = sh; P[f"{sd}_wrist"] = wr; P[f"{sd}_elbow"] = 0.5 * (sh + wr) + np.array([-0.01, 0, 0])
    P[f"{sd}_hand"] = np.array([tip[0], tip[1], arm_z])
head = V[V[:, 2] > 0.88 * H]
hx, hy = head[:, 0].mean(), head[:, 1].mean()
P["pelvis"] = np.array([0.0, 0.0, max(crotch + 0.06, 0.53 * H)]); P["spine"] = np.array([0.0, 0.0, 0.5 * (crotch + 0.06 + arm_z - 0.1)])
P["chest"] = np.array([0.0, 0.0, arm_z - 0.08]); P["neck"] = np.array([hx, hy, 0.845 * H]); P["head"] = np.array([hx + 0.005, hy, 0.905 * H])
P["head_top"] = np.array([hx, hy, H])
PAR = {"pelvis": None, "spine": "pelvis", "chest": "spine", "neck": "chest", "head": "neck", "head_top": "head"}
for sd in ("l", "r"):
    PAR.update({f"{sd}_shoulder": "chest", f"{sd}_elbow": f"{sd}_shoulder", f"{sd}_wrist": f"{sd}_elbow", f"{sd}_hand": f"{sd}_wrist",
                f"{sd}_hip": "pelvis", f"{sd}_knee": f"{sd}_hip", f"{sd}_ankle": f"{sd}_knee", f"{sd}_toe": f"{sd}_ankle",
                f"{sd}_heel": f"{sd}_ankle"})
CHILD = {"pelvis": "spine", "spine": "chest", "chest": "neck", "neck": "head", "head": "head_top"}
for sd in ("l", "r"):
    CHILD.update({f"{sd}_shoulder": f"{sd}_elbow", f"{sd}_elbow": f"{sd}_wrist", f"{sd}_wrist": f"{sd}_hand",
                  f"{sd}_hip": f"{sd}_knee", f"{sd}_knee": f"{sd}_ankle", f"{sd}_ankle": f"{sd}_toe"})
BONES = list(CHILD)
SEGS = [(PAR[k], k) for k in PAR if PAR[k]] + [("chest", "l_shoulder"), ("chest", "r_shoulder")]
print("[rig] crotch %.3f arm line %.3f span %.3f" % (crotch, arm_z, arm_w), {k: np.round(v, 3).tolist() for k, v in P.items() if k in ("l_shoulder", "l_wrist", "l_hip", "neck")})

# --- 2b) geometric pre-pose: bend the T-pose arms down into an A pose before rigging. The rotation angle grows
# smoothly across the shoulder cap (from where the torso's side is to past the shoulder joint), so the shoulder rounds
# off instead of staying a horizontal shelf (one bone rotating the whole arm made a "coat hanger" shoulder); the
# forearm twists so the palms face the body. The rig is then built on this pose (no big rotations at run time).
PREPOSE = opt("--prepose-deg", 78.0)
if PREPOSE > 0:
    th = math.radians(PREPOSE)
    PIVOTS = []
    for sd, sg in (("l", 1), ("r", -1)):
        sh = P[f"{sd}_shoulder"]
        y_in, y_out = 0.70 * abs(sh[1]), abs(sh[1]) + opt("--cap-m", 0.06)      # the cap where the angle ramps up
        # pivot on the top surface of the shoulder (the acromion): the top stays, the armpit folds into the torso
        # (a pivot at the arm's centre line pushed the top of the arm outwards: balloon shoulders)
        py_ = abs(sh[1]) + opt("--pivot-out-m", 0.03)
        sl = V[(np.abs(sg * V[:, 1] - py_) < 0.015) & (np.abs(V[:, 2] - arm_z) < 0.15)]
        pz_ = (float(np.percentile(sl[:, 2], 95)) if len(sl) else arm_z + 0.06) - opt("--pivot-below-top-m", 0.035)
        pivot = np.array([0.0, sg * py_, pz_]); PIVOTS.append(pivot)
        ay = sg * V[:, 1]
        u = np.clip((ay - y_in) / (y_out - y_in), 0, 1); u = u * u * (3 - 2 * u)
        # only the arm and the shoulder above the armpit: below it, the torso's side keeps still
        gate = np.clip((V[:, 2] - (arm_z - 0.16)) / 0.06, 0, 1)
        gate = np.maximum(gate, np.clip((ay - (abs(sh[1]) + 0.10)) / 0.05, 0, 1) * (V[:, 2] > arm_z - 0.5))
        w = u * gate
        a = -sg * th * w
        dy, dz = V[:, 1] - pivot[1], V[:, 2] - pivot[2]
        V[:, 1] = pivot[1] + dy * np.cos(a) - dz * np.sin(a)
        V[:, 2] = pivot[2] + dy * np.sin(a) + dz * np.cos(a)

        def rot_pt(q):
            dq = q - pivot; aa = -sg * th
            return np.array([q[0], pivot[1] + dq[1] * math.cos(aa) - dq[2] * math.sin(aa), pivot[2] + dq[1] * math.sin(aa) + dq[2] * math.cos(aa)])
        for k in ("elbow", "wrist", "hand"):
            P[f"{sd}_{k}"] = rot_pt(P[f"{sd}_{k}"])
        P[f"{sd}_shoulder"] = np.array([0.0, sg * (abs(sh[1]) - 0.01), pivot[2] - 0.06])   # joint centre under the acromion
        # forearm twist (palms to the body), ramping from the elbow to the wrist, about the forearm's axis
        e, wr = P[f"{sd}_elbow"], P[f"{sd}_wrist"]
        ax_ = (wr - e) / np.linalg.norm(wr - e)
        t_ = ((V - e) @ ax_) / np.linalg.norm(wr - e)
        rad = np.linalg.norm((V - e) - np.outer((V - e) @ ax_, ax_), axis=1)
        on = (t_ > -0.1) & (rad < 0.12) & (w > 0.95)        # arm vertices only (not the jacket's hem by the hand)
        tw = np.clip(t_, 0, 1.2) * math.radians(opt("--twist-deg", 70.0)) * sg
        for i in np.flatnonzero(on):
            r_ = V[i] - e; k_ = ax_; c_, s_ = math.cos(tw[i]), math.sin(tw[i])
            V[i] = e + r_ * c_ + np.cross(k_, r_) * s_ + k_ * (k_ @ r_) * (1 - c_)
    # shoulder slope: in the T pose the line from the neck to the shoulder is raised with the arms; drop the top of
    # each shoulder (more towards the outside) so it slopes down from the neck as when the arms hang
    drop = opt("--slope-drop-m", 0.04)
    if drop > 0:
        for pv in PIVOTS:
            sg_ = 1.0 if pv[1] > 0 else -1.0
            ay = sg_ * V[:, 1]
            u = np.clip((ay - 0.09) / (abs(pv[1]) + 0.03 - 0.09), 0, 1); u = u * u * (3 - 2 * u)
            g = np.clip((V[:, 2] - (pv[2] - 0.12)) / 0.08, 0, 1) * (V[:, 2] < pv[2] + 0.12) * (ay > 0.05)
            V[:, 2] -= drop * u * g
    # round the shoulders: Laplacian smoothing of the vertices around each pivot (the bend leaves a corner there)
    E = np.array([e.vertices[:] for e in me.edges])
    deg = np.bincount(E.ravel(), minlength=len(V)).astype(float)
    sm = np.zeros(len(V))
    for pv in PIVOTS:
        d = np.linalg.norm(V - pv, axis=1)
        sm = np.maximum(sm, np.clip(1.0 - d / opt("--round-m", 0.08), 0, 1))
    for _ in range(int(opt("--round-it", 8))):
        acc = np.zeros_like(V)
        np.add.at(acc, E[:, 0], V[E[:, 1]]); np.add.at(acc, E[:, 1], V[E[:, 0]])
        avg = acc / np.maximum(deg, 1)[:, None]
        V += (0.5 * sm)[:, None] * (avg - V)
    for i, v in enumerate(me.vertices):
        v.co = Vector(V[i])
    me.update()
    print(f"[rig] pre-posed the arms {PREPOSE:.0f} deg down with a soft shoulder cap, forearms twisted, shoulders rounded")

# --- 3) armature + weights
arm_d = bpy.data.armatures.new(f"{NAME}_skeleton"); arm = bpy.data.objects.new(f"{NAME}_rig", arm_d)
bpy.context.collection.objects.link(arm); bpy.context.view_layer.objects.active = arm
bpy.ops.object.mode_set(mode="EDIT")
eb = {}
for k in BONES:
    b = arm_d.edit_bones.new(k); b.head = Vector(P[k]); t = Vector(P[CHILD[k]])
    b.tail = t if (t - b.head).length > 1e-3 else b.head + Vector((0, 0, 0.05)); eb[k] = b
for k in BONES:
    if PAR[k]:
        eb[k].parent = eb[PAR[k]]
bpy.ops.object.mode_set(mode="OBJECT")


def seg_d(p, a, b):
    ab = b - a
    t = np.clip(((p - a) @ ab) / max(ab @ ab, 1e-12), 0, 1)
    return np.linalg.norm(p - (a + t[:, None] * ab), axis=1)


D = np.stack([seg_d(V, P[a], P[b]) for a, b in SEGS], 1)
order = np.argsort(D, 1)
# weights: Blender's bone heat (smooth over the surface: better shoulders than nearest-segment weights); vertices it
# leaves without a weight (generated meshes are not always watertight) get the two-nearest-segment weights
md = None
if "--no-heat" not in argv:
    # bone heat needs a closed surface: solve it on a voxel remesh of the body, then copy the weights over
    proxy = bpy.data.objects.new("heat_proxy", body.data.copy()); bpy.context.collection.objects.link(proxy)
    rm = proxy.modifiers.new("remesh", "REMESH"); rm.mode = "VOXEL"; rm.voxel_size = opt("--heat-voxel", 0.012)
    with bpy.context.temp_override(active_object=proxy, object=proxy):
        bpy.ops.object.modifier_apply(modifier="remesh")
    print(f"[rig] heat proxy {len(proxy.data.vertices)} vertices")
    try:
        with bpy.context.temp_override(active_object=arm, object=arm, selected_objects=[proxy, arm],
                                       selected_editable_objects=[proxy, arm]):
            bpy.ops.object.parent_set(type="ARMATURE_AUTO")
        dt = body.modifiers.new("wt", "DATA_TRANSFER"); dt.object = proxy
        dt.use_vert_data = True; dt.data_types_verts = {"VGROUP_WEIGHTS"}; dt.vert_mapping = "POLYINTERP_NEAREST"
        dt.layers_vgroup_select_src = "ALL"; dt.layers_vgroup_select_dst = "NAME"
        with bpy.context.temp_override(active_object=body, object=body):
            bpy.ops.object.datalayout_transfer(modifier="wt")
            bpy.ops.object.modifier_apply(modifier="wt")
        md = body.modifiers.new("Armature", "ARMATURE")
    except Exception as e:  # noqa: BLE001
        print("[rig] bone heat failed:", repr(e)[:160])
    bpy.data.objects.remove(proxy)
groups = {k: (body.vertex_groups.get(k) or body.vertex_groups.new(name=k)) for k in BONES}
gidx = {g.index for g in groups.values()}
unweighted = [v.index for v in me.vertices if not any(g.group in gidx and g.weight > 1e-4 for g in v.groups)]
print(f"[rig] bone heat: {'on' if md else 'off'}, vertices without weight {len(unweighted)} of {len(V)}")
for i in unweighted:
    s0, s1 = order[i, 0], order[i, 1]
    b0, b1 = SEGS[s0][0], SEGS[s1][0]
    w1 = math.exp(-(D[i, s1] - D[i, s0]) / 0.015); tot = 1 + w1
    groups[b0].add([i], 1 / tot, "ADD"); groups[b1].add([i], w1 / tot, "ADD")
body.parent = arm
if md is None:
    md = body.modifiers.new("Armature", "ARMATURE")
md.object = arm

# --- 3b) arms down to an A pose with the palms towards the body, baked as the new rest pose (the walk then turns
# the arms by tens of degrees, not 80+: less shoulder distortion)
LOWER = opt("--lower-deg", 0.0)      # rotations of the rig; the pre-pose above does it on the mesh
if LOWER > 0:
    bpy.context.view_layer.objects.active = arm
    bpy.ops.object.mode_set(mode="POSE")
    pb = arm.pose.bones

    def rot_about(bone, axis, ang):
        h = pb[bone].matrix.to_translation()
        Rm = Matrix.Rotation(ang, 4, Vector(axis))
        pb[bone].matrix = Matrix.Translation(h) @ Rm @ Matrix.Translation(-h) @ pb[bone].matrix
        bpy.context.view_layer.update()
    for sd, sg in (("l", 1), ("r", -1)):
        rot_about(f"{sd}_shoulder", (1, 0, 0), -sg * math.radians(LOWER))
        a_dir = (pb[f"{sd}_wrist"].head - pb[f"{sd}_elbow"].head).normalized()
        rot_about(f"{sd}_elbow", a_dir, sg * math.radians(50))
        a_dir = (pb[f"{sd}_hand"].head - pb[f"{sd}_wrist"].head).normalized() if f"{sd}_hand" in pb else a_dir
        rot_about(f"{sd}_wrist", a_dir, sg * math.radians(40))
    bpy.ops.object.mode_set(mode="OBJECT")
    with bpy.context.temp_override(active_object=body, object=body):
        bpy.ops.object.modifier_apply(modifier=md.name)
    bpy.context.view_layer.objects.active = arm
    bpy.ops.object.mode_set(mode="POSE")
    bpy.ops.pose.armature_apply(selected=False)
    bpy.ops.object.mode_set(mode="OBJECT")
    md = body.modifiers.new("Armature", "ARMATURE"); md.object = arm
    for k in BONES:                                           # new rest positions of the joints
        P[k] = np.array(arm.data.bones[k].head_local[:])
        if k in CHILD and CHILD[k] not in BONES:
            P[CHILD[k]] = np.array(arm.data.bones[k].tail_local[:])
    print(f"[rig] arms lowered {LOWER:.0f} deg, palms turned in; rest pose baked")
body.name = f"{NAME}_body"
# --- 4) textures as plain PNGs, export
for img in bpy.data.images:
    if img.size[0] == 0:
        continue
    w, h = img.size
    px = np.empty(w * h * 4, np.float32); img.pixels.foreach_get(px)
    p = os.path.join(TEX, f"{NAME}_{len(os.listdir(TEX))}.png")
    write_png(p, px.reshape(h, w, 4)[::-1, :, :3])
    img.filepath_raw = p; img.source = "FILE"; img.reload()
out_usd = os.path.join(OUT, f"{NAME}.usda")
bpy.ops.wm.usd_export(filepath=out_usd, selected_objects_only=False, export_materials=True, generate_preview_surface=True,
                      generate_materialx_network=False, convert_orientation=False, convert_scene_units="METERS",
                      export_armatures=True, export_animation=False, root_prim_path=f"/{NAME}", export_normals=True,
                      export_uvmaps=True, relative_paths=True, export_textures_mode="KEEP")
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdSkel  # noqa: E402

stg = Usd.Stage.Open(out_usd)
skel = next(UsdSkel.Skeleton(p) for p in stg.Traverse() if p.IsA(UsdSkel.Skeleton))
joints = list(skel.GetJointsAttr().Get()); rest = skel.GetRestTransformsAttr().Get()
anim = UsdSkel.Animation.Define(stg, skel.GetPath().GetParentPath().AppendChild("walk"))
anim.CreateJointsAttr(joints)
tr, rot, sc = [], [], []
for m in rest:
    m = Gf.Matrix4d(m); tr.append(Gf.Vec3f(m.ExtractTranslation())); q = m.ExtractRotationQuat()
    rot.append(Gf.Quatf(q.GetReal(), Gf.Vec3f(q.GetImaginary()))); sc.append(Gf.Vec3h(1, 1, 1))
anim.CreateTranslationsAttr(tr); anim.CreateRotationsAttr(rot); anim.CreateScalesAttr(sc)
UsdSkel.BindingAPI.Apply(skel.GetPrim()).CreateAnimationSourceRel().SetTargets([anim.GetPath()])
for p in list(stg.Traverse()):
    if p.IsA(UsdGeom.Mesh):
        UsdGeom.Mesh(p).CreateDoubleSidedAttr(True)
    a_ = p.GetAttribute("inputs:file")
    if a_ and a_.Get() is not None and a_.Get().path and not a_.Get().path.startswith(("./", "../", "/")):
        a_.Set(Sdf.AssetPath("./" + a_.Get().path))
    if p.HasAPI(UsdLux.LightAPI) or p.GetTypeName().endswith("Light"):
        stg.RemovePrim(p.GetPath())
        continue
    m_ = p.GetAttribute("inputs:metallic")
    if m_ and m_.HasAuthoredConnections():                  # people are not metal (the generator's guess made them dark)
        m_.ClearConnections(); m_.Set(0.0)
UsdGeom.SetStageUpAxis(stg, UsdGeom.Tokens.z); UsdGeom.SetStageMetersPerUnit(stg, 1.0)
stg.SetDefaultPrim(stg.GetPrimAtPath(f"/{NAME}"))
ua = P["l_elbow"] - P["l_shoulder"]
abd = math.degrees(math.atan2(abs(ua[1]), -ua[2]))
RAD = {"pelvis-spine": 0.17, "spine-chest": 0.17, "chest-neck": 0.17, "neck-head": 0.07, "head-head_top": 0.1}
for sd in ("l", "r"):
    RAD.update({f"{sd}_shoulder-{sd}_elbow": 0.065, f"{sd}_elbow-{sd}_wrist": 0.055, f"{sd}_wrist-{sd}_hand": 0.045,
                f"{sd}_hip-{sd}_knee": 0.095, f"{sd}_knee-{sd}_ankle": 0.065, f"{sd}_ankle-{sd}_toe": 0.05})
caps = {f"{PAR[k]}-{k}": [PAR[k], k, RAD[f"{PAR[k]}-{k}"]] for k in PAR if PAR[k] and f"{PAR[k]}-{k}" in RAD}
topo, seen = [], set()
while len(topo) < len(PAR):
    for k in PAR:
        if k not in seen and (PAR[k] is None or PAR[k] in seen):
            topo.append(k); seen.add(k)
stg.GetRootLayer().customLayerData = {
    "licence": "mesh generated from the subject's own photo (TRELLIS.2, MIT); rig: own work", "height_m": H,
    "joints": json.dumps({k: {"parent": PAR[k], "rest": [round(float(c), 5) for c in P[k]]} for k in topo}),
    "joint_map": json.dumps({j.split("/")[-1]: j.split("/")[-1] for j in joints}), "capsules": json.dumps(caps),
    "arm_down_deg": round(abd - HANG, 2), "skeleton": str(skel.GetPath()), "animation": str(anim.GetPath()),
    "bones": json.dumps(BONES)}
stg.GetRootLayer().Save()
print(f"[rig] wrote {out_usd}: arms at {abd:.1f} deg from hanging -> arm_down {abd - HANG:.1f}")

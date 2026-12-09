"""Blender + MPFB2: a person avatar from a phenotype, a height, clothing colours and face photos -> UsdSkel USD for
unicorn_sim.worlds.people (walking NPC).

    BLENDER_USER_RESOURCES=<folder with MPFB2 installed as extension user_default.mpfb> \
        $BL -b -P tools/people/build_mpfb_avatar.py -- <spec.json> <out_dir>

Needs MPFB2 (MakeHuman for Blender, code GPL-3, base mesh / targets / rigs CC0) installed as a Blender extension in a
separate user folder (``blender --command extension install-file --repo user_default --enable mpfb.zip`` with
BLENDER_USER_RESOURCES set): the user's own Blender settings stay untouched. Writes <out>/<name>.usda, textures/,
preview renders are left to the caller.

spec.json: name, height_m, phenotype (MPFB macro values), targets [{target, value}], colours_srgb {jacket, shirt,
zipper, pants, shoes, hair, skin, glasses}, jacket {hem (fraction of height), thickness_m}, hair {front_above_eyes_m,
side_below_eyes_m, back_below_eyes_m, thickness_m}, glasses {lens_w_m, lens_h_m, ...} or null, photos [{file, view:
"front", landmarks_px {l_eye, r_eye, nose, mouth, chin}}] (l_ = the person's left).

Steps: 1) MPFB human with the game_engine rig, shape keys baked, helper geometry removed (the eye / mouth helper
centroids are read first: landmarks). 2) Turned so the front is +x (MakeHuman: -y), scaled so the top of the head is at
height_m, feet on z = 0. 3) Regions by the dominant bone weight and height: jacket (spine, clavicles, arms to the wrist,
pelvis above the hem), pants, shoes, skin; the jacket is inflated by thickness_m along the normals (thickness field
smoothed over the mesh so the cuffs and hem step softly), pants and shoes a little. A zipper line and the
front) and a zipper line. 4) Hair: the head's faces above a hairline that is high at the forehead, drops over the
temples and ears and to the nape at the back, pushed out by thickness_m and closed downwards (a solid shell weighted to
the head). 5) Glasses: thin metal rims around the eyes, bridge and temples. 6) Face: the skin texture (body UV map) is
the photo's skin colour, with the front photo projected onto the face: a 2-D affine map from the model's (y, z) of the
landmarks (eye centres from MPFB's eye joints, nose tip = front-most head vertex near the middle, mouth = the lips' centroid, chin = lowest front point) to their pixels, weighted by how squarely each texel faces the camera. 7) USD export
(UsdSkel) + a rest-pose SkelAnimation + customLayerData for unicorn_sim.worlds.people: joints (semantic names -> rest
positions), joint_map (USD joint -> semantic), capsules, arm_down_deg (the rig's arms are in an A pose).
"""
import json
import math
import os
import shutil
import sys

import bmesh
import bpy
import numpy as np
from mathutils import Matrix, Vector

from bl_ext.user_default.mpfb.services.humanservice import HumanService

argv = sys.argv[sys.argv.index("--") + 1:]
SPEC = json.load(open(argv[0]))
OUT = os.path.abspath(argv[1])
SPEC_DIR = os.path.dirname(os.path.abspath(argv[0]))
NAME = SPEC["name"]
H = float(SPEC["height_m"])
TEX = os.path.join(OUT, "textures")
os.makedirs(TEX, exist_ok=True)
COL = SPEC["colours_srgb"]


def srgb2lin(c):
    return tuple(x / 12.92 if x <= 0.04045 else ((x + 0.055) / 1.055) ** 2.4 for x in c)


def override(objs, active):
    return bpy.context.temp_override(active_object=active, object=active, selected_objects=objs,
                                     selected_editable_objects=objs)


# ---------------------------------------------------------------- 1) MPFB human
for o in list(bpy.data.objects):
    bpy.data.objects.remove(o)
info = {"phenotype": SPEC["phenotype"], "targets": SPEC.get("targets", []), "rig": "game_engine",
        "skin_material_type": "NONE", "skin_mhmat": "", "skin_material_settings": {}, "eyes_material_type": "MAKESKIN",
        "eyes_material_settings": {}, "color_adjustments": {}, "eyes": "", "eyebrows": "", "eyelashes": "", "hair": "",
        "proxy": "", "clothes": [], "teeth": "", "tongue": "", "makeup": [], "expressions": []}
st = HumanService.get_default_deserialization_settings()
st["subdiv_levels"] = 0
body = HumanService.deserialize_from_dict(info, st)
arm = body.parent
with override([body], body):
    bpy.ops.object.shape_key_remove(all=True, apply_mix=True)
for m in list(body.modifiers):
    if m.type == "MASK":
        body.modifiers.remove(m)
# world transforms into the data, objects at identity; then turn (front -y -> +x) and scale
Mb, Ma = body.matrix_world.copy(), arm.matrix_world.copy()
body.parent = None
body.data.transform(Mb); body.matrix_world = Matrix.Identity(4)
arm.data.transform(Ma); arm.matrix_world = Matrix.Identity(4)
turn = Matrix.Rotation(math.radians(90), 4, "Z")
body.data.transform(turn); arm.data.transform(turn)
me = body.data
gidx = {g.name: g.index for g in body.vertex_groups}


def group_members(name, min_w=0.5):
    gi = gidx[name]
    return [v.index for v in me.vertices if any(g.group == gi and g.weight >= min_w for g in v.groups)]


body_v = set(group_members("body", 0.01))
top = max(me.vertices[i].co.z for i in body_v)
s = H / top
S = Matrix.Scale(s, 4)
body.data.transform(S); arm.data.transform(S)
V = np.array([v.co[:] for v in me.vertices])


def centroid(gname):
    idx = group_members(gname, 0.01)
    return V[idx].mean(0)


LM3 = {"l_eye": centroid("joint-l-eye"), "r_eye": centroid("joint-r-eye"), "mouth": centroid("lips")}
EYE_R = {}
for _sd in ("l", "r"):
    _ev = V[group_members(f"helper-{_sd}-eye", 0.01)]
    EYE_R[_sd] = (float(np.linalg.norm(_ev - _ev.mean(0), axis=1).mean()), _ev.mean(0) - LM3[f"{_sd}_eye"])
_lips_flag = np.zeros(len(V), bool); _lips_flag[group_members("lips", 0.01)] = True
_ears = np.array(group_members("ears", 0.01))
if len(_ears) and SPEC.get("hair", {}).get("cover_ears", True):
    for sg in (1, -1):
        e = _ears[np.sign(V[_ears, 1]) == sg]
        root = e[np.argsort(np.abs(V[e, 1]))[: max(3, len(e) // 5)]]
        c = V[root].mean(0)
        V[e] = c + 0.15 * (V[e] - c)
        for i in e:
            me.vertices[i].co = Vector(V[i])
head_bone_vg = gidx.get("head")
# delete helper geometry (everything outside the "body" group)
bm = bmesh.new(); bm.from_mesh(me)
bm.verts.ensure_lookup_table()
bmesh.ops.delete(bm, geom=[bm.verts[i] for i in range(len(bm.verts)) if i not in body_v], context="VERTS")
bm.to_mesh(me); bm.free()
me.update()
_keep = np.array(sorted(body_v))
_lips_after = np.flatnonzero(_lips_flag[_keep])


def group_members_after(name):
    return _lips_after
V = np.array([v.co[:] for v in me.vertices])
N = np.array([v.normal[:] for v in me.vertices])
bones = [b.name for b in arm.data.bones]
bone_vg = [gidx_name for gidx_name in bones if gidx_name in {g.name for g in body.vertex_groups}]
vg_index = {g.name: g.index for g in body.vertex_groups}
W = np.zeros((len(V), len(bone_vg)))
col_of = {vg_index[b]: k for k, b in enumerate(bone_vg)}
for v in me.vertices:
    for g in v.groups:
        if g.group in col_of:
            W[v.index, col_of[g.group]] = g.weight
dom = np.array(bone_vg)[W.argmax(1)]
head_mask = np.isin(dom, ["head", "neck_01"]) & (V[:, 2] > 0.80 * H)
front = head_mask & (np.abs(V[:, 1]) < 0.012)
nose_i = np.flatnonzero(front)[np.argmax(V[front, 0])]
LM3["nose"] = V[nose_i]
# chin (menton, the photo's "chin" = bottom of the chin): below the chin's most forward point, where the midline
# profile has fallen back by 2 cm
fr = np.flatnonzero(front & (V[:, 0] > LM3["mouth"][0] - 0.04) & (V[:, 2] < LM3["mouth"][2] - 0.02)
                    & (V[:, 2] > LM3["mouth"][2] - 0.09))
tip = fr[np.argmax(V[fr, 0])]
below = fr[(V[fr, 2] < V[tip, 2]) & (V[fr, 0] < V[tip, 0] - 0.02)]
LM3["chin"] = V[below[np.argmax(V[below, 2])]] if len(below) else V[tip] - np.array([0, 0, 0.012])
print("[mpfb] scale", round(s, 4), "landmarks", {k: np.round(v, 3).tolist() for k, v in LM3.items()})

# ---------------------------------------------------------------- 2b) face: more landmarks, camera fit, warp to the photo
head_v = np.flatnonzero(np.isin(dom, ["head", "neck_01"]) & (V[:, 2] > LM3["chin"][2] - 0.03))
lips = np.array(group_members_after("lips"))
LM3["mouth_l"], LM3["mouth_r"] = V[lips[np.argmax(V[lips, 1])]], V[lips[np.argmin(V[lips, 1])]]
mid_l = lips[np.abs(V[lips, 1]) < 0.006]
LM3["lip_low"] = V[mid_l[np.argmin(V[mid_l, 2])]] if len(mid_l) else LM3["mouth"]
nz = LM3["nose"]
wing = head_v[(V[head_v, 2] > nz[2] - 0.02) & (V[head_v, 2] < nz[2] + 0.003) & (V[head_v, 0] > nz[0] - 0.022)]
LM3["nose_l"], LM3["nose_r"] = V[wing[np.argmax(V[wing, 1])]], V[wing[np.argmin(V[wing, 1])]]
for sd, sg in (("l", 1), ("r", -1)):
    e = LM3[f"{sd}_eye"]
    lid = head_v[(np.linalg.norm(V[head_v] - e, axis=1) < 0.03) & (V[head_v, 0] > e[0] + 0.004) & (np.abs(V[head_v, 2] - e[2]) < 0.006)]
    if len(lid):
        LM3[f"{sd}_eye_out"] = V[lid[np.argmax(sg * V[lid, 1])]]
        LM3[f"{sd}_eye_in"] = V[lid[np.argmin(sg * V[lid, 1])]]


def rot(pitch, yaw):
    Rz = np.array([[math.cos(yaw), -math.sin(yaw), 0], [math.sin(yaw), math.cos(yaw), 0], [0, 0, 1]])
    Ry = np.array([[math.cos(pitch), 0, math.sin(pitch)], [0, 1, 0], [-math.sin(pitch), 0, math.cos(pitch)]])
    return Ry @ Rz


def fit_camera(ph, keys):
    B2 = np.array([ph["landmarks_px"][k] for k in keys], float)
    L3 = np.array([LM3[k] for k in keys]); ctr = L3.mean(0)
    best = None
    for pitch in np.radians(np.arange(-40, 41, 1.0)):
        for yaw in np.radians(np.arange(-30, 31, 1.0)):
            Rc = rot(pitch, yaw)
            Q = (L3 - ctr) @ Rc.T
            A3 = np.c_[Q[:, 1], Q[:, 2], np.ones(len(Q))]
            M_, *_ = np.linalg.lstsq(A3, B2, rcond=None)
            err = float(np.sqrt(((A3 @ M_ - B2) ** 2).sum(1)).mean())
            if best is None or err < best[0]:
                best = (err, pitch, yaw, Rc, M_, ctr)
    return best


def silhouette(Rc, ctr, zlev):
    ring = head_v[np.abs(V[head_v, 2] - zlev) < 0.006]
    q = (V[ring] - ctr) @ Rc.T
    return V[ring[np.argmax(q[:, 1])]], V[ring[np.argmin(q[:, 1])]]


FRONT = next((p for p in SPEC.get("photos", []) if p.get("view", "front") == "front"), None)
if FRONT:
    RIGID = [k for k in ("l_eye", "r_eye", "nose", "mouth_l", "mouth_r") if k in FRONT["landmarks_px"]]
    for it in range(4):
        err, pitch, yaw, Rc, M, ctr = fit_camera(FRONT, RIGID)
        if "face_l_mouth" in FRONT["landmarks_px"]:
            LM3["face_l_mouth"], LM3["face_r_mouth"] = silhouette(Rc, ctr, LM3["mouth"][2])
        keys = [k for k in FRONT["landmarks_px"] if k in LM3]
        A2 = M[:2].T                                         # [px py] = A2 @ [y' z'] + b
        src, dst = [], []
        targets = {k: np.array(FRONT["landmarks_px"][k], float) for k in keys}
        # face outline: per photo row, the head vertices projecting onto that row, the left- and right-most of them
        qh = (V[head_v] - ctr) @ Rc.T
        pxh = qh[:, 1:] @ A2.T + M[2]
        q_eye = np.mean([((LM3[k] - ctr) @ Rc.T)[0] for k in ("l_eye", "r_eye")])
        facing = (qh[:, 0] > q_eye - 0.06) & (dom[head_v] == "head")
        for j, (Y, xl, xr) in enumerate(FRONT.get("outline_px", [])):
            row = np.flatnonzero(facing & (np.abs(pxh[:, 1] - Y) < 8))
            if len(row) < 2:
                continue
            for nm, i_, tx in ((f"out{j}_l", row[np.argmin(pxh[row, 0])], xl), (f"out{j}_r", row[np.argmax(pxh[row, 0])], xr)):
                LM3[nm] = V[head_v[i_]].copy(); keys.append(nm); targets[nm] = np.array([tx, Y], float)
        for k in keys:
            q = (LM3[k] - ctr) @ Rc.T
            px = A2 @ q[1:] + M[2]
            d_cam = np.linalg.solve(A2, targets[k] - px)
            src.append(LM3[k]); dst.append(Rc.T @ np.array([0.0, d_cam[0], d_cam[1]]))
        print(f"[mpfb] warp {it}: pitch {math.degrees(pitch):.0f} yaw {math.degrees(yaw):.0f}, landmark offsets mm",
              {k: round(float(np.linalg.norm(d)) * 1000, 1) for k, d in zip(keys, dst)})
        if it == 3:
            CAM = (Rc, M, ctr)
            break
        # anchors with no displacement: around the back of the head and the neck
        anc = [np.array([LM3["nose"][0] - 0.2, 0, LM3["l_eye"][2]]), np.array([LM3["nose"][0] - 0.1, 0.1, LM3["l_eye"][2] + 0.08]),
               np.array([LM3["nose"][0] - 0.1, -0.1, LM3["l_eye"][2] + 0.08]), np.array([LM3["nose"][0] - 0.1, 0, LM3["chin"][2] - 0.06]),
               np.array([LM3["nose"][0] - 0.06, 0, LM3["l_eye"][2] + 0.11])]
        C = np.vstack([np.array(src), np.array(anc)])
        D = np.vstack([np.array(dst), np.zeros((len(anc), 3))])
        sig = 0.032
        Phi = np.exp(-np.sum((C[:, None] - C[None]) ** 2, -1) / (2 * sig ** 2)) + 1e-6 * np.eye(len(C))
        Wr = np.linalg.solve(Phi, D)
        Pv = V[head_v]
        disp = np.exp(-np.sum((Pv[:, None] - C[None]) ** 2, -1) / (2 * sig ** 2)) @ Wr
        V[head_v] += disp
        for k in list(LM3):
            Pk = LM3[k][None]
            LM3[k] = LM3[k] + (np.exp(-np.sum((Pk[:, None] - C[None]) ** 2, -1) / (2 * sig ** 2)) @ Wr)[0]
    for i in head_v:
        me.vertices[i].co = Vector(V[i])
    me.update()
    N = np.array([v.normal[:] for v in me.vertices])

# closed eyelids: the base mesh has deep eye sockets (the eyeballs were helpers); pull the socket's inner vertices out
# onto the front of where the eyeball was, so the lids close over it (the front photo has closed eyes)
for sd in ("l", "r"):
    R_e, off = EYE_R[sd]
    c = LM3[f"{sd}_eye"] + off
    near = head_v[np.hypot(V[head_v, 1] - c[1], V[head_v, 2] - c[2]) < 1.3 * R_e]
    for i in near:
        dy, dz = V[i, 1] - c[1], V[i, 2] - c[2]
        x_lid = c[0] + math.sqrt(max(R_e ** 2 - dy * dy - dz * dz, 0.0)) + 0.0012
        if V[i, 0] < x_lid and V[i, 0] > c[0] - 0.03:
            V[i, 0] = x_lid
            me.vertices[i].co = Vector(V[i])
me.update()
N = np.array([v.normal[:] for v in me.vertices])

HS = SPEC.get("hair", {})
eye_z = 0.5 * (LM3["l_eye"][2] + LM3["r_eye"][2])
hc = np.array([LM3["nose"][0] - 0.09, 0.0])                    # head centre (x, y), behind the face


def hairline_xy(x, y):
    """height of the hair's lower edge at (x, y): the forehead is bare for |y| < forehead_half_m in front, the hair
    drops over the temples to side level, and to the nape at the back."""
    front, side, back = eye_z + HS.get("front_above_eyes_m", 0.06), eye_z - HS.get("side_below_eyes_m", 0.05), \
        eye_z - HS.get("back_below_eyes_m", 0.10)
    fh = HS.get("forehead_half_m", 0.045)
    if x >= hc[0]:
        u = min(1.0, max(0.0, (abs(y) - fh) / 0.03)); u = u * u * (3 - 2 * u)
        return (1 - u) * front + u * side
    c = (hc[0] - x) / max(math.hypot(x - hc[0], y - hc[1]), 1e-6)
    w = c ** 1.5
    return w * back + (1 - w) * side


def hairline(theta):        # kept for the bake call sites: theta -> point at 0.09 m
    return hairline_xy(hc[0] + 0.09 * math.cos(theta), hc[1] + 0.09 * math.sin(theta))



# ---------------------------------------------------------------- 3) regions, clothes
J = SPEC.get("jacket", {})
hem = J.get("hem", 0.47) * H
z = V[:, 2]
def sw(prefixes):
    return np.array([str(d).startswith(prefixes) for d in dom])


is_arm = sw(("upperarm", "lowerarm"))
is_hand = np.isin(dom, ["hand_l", "hand_r"]) | sw(("index", "middle", "pinky", "ring", "thumb"))
is_leg = sw(("thigh", "calf"))
is_foot = sw(("foot", "ball"))
is_torso = sw(("spine", "clavicle")) | (dom == "pelvis")
neck_base = LM3["chin"][2] - 0.035
region = np.full(len(V), "skin", dtype=object)
region[(is_torso | is_leg) & (z >= hem)] = "jacket"
region[is_arm] = "jacket"
_nb = LM3["chin"][2] - SPEC.get("jacket", {}).get("neck_below_chin_m", 0.015)
region[np.isin(dom, ["neck_01", "head"]) & (z < _nb) & (V[:, 0] < LM3["chin"][0] - 0.01)] = "jacket"   # fleece up to the jaw
region[(is_torso & (z < hem)) | is_leg] = "pants"
region[is_foot] = "shoes"
region[is_hand] = "skin"
# smooth thickness field
thick = np.where(region == "jacket", J.get("thickness_m", 0.02), 0.0)
thick = np.where(region == "pants", 0.006, thick)
thick = np.where(region == "shoes", 0.01, thick)
nbr = [[] for _ in range(len(V))]
for e in me.edges:
    a, b = e.vertices
    nbr[a].append(b); nbr[b].append(a)
for _ in range(6):
    thick = np.array([0.5 * thick[i] + 0.5 * thick[n].mean() if n else thick[i] for i, n in enumerate(nbr)])
V2 = V + N * thick[:, None]
for i, v in enumerate(me.vertices):
    v.co = Vector(V2[i])
me.update()
# materials per face
MATS = {}


def mat(name, colour=None, rough=0.6, metal=0.0, tex=None):
    m = bpy.data.materials.new(f"{NAME}_{name}"); m.use_nodes = True
    b = m.node_tree.nodes["Principled BSDF"]
    if tex:
        t = m.node_tree.nodes.new("ShaderNodeTexImage"); t.image = bpy.data.images.load(tex)
        m.node_tree.links.new(t.outputs["Color"], b.inputs["Base Color"])
    else:
        b.inputs["Base Color"].default_value = (*srgb2lin(colour), 1)
    b.inputs["Roughness"].default_value = rough; b.inputs["Metallic"].default_value = metal
    MATS[name] = m
    return m


SKIN_TEX = os.path.join(TEX, f"{NAME}_skin.png")
FLEECE_TEX = os.path.join(TEX, f"{NAME}_fleece.png")
HAIR_TEX = os.path.join(TEX, f"{NAME}_hair.png")
rng = np.random.default_rng(7)


def write_image(path, rgb):
    """rgb: sRGB values 0-1 -> a plain 8-bit PNG (IHDR, IDAT, IEND only). Blender 5.2's own PNGs carry eXIf, oFFs and
    cHRM chunks, and Isaac's RTX did not read them: the textured materials came out white (2026-11-26)."""
    import struct
    import zlib
    arr = (np.clip(rgb, 0, 1) * 255 + 0.5).astype(np.uint8)
    h, w, _ = arr.shape
    raw = b"".join(b"\x00" + arr[r].tobytes() for r in range(h))

    def chunk(t, d):
        return struct.pack(">I", len(d)) + t + d + struct.pack(">I", zlib.crc32(t + d) & 0xFFFFFFFF)
    with open(path, "wb") as f:
        f.write(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
                + chunk(b"IDAT", zlib.compress(raw, 6)) + chunk(b"IEND", b""))
    return path


def noise(n, scale, octaves=4):
    acc = np.zeros((n, n)); amp = 1.0; tot = 0.0
    for o in range(octaves):
        g = max(2, int(n / scale * 2 ** o))
        r = rng.random((g, g))
        up = np.kron(r, np.ones((n // g + 1, n // g + 1)))[:n, :n]
        k = max(1, n // g)
        up = np.roll(up, (k // 2, k // 2), (0, 1))
        acc += amp * up; tot += amp; amp *= 0.5
    return acc / tot


# fleece: sherpa curls (blobs) on the jacket colour, one tile = 0.25 m (body UVs are not metric: good enough)
nf = 512
fl = 0.6 * noise(nf, 2, 2) + 0.4 * noise(nf, 1, 1)      # sherpa curls: fine grain, little contrast
base = np.array(COL["jacket"])              # textures are written as sRGB bytes
write_image(FLEECE_TEX, base[None, None, :] * (0.93 + 0.12 * (fl[..., None] - 0.5) * 2))
nh = 512
strands = np.tile(rng.random((1, nh)), (nh, 1))
strands = 0.6 * strands + 0.4 * noise(nh, 4, 2)
write_image(HAIR_TEX, np.array(COL["hair"])[None, None, :] * (0.7 + 0.6 * strands[..., None]))

# ---------------------------------------------------------------- 6) face from the front photo -> skin texture
uv = me.uv_layers.active
TS = 2048
skin_lin = np.array(COL["skin"])            # sRGB, like the photo's bytes (the name is historical)
skin_img = np.ones((TS, TS, 3)) * skin_lin
wsum = np.zeros((TS, TS))
acc = np.zeros((TS, TS, 3))
hairpaint = np.zeros((TS, TS), bool)


def load_photo(path):
    img = bpy.data.images.load(path)
    w, h = img.size
    px = np.empty(w * h * 4, np.float32); img.pixels.foreach_get(px)
    arr = px.reshape(h, w, 4)[::-1, :, :3]          # top-down, sRGB values of the bytes
    return arr


def bake(P, cam, polys, Vp, Np, uvl, TS_, acc_, wsum_, paint=None, w0=0.1):
    """Project photo P through cam = (Rc, M, ctr) onto the texels of polys (Blender polygons of a mesh whose
    positions / normals are Vp / Np and UV layer uvl); weight = how squarely the texel faces the camera."""
    Rc_, M_, ctr_ = cam
    ph_h, ph_w = P.shape[:2]
    view = Rc_.T @ np.array([1.0, 0.0, 0.0])                   # towards the camera, model frame
    for p in polys:
        li = list(p.loop_indices); vi = list(p.vertices)
        for t in range(1, len(li) - 1):
            tri = (0, t, t + 1)
            UV = np.array([uvl.data[li[k]].uv[:] for k in tri]) * (TS_ - 1)
            X = np.array([Vp[vi[k]] for k in tri]); NN = np.array([Np[vi[k]] for k in tri])
            x0, y0 = np.floor(UV.min(0)).astype(int); x1, y1 = np.ceil(UV.max(0)).astype(int)
            gx, gy = np.meshgrid(np.arange(x0, x1 + 1), np.arange(y0, y1 + 1))
            pts = np.c_[gx.ravel() + 0.5, gy.ravel() + 0.5]
            T = np.array([UV[1] - UV[0], UV[2] - UV[0]]).T
            if abs(np.linalg.det(T)) < 1e-12:
                continue
            l12 = np.linalg.solve(T, (pts - UV[0]).T).T
            bc = np.c_[1 - l12.sum(1), l12]
            ok = (bc >= -1e-3).all(1)
            if not ok.any():
                continue
            bc, gxs, gys = bc[ok], gx.ravel()[ok], gy.ravel()[ok]
            XP = bc @ X; NP = bc @ NN
            NP /= np.maximum(np.linalg.norm(NP, axis=1, keepdims=True), 1e-9)
            rows = np.clip(TS_ - 1 - gys, 0, TS_ - 1); cols = np.clip(gxs, 0, TS_ - 1)
            if paint is not None:
                hp = XP[:, 2] > np.array([hairline_xy(x_, y_) for x_, y_ in XP[:, :2]]) + 0.003
                paint[rows[hp], cols[hp]] = True
            w = np.clip((NP @ view - w0) / 0.45, 0, 1)
            QP = (XP - ctr_) @ Rc_.T
            pp = np.c_[QP[:, 1], QP[:, 2], np.ones(len(QP))] @ M_
            u = np.clip(pp[:, 0].astype(int), 0, ph_w - 1); v = np.clip(pp[:, 1].astype(int), 0, ph_h - 1)
            c_ = P[v, u]
            fleece = (c_[:, 0] - c_[:, 2] < 0.08) & (c_.mean(1) > 0.5)   # near-neutral and bright: the fleece, not skin
            w = w * ~fleece
            acc_[rows, cols] += c_ * w[:, None]; wsum_[rows, cols] += w


PHOTO = None
if FRONT:
    PHOTO = load_photo(FRONT.get("file_clean", FRONT["file"]))
    zc = LM3["chin"][2] - 0.012
    head_faces = [p for p in me.polygons if region[p.vertices[0]] == "skin" and min(V[i, 2] for i in p.vertices) > zc]
    bake(PHOTO, CAM, head_faces, V2, N, uv, TS, acc, wsum, paint=hairpaint)
has = wsum > 1e-6
blend = np.clip(wsum, 0, 1)[..., None]
photo = np.where(has[..., None], acc / np.maximum(wsum, 1e-6)[..., None], skin_lin)
skin_img = photo * blend + skin_lin * (1 - blend)
skin_img[hairpaint] = np.array(COL["hair"])
write_image(SKIN_TEX, skin_img)

mat("skin", rough=0.55, tex=SKIN_TEX)
mat("jacket", rough=0.98, tex=FLEECE_TEX)
mat("shirt", COL.get("shirt", (0.05, 0.06, 0.1)), 0.8)
mat("zipper", COL.get("zipper", (0.85, 0.84, 0.8)), 0.4, 0.3)
mat("pants", COL["pants"], 0.85)
mat("shoes", COL["shoes"], 0.6)
mat("hair", rough=0.78, tex=HAIR_TEX)
mat("glasses", COL.get("glasses", (0.75, 0.75, 0.78)), 0.25, 0.6)
me.materials.clear()
order = ["skin", "jacket", "shirt", "zipper", "pants", "shoes"]
for k in order:
    me.materials.append(MATS[k])
chest_front = None
for p in me.polygons:
    vs = list(p.vertices)
    r = max(set(region[vs]), key=list(region[vs]).count)
    c = V[vs].mean(0)
    k = order.index(r)
    if r == "jacket" and c[0] > 0 and abs(c[1]) < 0.006 and c[2] > hem + 0.02 and c[2] < neck_base - 0.02:
        k = order.index("zipper")
    if SPEC.get("jacket", {}).get("shirt_v", False) and r in ("jacket", "skin") and c[0] > 0 and abs(c[1]) < 0.028 - 0.5 * max(0.0, neck_base - c[2]) \
            and neck_base - 0.045 < c[2] < neck_base + 0.005 and dom[vs[0]] in ("neck_01", "spine_03"):
        k = order.index("shirt")                       # the T-shirt in the open collar
    p.material_index = k
    p.use_smooth = True

# ---------------------------------------------------------------- 4) hair shell
th = np.arctan2(V[:, 1] - hc[1], V[:, 0] - hc[0])
hl = np.array([hairline_xy(x_, y_) for x_, y_ in V[:, :2]])
is_head = np.isin(dom, ["head", "neck_01"]) & (V[:, 2] > neck_base)
EDGE = 0.012                                                    # thickness grows over this height above the hairline
hair_v = is_head & (V[:, 2] > hl)
hb = bmesh.new()
vmap = {}
for i in np.flatnonzero(hair_v):
    up = min(1.0, max(0.0, (V[i, 2] - eye_z) / 0.12))
    side = min(1.0, abs(V[i, 1]) / 0.07)
    puff = 1.0 + 0.45 * side * math.exp(-((V[i, 2] - (eye_z + 0.04)) / 0.05) ** 2)     # volume over the temples
    clump = 1.0 + 0.25 * math.sin(41 * th[i] + 3.0 * math.sin(60 * V[i, 2])) * math.sin(23 * V[i, 2] + 2 * th[i])
    t = HS.get("thickness_m", 0.03) * (0.6 + 1.1 * up) * puff * clump      # volume on top, as in the photo
    w = min(1.0, max(0.0, (V[i, 2] - hl[i]) / EDGE)); w = 0.35 + 0.65 * w * w * (3 - 2 * w)
    vmap[i] = hb.verts.new(tuple(V2[i] + N[i] * (0.002 + t * w)))
faces = []
for p in me.polygons:
    if all(v in vmap for v in p.vertices):
        faces.append(hb.faces.new([vmap[v] for v in p.vertices]))
# smooth the jagged lower edge (the head mesh's quads make steps), then hang the ends down and in
for _ in range(12):
    newp = {}
    for v in [v for v in hb.verts if v.is_boundary]:
        nb_ = [e.other_vert(v) for e in v.link_edges if e.is_boundary]
        if len(nb_) == 2:
            newp[v] = 0.5 * v.co + 0.25 * (nb_[0].co + nb_[1].co)
    for v, c in newp.items():
        v.co = c
bnd = [e for e in hb.edges if e.is_boundary]
ext = bmesh.ops.extrude_edge_only(hb, edges=bnd)
for v in [g for g in ext["geom"] if isinstance(g, bmesh.types.BMVert)]:
    fw = 1.0 if (v.co.x > hc[0] + 0.04 and abs(v.co.y) < HS.get("forehead_half_m", 0.045) + 0.02) else 0.0
    ang = math.atan2(v.co.y - hc[1], v.co.x - hc[0])
    ragged = 1.0 + 0.5 * math.sin(37 * ang) * math.sin(11 * ang + 1.3)         # uneven ends
    v.co.z -= HS.get("drop_m", 0.025) * (1 - fw) * ragged        # no fringe hanging on the forehead
    d = Vector((v.co.x - hc[0], v.co.y - hc[1], 0)); d.normalize()
    v.co -= d * 0.012
bmesh.ops.recalc_face_normals(hb, faces=hb.faces[:])
hme = bpy.data.meshes.new(f"{NAME}_hair"); hb.to_mesh(hme); hb.free()
hair = bpy.data.objects.new(f"{NAME}_hair", hme); bpy.context.collection.objects.link(hair)
hme.materials.append(MATS["hair"])
for p in hme.polygons:
    p.use_smooth = True
sol = hair.modifiers.new("solid", "SOLIDIFY"); sol.thickness = 0.004; sol.offset = -1
dg = bpy.context.evaluated_depsgraph_get()
hme2 = bpy.data.meshes.new_from_object(hair.evaluated_get(dg)); hair.modifiers.clear(); hair.data = hme2
# UVs for the hair strands: cylindrical
hl_uv = hme2.uv_layers.new(name="UVMap")
for p in hme2.polygons:
    for li in p.loop_indices:
        co = hme2.vertices[hme2.loops[li].vertex_index].co
        hl_uv.data[li].uv = (math.atan2(co.y, co.x - hc[0]) / (2 * math.pi) * 6, co.z * 8)

# ---------------------------------------------------------------- 5) glasses: from the photo's frame lines when given
GL = SPEC.get("glasses")
gl_obj = None


def tube(bm_, pts, r=0.0011, closed=True, n=6):
    pts = [Vector(tuple(p)) for p in pts]
    m = len(pts)
    rings = []
    for i, p in enumerate(pts):
        a_ = pts[(i + 1) % m] if closed or i + 1 < m else pts[i]
        b_ = pts[i - 1] if closed or i > 0 else pts[i]
        t = (a_ - b_).normalized()
        u = t.orthogonal().normalized(); w_ = t.cross(u)
        rings.append([bm_.verts.new(p + r * (math.cos(2 * math.pi * k / n) * u + math.sin(2 * math.pi * k / n) * w_)) for k in range(n)])
    for i in range(m if closed else m - 1):
        A_, B_ = rings[i], rings[(i + 1) % m]
        for k in range(n):
            bm_.faces.new((A_[k], A_[(k + 1) % n], B_[(k + 1) % n], B_[k]))


GPX = FRONT.get("glasses_px") if FRONT else None
if GL and GPX:
    # photo px -> model (y, z): the similarity taking the photo's eye centres to the model's (the frame is placed
    # relative to the eyes as in the photo), x = in front of the eyes
    pe_l, pe_r = np.array(FRONT["landmarks_px"]["l_eye"], float), np.array(FRONT["landmarks_px"]["r_eye"], float)
    me_l, me_r = LM3["l_eye"][1:], LM3["r_eye"][1:]
    pv, mv = pe_l - pe_r, me_l - me_r
    scl = np.linalg.norm(mv) / np.linalg.norm(pv)
    ang = math.atan2(mv[1], mv[0]) - math.atan2(-pv[1], pv[0])
    Rs = np.array([[math.cos(ang), -math.sin(ang)], [math.sin(ang), math.cos(ang)]])
    xg = 0.5 * (LM3["l_eye"][0] + LM3["r_eye"][0]) + GL.get("ahead_of_eyes_m", 0.022)

    def to3d(px):
        d_ = np.array(px, float) - 0.5 * (pe_l + pe_r)
        yz = 0.5 * (me_l + me_r) + scl * (Rs @ np.array([d_[0], -d_[1]]))
        return np.array([xg, yz[0], yz[1]])

    def densify(pl, closed, step=6.0):
        pts = [np.array(p, float) for p in pl] + ([np.array(pl[0], float)] if closed else [])
        out = []
        for p0, p1 in zip(pts[:-1], pts[1:]):
            n_ = max(1, int(np.linalg.norm(p1 - p0) / step))
            out += [p0 + (p1 - p0) * k / n_ for k in range(n_)]
        if not closed:
            out.append(pts[-1])
        return out

    gb = bmesh.new()
    for nm, pl in GPX.items():
        if nm.endswith("temple"):
            continue
        closed = nm.endswith("rim")
        tube(gb, [to3d(p) for p in densify(pl, closed)], closed=closed)
    for nm in ("r_temple", "l_temple"):
        if nm in GPX:
            h = to3d(GPX[nm][0]); sg = 1.0 if h[1] > 0 else -1.0
            tube(gb, [h, (hc[0] + 0.03, h[1] + sg * 0.008, h[2] - 0.002), (hc[0] - 0.01, h[1] + sg * 0.004, h[2] - 0.012),
                      (hc[0] - 0.035, h[1], h[2] - 0.035)], closed=False)
    gme = bpy.data.meshes.new(f"{NAME}_glasses"); gb.to_mesh(gme); gb.free()
    gl_obj = bpy.data.objects.new(f"{NAME}_glasses", gme); bpy.context.collection.objects.link(gl_obj)
    gme.materials.append(MATS["glasses"])

# ---------------------------------------------------------------- 5b) eyeballs (the helper eyes were removed with the
# helpers): spheres where they were, with the photo projected (closed eyes in the photo -> closed eyelids)
eye_objs = []
for sd in (("l", "r") if SPEC.get("eyeballs", False) else ()):
    r_, off = EYE_R[sd]
    c = LM3[f"{sd}_eye"] + off
    eb = bmesh.new(); eb.loops.layers.uv.new("UVMap")
    bmesh.ops.create_uvsphere(eb, u_segments=32, v_segments=20, radius=r_, calc_uvs=True)
    bmesh.ops.translate(eb, verts=eb.verts[:], vec=Vector(tuple(c)))
    em = bpy.data.meshes.new(f"{NAME}_eye_{sd}"); eb.to_mesh(em); eb.free()
    eo = bpy.data.objects.new(f"{NAME}_eye_{sd}", em); bpy.context.collection.objects.link(eo)
    for p in em.polygons:
        p.use_smooth = True
    TSe = 256
    acc_e = np.zeros((TSe, TSe, 3)); ws_e = np.zeros((TSe, TSe))
    if PHOTO is not None:
        Ve = np.array([v.co[:] for v in em.vertices]); Ne = (Ve - c) / r_
        bake(PHOTO, CAM, list(em.polygons), Ve, Ne, em.uv_layers["UVMap"], TSe, acc_e, ws_e, w0=-0.2)
    base_e = np.array(COL["skin"])
    img_e = np.where((ws_e > 1e-6)[..., None], acc_e / np.maximum(ws_e, 1e-6)[..., None], base_e)
    img_e = img_e * np.clip(ws_e, 0, 1)[..., None] + base_e * (1 - np.clip(ws_e, 0, 1)[..., None])
    path_e = os.path.join(TEX, f"{NAME}_eye_{sd}.png"); write_image(path_e, img_e)
    em.materials.append(mat(f"eye_{sd}", rough=0.5, tex=path_e))
    eye_objs.append(eo)

# ---------------------------------------------------------------- weights for the extra parts, parent to the rig
for ob, bone in [(hair, "head"), (gl_obj, "head")] + [(e, "head") for e in eye_objs]:
    if ob is None:
        continue
    g = ob.vertex_groups.new(name=bone)
    g.add(list(range(len(ob.data.vertices))), 1.0, "REPLACE")
    ob.parent = arm
    md = ob.modifiers.new("Armature", "ARMATURE"); md.object = arm
body.parent = arm
if not any(m.type == "ARMATURE" for m in body.modifiers):
    md = body.modifiers.new("Armature", "ARMATURE"); md.object = arm
for m in body.modifiers:
    if m.type == "ARMATURE":
        m.object = arm
arm.name = f"{NAME}_rig"; body.name = f"{NAME}_body"
# drop the "Root" bone's helper groups that are not bones (keeps the USD binding small)
for g in list(body.vertex_groups):
    if g.name not in bones:
        body.vertex_groups.remove(g)
out_usd = os.path.join(OUT, f"{NAME}.usda")
bpy.ops.wm.usd_export(filepath=out_usd, selected_objects_only=False, export_materials=True, generate_preview_surface=True,
                      generate_materialx_network=False, convert_orientation=False, convert_scene_units="METERS",
                      export_armatures=True, export_animation=False, root_prim_path=f"/{NAME}", export_normals=True,
                      export_uvmaps=True, relative_paths=True, export_textures_mode="KEEP")

# ---------------------------------------------------------------- 7) SkelAnimation + metadata
from pxr import Gf, Usd, UsdGeom, UsdSkel  # noqa: E402

stg = Usd.Stage.Open(out_usd)
skel = next(UsdSkel.Skeleton(p) for p in stg.Traverse() if p.IsA(UsdSkel.Skeleton))
joints = list(skel.GetJointsAttr().Get())
rest = skel.GetRestTransformsAttr().Get()
anim = UsdSkel.Animation.Define(stg, skel.GetPath().GetParentPath().AppendChild("walk"))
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
from pxr import Sdf, UsdLux  # noqa: E402

for p in list(stg.Traverse()):
    if p.IsA(UsdGeom.Mesh):
        UsdGeom.Mesh(p).CreateDoubleSidedAttr(True)
    # texture paths anchored to this file ("textures/x.png" is a search path: Isaac did not find it, the textured
    # materials came out white, 2026-11-26)
    a_ = p.GetAttribute("inputs:file")
    if a_ and a_.Get() is not None:
        ap = a_.Get().path
        if ap and not ap.startswith(("./", "../", "/")):
            a_.Set(Sdf.AssetPath("./" + ap))
    if p.HasAPI(UsdLux.LightAPI) or p.GetTypeName().endswith("Light"):     # the Blender world's light: not ours
        stg.RemovePrim(p.GetPath())
UsdGeom.SetStageUpAxis(stg, UsdGeom.Tokens.z); UsdGeom.SetStageMetersPerUnit(stg, 1.0)
stg.SetDefaultPrim(stg.GetPrimAtPath(f"/{NAME}"))
bh = {b.name: (np.array(b.head_local[:]), np.array(b.tail_local[:])) for b in arm.data.bones}
SEM = {"pelvis": "pelvis", "spine": "spine_01", "chest": "spine_03", "neck": "neck_01", "head": "head"}
for s_, x in (("l", "l"), ("r", "r")):
    SEM.update({f"{s_}_shoulder": f"upperarm_{x}", f"{s_}_elbow": f"lowerarm_{x}", f"{s_}_wrist": f"hand_{x}",
                f"{s_}_hip": f"thigh_{x}", f"{s_}_knee": f"calf_{x}", f"{s_}_ankle": f"foot_{x}"})
PAR = {"pelvis": None, "spine": "pelvis", "chest": "spine", "neck": "chest", "head": "neck"}
for s_ in ("l", "r"):
    PAR.update({f"{s_}_shoulder": "chest", f"{s_}_elbow": f"{s_}_shoulder", f"{s_}_wrist": f"{s_}_elbow",
                f"{s_}_hand": f"{s_}_wrist", f"{s_}_hip": "pelvis", f"{s_}_knee": f"{s_}_hip", f"{s_}_ankle": f"{s_}_knee",
                f"{s_}_toe": f"{s_}_ankle", f"{s_}_heel": f"{s_}_ankle"})
PAR["head_top"] = "head"
REST = {k: bh[b][0] for k, b in SEM.items()}
REST["head_top"] = np.array([bh["head"][0][0], 0.0, H])
for s_, x in (("l", "l"), ("r", "r")):
    REST[f"{s_}_hand"] = bh[f"middle_03_{x}"][1] if f"middle_03_{x}" in bh else bh[f"hand_{x}"][1]
    REST[f"{s_}_toe"] = bh[f"ball_{x}"][1] * np.array([1, 1, 0]) + np.array([0, 0, 0.02])
    a_ = bh[f"foot_{x}"][0]
    REST[f"{s_}_heel"] = np.array([a_[0] - 0.05, a_[1], 0.02])
order_sem = list(PAR)
order_sem.sort(key=lambda k: (0 if PAR[k] is None else 1 + order_sem.index(PAR[k]) if PAR[k] in order_sem else 99))
# topological order
topo, seen = [], set()
while len(topo) < len(PAR):
    for k in PAR:
        if k not in seen and (PAR[k] is None or PAR[k] in seen):
            topo.append(k); seen.add(k)
inv = {}
for jt in joints:
    leaf = jt.split("/")[-1]
    inv[leaf] = next((k for k, b in SEM.items() if b == leaf), None)
# arms: the rig's A pose -> how far to bring the upper arm down (rotation about x) to hang at 8 deg
ua = REST["l_elbow"] - REST["l_shoulder"]
abd = math.degrees(math.atan2(abs(ua[1]), -ua[2]))
caps = {}
RAD = {"pelvis-spine": 0.17, "spine-chest": 0.17, "chest-neck": 0.17, "neck-head": 0.07, "head-head_top": 0.1}
for s_ in ("l", "r"):
    RAD.update({f"{s_}_shoulder-{s_}_elbow": 0.065, f"{s_}_elbow-{s_}_wrist": 0.055, f"{s_}_wrist-{s_}_hand": 0.045,
                f"{s_}_hip-{s_}_knee": 0.095, f"{s_}_knee-{s_}_ankle": 0.065, f"{s_}_ankle-{s_}_toe": 0.05})
for k, p_ in PAR.items():
    key = f"{p_}-{k}"
    if p_ and key in RAD:
        caps[key] = [p_, k, RAD[key]]
stg.GetRootLayer().customLayerData = {
    "licence": "made with MPFB2 (MakeHuman base mesh, targets and rig: CC0); own work otherwise",
    "height_m": H,
    "joints": json.dumps({k: {"parent": PAR[k], "rest": [round(float(c), 5) for c in REST[k]]} for k in topo}),
    "joint_map": json.dumps(inv), "capsules": json.dumps(caps), "arm_down_deg": round(abd - 8.0, 2),
    "skeleton": str(skel.GetPath()), "animation": str(anim.GetPath()), "bones": json.dumps(list(SEM))}
stg.GetRootLayer().Save()
print(f"[mpfb] wrote {out_usd}: {len(me.vertices)} body vertices, hair {len(hair.data.vertices)}, arm abduction {abd:.1f} deg")

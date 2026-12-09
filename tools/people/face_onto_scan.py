"""Blender: bake a high-resolution front face photo onto a rigged scan avatar's base-colour texture (rig_scan_avatar.py).

    $BL -b --factory-startup -P tools/people/face_onto_scan.py -- <avatar.usda> <face.json>

face.json: {"photo": <file>, "texture": "textures/<name>_0.png" (relative to the avatar),
            "landmarks_px": {"l_eye", "r_eye", "nose", "mouth_l", "mouth_r": [x, y] in the photo (l_ = person's left)},
            "landmarks_yz": {same keys: [y, z] on the avatar's front, metres; read off an orthographic front render},
            "face_ellipse_px": [cx, cy, ax, ay], "feather_px": 40,
            "glasses": {"colour_srgb": [..], "half_width_m", "half_height_m", "dark"} or absent}
With "glasses": the photo should be the glasses-free one (prep_face_photo.py); the scan's own frame (dark texels in the
eye band) is painted the frame colour and gets no photo, so the frame is drawn once, on the scan's 3-D frame.
1. Landmarks in 3-D: rays from the front (+x) at (y, z) onto the mesh (BVH).
2. Camera: pitch / yaw grid + 2-D affine from the rotated (y, z) to the photo pixels (as build_mpfb_avatar.py); the
   residual is printed.
3. Every texel of the faces in front of the head (z above the chin - 4 cm, facing +x) is projected into the photo; it
   takes the photo's colour with weight = facing (normal . view, 0.35 -> 0.75) x the face ellipse (feathered). The
   photo is first brought to the scan's colour: per-channel gain = median scan / median photo over the texels of the
   ellipse's outer ring (no seam). The texture is rewritten in place as a plain PNG (Isaac RTX reads these).
"""
import json
import math
import os
import struct
import sys
import zlib

import bpy
import numpy as np
from mathutils import Vector
from mathutils.bvhtree import BVHTree

argv = sys.argv[sys.argv.index("--") + 1:]
USD, CFG = os.path.abspath(argv[0]), json.load(open(argv[1]))
D = os.path.dirname(USD)


def write_png(path, rgb):
    arr = (np.clip(rgb, 0, 1) * 255 + 0.5).astype(np.uint8)
    h, w, _ = arr.shape
    raw = b"".join(b"\x00" + arr[r].tobytes() for r in range(h))

    def chunk(t, d):
        return struct.pack(">I", len(d)) + t + d + struct.pack(">I", zlib.crc32(t + d) & 0xFFFFFFFF)
    with open(path, "wb") as f:
        f.write(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
                + chunk(b"IDAT", zlib.compress(raw, 6)) + chunk(b"IEND", b""))


def load(path):
    img = bpy.data.images.load(path)
    w, h = img.size
    px = np.empty(w * h * 4, np.float32); img.pixels.foreach_get(px)
    return px.reshape(h, w, 4)[::-1, :, :3].copy()          # top-down, sRGB values of the bytes


bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.wm.usd_import(filepath=USD)
body = max((o for o in bpy.data.objects if o.type == "MESH"), key=lambda o: len(o.data.vertices))
dg = bpy.context.evaluated_depsgraph_get()
ev = body.evaluated_get(dg)
me = ev.to_mesh()
Mw = body.matrix_world
V = np.array([(Mw @ v.co)[:] for v in me.vertices])
N = np.array([(Mw.to_3x3() @ v.normal).normalized()[:] for v in me.vertices])
bvh = BVHTree.FromPolygons([tuple(v) for v in V], [tuple(p.vertices) for p in me.polygons])
LM3 = {}
for k, (y, z) in CFG["landmarks_yz"].items():
    hit, *_ = bvh.ray_cast(Vector((2.0, y, z)), Vector((-1.0, 0.0, 0.0)))
    LM3[k] = np.array(hit[:]) if hit is not None else np.array([V[:, 0].max(), y, z])
keys = [k for k in CFG["landmarks_px"] if k in LM3]
B2 = np.array([CFG["landmarks_px"][k] for k in keys], float)
L3 = np.array([LM3[k] for k in keys]); ctr = L3.mean(0)
best = None
for pitch in np.radians(np.arange(-40, 41, 1.0)):
    for yaw in np.radians(np.arange(-30, 31, 1.0)):
        Rz = np.array([[math.cos(yaw), -math.sin(yaw), 0], [math.sin(yaw), math.cos(yaw), 0], [0, 0, 1]])
        Ry = np.array([[math.cos(pitch), 0, math.sin(pitch)], [0, 1, 0], [-math.sin(pitch), 0, math.cos(pitch)]])
        Rc = Ry @ Rz
        Q = (L3 - ctr) @ Rc.T
        A3 = np.c_[Q[:, 1], Q[:, 2], np.ones(len(Q))]
        M, *_ = np.linalg.lstsq(A3, B2, rcond=None)
        err = float(np.sqrt(((A3 @ M - B2) ** 2).sum(1)).mean())
        if best is None or err < best[0]:
            best = (err, pitch, yaw, Rc, M)
err, pitch, yaw, Rc, M = best
print(f"[face] camera pitch {math.degrees(pitch):.0f} yaw {math.degrees(yaw):.0f}, mean residual {err:.1f} px")
view = Rc.T @ np.array([1.0, 0.0, 0.0])
P = load(CFG["photo"]); ph, pw = P.shape[:2]
tex_path = os.path.join(D, CFG["texture"])
T = load(tex_path); TS = T.shape[0]
cx, cy, ax_, ay_ = CFG["face_ellipse_px"]; fe = CFG.get("feather_px", 40)
z_lo = LM3["mouth_l"][2] - 0.10
uv = me.uv_layers.active
acc = np.zeros_like(T); wsum = np.zeros(T.shape[:2]); ring_s, ring_p = [], []
GL = CFG.get("glasses")
frame = np.zeros(T.shape[:2], bool)
for p in me.polygons:
    vi = list(p.vertices)
    if V[vi, 2].min() < z_lo or N[vi] @ view is None or (N[vi] @ view).max() < 0.3:
        continue
    li = list(p.loop_indices)
    for t in range(1, len(li) - 1):
        tri = (0, t, t + 1)
        U = np.array([uv.data[li[k]].uv[:] for k in tri]) * (TS - 1)
        X = V[[vi[k] for k in tri]]; NN = N[[vi[k] for k in tri]]
        x0, y0 = np.floor(U.min(0)).astype(int); x1, y1 = np.ceil(U.max(0)).astype(int)
        gx, gy = np.meshgrid(np.arange(x0, x1 + 1), np.arange(y0, y1 + 1))
        pts = np.c_[gx.ravel() + 0.5, gy.ravel() + 0.5]
        Tm = np.array([U[1] - U[0], U[2] - U[0]]).T
        if abs(np.linalg.det(Tm)) < 1e-12:
            continue
        l12 = np.linalg.solve(Tm, (pts - U[0]).T).T
        bc = np.c_[1 - l12.sum(1), l12]
        ok = (bc >= -1e-3).all(1)
        if not ok.any():
            continue
        bc = bc[ok]; XP = bc @ X; NP = bc @ NN
        NP /= np.maximum(np.linalg.norm(NP, axis=1, keepdims=True), 1e-9)
        QP = (XP - ctr) @ Rc.T
        pp = np.c_[QP[:, 1], QP[:, 2], np.ones(len(QP))] @ M
        r = np.sqrt(((pp[:, 0] - cx) / ax_) ** 2 + ((pp[:, 1] - cy) / ay_) ** 2)
        we = np.clip((1.0 - r) * min(ax_, ay_) / fe, 0, 1)
        wf = np.clip((NP @ view - 0.35) / 0.4, 0, 1)
        w = we * wf
        rows = np.clip(TS - 1 - gy.ravel()[ok], 0, TS - 1); cols = np.clip(gx.ravel()[ok], 0, TS - 1)
        if GL is not None:
            # the scan's own glasses frame (dark in its texture, in the eye band): silver metal, no photo on it
            ez = 0.5 * (LM3["l_eye"][2] + LM3["r_eye"][2])
            band = (np.abs(XP[:, 2] - (ez - 0.004)) < GL.get("half_height_m", 0.028)) & (np.abs(XP[:, 1]) < GL.get("half_width_m", 0.085))
            dark = T[rows, cols].mean(1) < GL.get("dark", 0.28)
            fr = band & dark
            frame[rows[fr], cols[fr]] = True
            w = w * ~fr
        u = np.clip(pp[:, 0].astype(int), 0, pw - 1); v = np.clip(pp[:, 1].astype(int), 0, ph - 1)
        c = P[v, u]
        ring = (r > 0.85) & (r < 1.0) & (wf > 0.5)
        if ring.any():
            ring_s.append(T[rows[ring], cols[ring]]); ring_p.append(c[ring])
        acc[rows, cols] += c * w[:, None]; wsum[rows, cols] += w
gain = np.median(np.vstack(ring_s), 0) / np.maximum(np.median(np.vstack(ring_p), 0), 1e-3)
gain = np.clip(gain, 0.6, 1.6)
print("[face] colour gain photo -> scan", np.round(gain, 3), "texels", int((wsum > 0).sum()))
has = wsum > 1e-6
photo = np.where(has[..., None], acc / np.maximum(wsum, 1e-6)[..., None], 0) * gain
a = np.clip(wsum, 0, 1)[..., None]
out = photo * a + T * (1 - a)
if GL is not None:
    def majority(m, it=2):          # 3x3 majority filter: no speckles, holes in the frame closed
        for _ in range(it):
            c = sum(np.roll(np.roll(m, dy, 0), dx, 1).astype(int) for dy in (-1, 0, 1) for dx in (-1, 0, 1))
            m = c >= 5
        return m
    frame = majority(frame)
    out[frame] = np.array(GL.get("colour_srgb", [0.55, 0.55, 0.57]))
    print("[face] glasses frame texels", int(frame.sum()))
write_png(tex_path, out)
print("[face] wrote", tex_path)

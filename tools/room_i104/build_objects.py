"""Blender: the objects of room I104 (objects.json of sim2real scripts/room/room_objects_fit.py) -> one USD per object.

    $BL -b --factory-startup -P tools/room_i104/build_objects.py -- <objects.json> <out_dir> [--only name,name] [--ducts]

Writes <out>/objects/<name>/<name>.usda (and, with --ducts, <out>/objects/ducts/ducts.usda: the ducts lying on the floor
on 2026-11-26; not in the default room, the user lays tracks as wanted) with
textures in <out>/objects/textures/. Each asset: default prim /<name> with
  /<name>/visual     meshes per material (UsdPreviewSurface; materials under visual/_materials so the subtree stands alone)
  /<name>/collision  one static triangle mesh (purpose guide, CollisionAPI, approximation none), no material
in the object's frame: origin on the floor at the footprint centre, x along size[0]; build_room.py places it (translate
centre, rotateZ yaw) and references visual and collision separately. The ducts asset is in room coordinates.
Models by kind (sizes from the lidar fit; looks from the bag's frames, simplified; chairs, monitors' cables, small items
not modelled):
  desk_block  rows of desks (top at desk_top_z, 3 cm laminate, black legs, modesty panel at the back, one monitor each);
              rows = round(short side / 0.8), desks ~1.4 m along the long side, back to back towards the middle
  cabinet     grey steel body, doors (0.9 m leaves) 1 cm proud on the front side, handles, dark plinth
  unit        white closed block with a dark band and a front panel (a machine or enclosure not identified)
  shelf       open steel rack: posts every <= 1 m, galvanised boards at the fitted levels, cardboard boxes on them
  partition   fabric panel 4 cm with an aluminium edge
  boxes       cardboard pile from the fitted 0.25 m height grid; clutter (unidentified: chairs, carts, stacks): the
              occupied cells of the grid at one height (p75 of the cells), dark neutral grey
  duct_roll   upright coiled aluminium duct: hollow cylinder (wall 6 cm), ribbed texture
  ducts       the flexible aluminium ducts on the floor: tubes along the fitted polylines (Chaikin-smoothed), diameter
              from the fit, centre at z = d / 2, 16 ribs per 0.5 m; collision = capsules every 0.3 m along it (as sim's
              duct worlds; the triangle tube let the car bounce off and climb it)
"""
import json
import math
import os
import shutil
import sys

import bpy
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
argv = sys.argv[sys.argv.index("--") + 1:]
OBJ_JSON, OUT = os.path.abspath(argv[0]), os.path.abspath(argv[1])
ONLY = set(argv[argv.index("--only") + 1].split(",")) if "--only" in argv else None
D = json.load(open(OBJ_JSON))
TEXDIR = os.path.join(OUT, "objects", "textures")
os.makedirs(TEXDIR, exist_ok=True)
for f in ("duct_alu_albedo.png", "duct_alu_rough.png", "cardboard_albedo.png"):
    shutil.copyfile(os.path.join(HERE, "textures", f), os.path.join(TEXDIR, f))

MATS = {  # name: (colour, roughness, metallic) or (texture, rough texture or const, metallic)
    "laminate": ((0.80, 0.79, 0.76), 0.5, 0.0), "desk_frame": ((0.04, 0.04, 0.045), 0.45, 0.5),
    "monitor": ((0.015, 0.015, 0.018), 0.3, 0.0), "steel_grey": ((0.70, 0.71, 0.69), 0.45, 0.3),
    "handle": ((0.08, 0.08, 0.09), 0.4, 0.5), "plinth": ((0.12, 0.12, 0.13), 0.7, 0.0),
    "unit_white": ((0.86, 0.86, 0.84), 0.4, 0.0), "unit_dark": ((0.10, 0.10, 0.11), 0.5, 0.0),
    "rack_steel": ((0.20, 0.28, 0.42), 0.45, 0.4), "board_galv": ((0.62, 0.63, 0.64), 0.5, 0.5),
    "fabric": ((0.40, 0.42, 0.46), 0.95, 0.0), "alu_edge": ((0.72, 0.73, 0.75), 0.35, 0.6),
    "clutter": ((0.30, 0.32, 0.36), 0.7, 0.0),
    "cardboard": ("cardboard_albedo.png", 0.85, 0.0), "duct_alu": ("duct_alu_albedo.png", "duct_alu_rough.png", 0.35),   # metallic 0.7+ reads black in RTX without a sky
}
TEX_TILE = {"cardboard": 0.5, "duct_alu": None}


class Acc:
    """Triangles/quads per material (visual) and for the collision mesh, with uv per corner."""

    def __init__(self):
        self.vis = {}; self.col = ([], [])

    def add(self, mat, verts, faces, uvs=None, col=True):
        V, F, U = self.vis.setdefault(mat, ([], [], []))
        o = len(V); V.extend(verts); F.extend([tuple(i + o for i in f) for f in faces])
        U.extend(uvs if uvs is not None else [None] * len(faces))
        if col:
            o = len(self.col[0]); self.col[0].extend(verts); self.col[1].extend([tuple(i + o for i in f) for f in faces])

    def box(self, mat, x0, x1, y0, y1, z0, z1, col=True, tile=None):
        if x1 - x0 < 1e-4 or y1 - y0 < 1e-4 or z1 - z0 < 1e-4:
            return
        v = [(x, y, z) for x in (x0, x1) for y in (y0, y1) for z in (z0, z1)]
        f = [(0, 2, 3, 1), (4, 5, 7, 6), (0, 1, 5, 4), (2, 6, 7, 3), (0, 4, 6, 2), (1, 3, 7, 5)]
        uvs = None
        if tile:
            uvs = []
            for face in f:
                P = np.array([v[i] for i in face]); ext = P.max(0) - P.min(0); ax = np.argsort(-ext)[:2]
                uvs.append([(p[ax[0]] / tile, p[ax[1]] / tile) for p in P])
        self.add(mat, v, f, uvs, col)

    def cylinder(self, mat, cx, cy, r_out, r_in, z0, z1, n=32, col=True, ribs_per_m=None):
        V, F, U = [], [], []
        for k in range(n + 1):
            a = 2 * math.pi * k / n
            for r in (r_out, r_in):
                for z in (z0, z1):
                    V.append((cx + r * math.cos(a), cy + r * math.sin(a), z))
        for k in range(n):
            b, c = 4 * k, 4 * (k + 1)
            s0, s1 = k / n, (k + 1) / n
            ru = (lambda z: z * ribs_per_m / 32) if ribs_per_m else (lambda z: z)
            F += [(b, c, c + 1, b + 1)]; U.append([(ru(z0), s0), (ru(z0), s1), (ru(z1), s1), (ru(z1), s0)])
            if r_in > 0:
                F += [(b + 2, b + 3, c + 3, c + 2)]; U.append([(ru(z0), s0), (ru(z1), s0), (ru(z1), s1), (ru(z0), s1)])
                F += [(b + 1, c + 1, c + 3, b + 3)]; U.append([(0, 0)] * 4)
                F += [(b, b + 2, c + 2, c)]; U.append([(0, 0)] * 4)
        if r_in <= 0:   # closed caps
            ct, cb = len(V), len(V) + 1
            V += [(cx, cy, z1), (cx, cy, z0)]
            for k in range(n):
                F += [(4 * k + 1, 4 * (k + 1) + 1, ct)]; U.append([(0, 0)] * 3)
                F += [(4 * (k + 1), 4 * k, cb)]; U.append([(0, 0)] * 3)
        self.add(mat, V, F, U, col)


def chaikin(P, it=2):
    P = np.asarray(P, float)
    closed = len(P) > 3 and np.linalg.norm(P[0] - P[-1]) < 1e-6
    for _ in range(it):
        Q = [P[0]] if not closed else []
        for a, b in zip(P[:-1], P[1:]):
            Q += [0.75 * a + 0.25 * b, 0.25 * a + 0.75 * b]
        if not closed:
            Q.append(P[-1])
        else:
            Q.append(Q[0])
        P = np.array(Q)
    return P


def resample(P, step):
    s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))]
    t = np.arange(0, s[-1], step)
    t = np.r_[t, s[-1]] if s[-1] - t[-1] > 1e-6 else t
    return np.c_[np.interp(t, s, P[:, 0]), np.interp(t, s, P[:, 1])], t


def tube(acc, pts2d, d, n=12, rib_tile=0.5):
    r = d / 2
    P, s = resample(chaikin(pts2d), 0.05)
    if len(P) < 2:
        return
    T = np.gradient(P, axis=0); T /= np.linalg.norm(T, axis=1, keepdims=True) + 1e-12
    N = np.c_[-T[:, 1], T[:, 0]]
    V, F, U = [], [], []
    for i, (p, nn) in enumerate(zip(P, N)):
        for k in range(n + 1):
            a = 2 * math.pi * k / n
            V.append((p[0] + r * math.cos(a) * nn[0], p[1] + r * math.cos(a) * nn[1], r + r * math.sin(a)))
    m = n + 1
    for i in range(len(P) - 1):
        for k in range(n):
            a, b = i * m + k, (i + 1) * m + k
            F.append((a, b, b + 1, a + 1))
            U.append([(s[i] / rib_tile, k / n), (s[i + 1] / rib_tile, k / n), (s[i + 1] / rib_tile, (k + 1) / n), (s[i] / rib_tile, (k + 1) / n)])
    for i, sign in ((0, -1), (len(P) - 1, 1)):   # end caps
        c = len(V); V.append((P[i][0], P[i][1], r))
        for k in range(n):
            a, b = i * m + k, i * m + k + 1
            F.append((a, b, c) if sign > 0 else (b, a, c)); U.append([(0, 0)] * 3)
    acc.add("duct_alu", V, F, U, col=False)


def capsules(pts2d, d, seg=0.3):
    """Collision of a duct as sim's duct worlds (unicorn_sim/worlds/duct/geometry.py capsule_chain): capsules along the
    smoothed centre line every ~0.3 m, axis X turned by yaw, centre at z = d / 2. A triangle tube made the car bounce
    off and climb it (2026-11-26)."""
    P, _ = resample(chaikin(pts2d), seg)
    out = []
    for p, q in zip(P[:-1], P[1:]):
        L = float(np.hypot(*(q - p)))
        if L > 1e-6:
            out.append(((p[0] + q[0]) / 2, (p[1] + q[1]) / 2, d / 2, math.degrees(math.atan2(q[1] - p[1], q[0] - p[0])), L))
    return out


CAPS = {}   # asset name -> capsules (added in export)


# --- models by kind (object frame: x along size[0], y along size[1], origin at the footprint centre on the floor)
def m_desk_block(acc, o):
    L, W, H = o["size"]; top = o.get("desk_top_z", 0.73)
    along_x = L >= W
    lng, sht = (L, W) if along_x else (W, L)
    rows = max(1, int(round(sht / 0.8))); depth = sht / rows
    n = max(1, int(round(lng / 1.4))); dl = lng / n
    mon_top = min(H, top + 0.5)

    def B(mat, a0, a1, b0, b1, z0, z1, col=True):   # (along, across) -> (x, y)
        if along_x:
            acc.box(mat, a0, a1, b0, b1, z0, z1, col)
        else:
            acc.box(mat, b0, b1, a0, a1, z0, z1, col)
    for r in range(rows):
        b0 = -sht / 2 + r * depth; b1 = b0 + depth
        back_hi = (b1 + b0) / 2 < 0      # rows south/west of the middle face away from it: back edge towards the middle
        bk = b1 if back_hi else b0
        sgn = -1 if back_hi else 1       # from the back edge into the desk
        for i in range(n):
            a0 = -lng / 2 + i * dl; a1 = a0 + dl
            B("laminate", a0 + 0.005, a1 - 0.005, b0 + 0.005, b1 - 0.005, top - 0.03, top)
            for aa in (a0 + 0.03, a1 - 0.07):
                for bb in (b0 + 0.03, b1 - 0.07):
                    B("desk_frame", aa, aa + 0.04, bb, bb + 0.04, 0.0, top - 0.03)
            pb = sorted((bk + sgn * 0.03, bk + sgn * 0.05))
            B("desk_frame", a0 + 0.07, a1 - 0.07, pb[0], pb[1], top - 0.45, top - 0.05)
            if mon_top > top + 0.2:
                mb = sorted((bk + sgn * 0.12, bk + sgn * 0.15)); mc = (a0 + a1) / 2
                B("monitor", mc - 0.30, mc + 0.30, mb[0], mb[1], mon_top - 0.36, mon_top, col=False)
                sb = sorted((bk + sgn * 0.15, bk + sgn * 0.18))
                B("monitor", mc - 0.03, mc + 0.03, sb[0], sb[1], top, mon_top - 0.30, col=False)
                fb = sorted((bk + sgn * 0.10, bk + sgn * 0.28))
                B("monitor", mc - 0.12, mc + 0.12, fb[0], fb[1], top, top + 0.015, col=False)


def front_frame(o):
    """(sign, axis) of the front side, axis 0 = x."""
    f = o.get("front", "-x")
    return (1 if f[0] == "+" else -1), (0 if f[1] == "x" else 1)


def m_cabinet(acc, o):
    L, W, H = o["size"]; sg, ax = front_frame(o)
    acc.box("plinth", -L / 2 + 0.03, L / 2 - 0.03, -W / 2 + 0.03, W / 2 - 0.03, 0.0, 0.08)
    acc.box("steel_grey", -L / 2, L / 2, -W / 2, W / 2, 0.08, H)
    flen = W if ax == 0 else L
    n = max(1, int(round(flen / 0.9))); dl = flen / n
    face = (L / 2 if ax == 0 else W / 2) * sg
    for i in range(n):
        a0 = -flen / 2 + i * dl
        for j, (l0, l1) in enumerate(((a0 + 0.004, a0 + dl / 2 - 0.002), (a0 + dl / 2 + 0.002, a0 + dl - 0.004))):
            z0, z1 = 0.10, H - 0.02
            d0, d1 = sorted((face, face + sg * 0.01))
            if ax == 0:
                acc.box("steel_grey", d0, d1, l0, l1, z0, z1, col=False)
            else:
                acc.box("steel_grey", l0, l1, d0, d1, z0, z1, col=False)
            hz = min(1.05, 0.55 * H); hp = l1 - 0.05 if j == 0 else l0 + 0.03
            h0, h1 = sorted((face + sg * 0.01, face + sg * 0.035))
            if ax == 0:
                acc.box("handle", h0, h1, hp, hp + 0.02, hz - 0.12, hz + 0.12, col=False)
            else:
                acc.box("handle", hp, hp + 0.02, h0, h1, hz - 0.12, hz + 0.12, col=False)


def m_unit(acc, o):
    L, W, H = o["size"]; sg, ax = front_frame(o)
    acc.box("plinth", -L / 2 + 0.03, L / 2 - 0.03, -W / 2 + 0.03, W / 2 - 0.03, 0.0, 0.1)
    acc.box("unit_white", -L / 2, L / 2, -W / 2, W / 2, 0.1, H)
    face = (L / 2 if ax == 0 else W / 2) * sg
    d0, d1 = sorted((face, face + sg * 0.01))
    for (z0, z1, mat) in ((0.55 * H, 0.65 * H, "unit_dark"), (0.2, 0.5 * H, "unit_white")):
        if ax == 0:
            acc.box(mat, d0, d1, -W / 2 + 0.1, W / 2 - 0.1, z0, z1, col=False)
        else:
            acc.box(mat, -L / 2 + 0.1, L / 2 - 0.1, d0, d1, z0, z1, col=False)


def m_shelf(acc, o, rng):
    L, W, H = o["size"]
    levels = sorted(set([round(v, 3) for v in o.get("levels", [])] + [0.08]))
    levels = [z for z in levels if z < H - 0.05] + [H - 0.02]
    along_x = L >= W
    lng = L if along_x else W
    nposts = max(2, int(math.ceil(lng / 1.0)) + 1)
    for i in range(nposts):
        a = -lng / 2 + i * (lng - 0.04) / (nposts - 1)
        for bside in (-1, 1):
            if along_x:
                y = bside * (W / 2 - 0.02); acc.box("rack_steel", a, a + 0.04, y - 0.02, y + 0.02, 0.0, H)
            else:
                x = bside * (L / 2 - 0.02); acc.box("rack_steel", x - 0.02, x + 0.02, a, a + 0.04, 0.0, H)
    for k, z in enumerate(levels):
        acc.box("board_galv", -L / 2, L / 2, -W / 2, W / 2, z - 0.02, z, col=(k == 0))
        if k + 1 < len(levels):
            gap = levels[k + 1] - z - 0.04
            a = -lng / 2 + 0.05
            while a < lng / 2 - 0.25 and gap > 0.12:
                bl = rng.uniform(0.25, 0.55)
                if rng.random() < 0.7 and a + bl < lng / 2 - 0.03:
                    bh = min(gap, rng.uniform(0.15, 0.35)); bd = min(W - 0.1, rng.uniform(0.3, 0.5))
                    if along_x:
                        acc.box("cardboard", a, a + bl, -bd / 2, bd / 2, z, z + bh, col=False, tile=0.5)
                    else:
                        acc.box("cardboard", -bd / 2, bd / 2, a, a + bl, z, z + bh, col=False, tile=0.5)
                a += bl + rng.uniform(0.02, 0.15)


def m_partition(acc, o):
    L, W, H = o["size"]
    if L >= W:
        acc.box("fabric", -L / 2 + 0.03, L / 2 - 0.03, -0.02, 0.02, 0.03, H - 0.03)
        acc.box("alu_edge", -L / 2, L / 2, -0.025, 0.025, H - 0.03, H); acc.box("alu_edge", -L / 2, L / 2, -0.025, 0.025, 0.0, 0.03)
        for x in (-L / 2, L / 2 - 0.03):
            acc.box("alu_edge", x, x + 0.03, -0.025, 0.025, 0.0, H)
    else:
        m_partition(acc, dict(o, size=[W, L, H]))  # (not used: the fit puts the long side on x)


def m_pile(acc, o, mat):
    L, W, H = o["size"]; p = o["pile"]
    cu, cv = p["cell_u"], p["cell_v"]
    h = np.array(p["h"])
    if mat == "clutter":     # unidentified: the occupied cells at one height (p75), not a skyline of 0.25 m columns
        h = np.where(h > 0.05, float(np.percentile(h[h > 0.05], 75)) if (h > 0.05).any() else 0.0, 0.0)
    for a in range(h.shape[0]):
        for b in range(h.shape[1]):
            if h[a, b] > 0.05:
                x0 = -L / 2 + b * cu; y0 = -W / 2 + a * cv
                acc.box(mat, x0 + 0.005, x0 + cu - 0.005, y0 + 0.005, y0 + cv - 0.005, 0.0, h[a, b], tile=0.5 if mat == "cardboard" else None)


def m_duct_roll(acc, o):
    r = o["radius"]; H = o["size"][2]
    acc.cylinder("duct_alu", 0.0, 0.0, r, r - 0.06, 0.0, H, n=40, ribs_per_m=32)


# --- Blender scene -> USD
def make_material(name):
    spec = MATS[name]
    m = bpy.data.materials.new(name); m.use_nodes = True
    nt = m.node_tree; b = nt.nodes["Principled BSDF"]
    if isinstance(spec[0], str):
        t = nt.nodes.new("ShaderNodeTexImage"); t.image = bpy.data.images.load(os.path.join(TEXDIR, spec[0]))
        nt.links.new(t.outputs["Color"], b.inputs["Base Color"])
        if isinstance(spec[1], str):
            r = nt.nodes.new("ShaderNodeTexImage"); r.image = bpy.data.images.load(os.path.join(TEXDIR, spec[1]))
            r.image.colorspace_settings.name = "Non-Color"; nt.links.new(r.outputs["Color"], b.inputs["Roughness"])
        else:
            b.inputs["Roughness"].default_value = spec[1]
    else:
        b.inputs["Base Color"].default_value = (*spec[0], 1); b.inputs["Roughness"].default_value = spec[1]
    b.inputs["Metallic"].default_value = spec[2]
    return m


def to_blender(acc, name):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    C = bpy.context.collection
    root = bpy.data.objects.new(name, None); C.objects.link(root)
    groups = {}
    for g in ("visual", "collision"):
        e = bpy.data.objects.new(g, None); C.objects.link(e); e.parent = root; groups[g] = e
    for mat, (V, F, U) in acc.vis.items():
        me = bpy.data.meshes.new(f"{name}_{mat}"); me.from_pydata(V, [], F)
        if any(u is not None for u in U):
            layer = me.uv_layers.new(name="st")
            for poly, uv in zip(me.polygons, U):
                for j, li in enumerate(poly.loop_indices):
                    layer.data[li].uv = uv[j] if uv is not None else (0.0, 0.0)
        me.update()
        ob = bpy.data.objects.new(f"{name}_{mat}", me); C.objects.link(ob); ob.parent = groups["visual"]
        ob.data.materials.append(make_material(mat))
    V, F = acc.col
    if F:
        me = bpy.data.meshes.new(f"{name}_col"); me.from_pydata(V, [], F); me.update()
        ob = bpy.data.objects.new(f"{name}_col", me); C.objects.link(ob); ob.parent = groups["collision"]


def export(name):
    d = os.path.join(OUT, "objects", name); os.makedirs(d, exist_ok=True)
    path = os.path.join(d, f"{name}.usda")
    bpy.ops.wm.usd_export(filepath=path, selected_objects_only=False, export_materials=True, generate_preview_surface=True,
                          generate_materialx_network=False, convert_orientation=False, convert_scene_units="METERS",
                          export_textures_mode="KEEP", relative_paths=True, root_prim_path="", export_uvmaps=True,
                          export_normals=True)
    from pxr import Sdf, Usd, UsdGeom, UsdPhysics, UsdShade
    st = Usd.Stage.Open(path)
    root = st.GetPrimAtPath(f"/{name}")
    st.SetDefaultPrim(root)
    UsdGeom.SetStageUpAxis(st, UsdGeom.Tokens.z); UsdGeom.SetStageMetersPerUnit(st, 1.0)
    # materials into visual/_materials (the visual subtree is referenced on its own)
    lay = st.GetRootLayer()
    moved = {p.GetPath(): Sdf.Path(f"/{name}/visual/_materials/{p.GetName()}") for p in st.Traverse()
             if p.IsA(UsdShade.Material) and not str(p.GetPath()).startswith(f"/{name}/visual/")}
    if moved:
        ms = Sdf.CreatePrimInLayer(lay, f"/{name}/visual/_materials"); ms.specifier = Sdf.SpecifierDef; ms.typeName = "Scope"
        for src, dst in moved.items():
            Sdf.CopySpec(lay, src, lay, dst)

        def fix(path):
            for src, dst in moved.items():
                if path.HasPrefix(src):
                    return path.ReplacePrefix(src, dst)
            return path
        for p in st.Traverse():
            for at in p.GetAttributes():
                c = at.GetConnections()
                if c:
                    at.SetConnections([fix(x) for x in c])
            rel = p.GetRelationship("material:binding")
            if rel and rel.GetTargets():
                rel.SetTargets([fix(t) for t in rel.GetTargets()])
        parents = {s_.GetParentPath() for s_ in moved}
        for src in moved:
            st.RemovePrim(src)
        for pp in parents:
            pr = st.GetPrimAtPath(pp)
            if pr and not pr.GetChildren() and pp != Sdf.Path(f"/{name}") and pp != Sdf.Path("/"):
                st.RemovePrim(pp)
    if CAPS.get(name):
        UsdGeom.Xform.Define(st, f"/{name}/collision")
        for i, (cx, cy, cz, yaw, L) in enumerate(CAPS[name]):
            c = UsdGeom.Capsule.Define(st, f"/{name}/collision/c{i:04d}")
            c.CreateAxisAttr("X"); c.CreateRadiusAttr(cz); c.CreateHeightAttr(L)
            c.CreatePurposeAttr(UsdGeom.Tokens.guide)
            xf = UsdGeom.Xformable(c); xf.AddTranslateOp().Set((cx, cy, cz)); xf.AddRotateZOp().Set(yaw)
            UsdPhysics.CollisionAPI.Apply(c.GetPrim())
    for prim in st.Traverse():
        if prim.IsA(UsdGeom.Mesh):
            UsdGeom.Mesh(prim).CreateDoubleSidedAttr(True)
            if str(prim.GetPath()).startswith(f"/{name}/collision/"):
                UsdGeom.Imageable(prim).CreatePurposeAttr(UsdGeom.Tokens.guide)
                UsdPhysics.CollisionAPI.Apply(prim)
                UsdPhysics.MeshCollisionAPI.Apply(prim).CreateApproximationAttr("none")
    lay.customLayerData = {"licence": "own work (MIT, UNICORN Racing (HMCLab, UNIST))",
                           "source": "sim-assets tools/room_i104/build_objects.py from the lidar fit (objects.json)"}
    lay.Save()
    return path


done = []
for o in D["objects"]:
    if ONLY and o["name"] not in ONLY:
        continue
    acc = Acc()
    rng = np.random.default_rng(sum(map(ord, o["name"])))   # the same boxes on every build
    k = o["kind"]
    if k == "desk_block":
        m_desk_block(acc, o)
    elif k == "cabinet":
        m_cabinet(acc, o)
    elif k == "unit":
        m_unit(acc, o)
    elif k == "shelf":
        m_shelf(acc, o, rng)
    elif k == "partition":
        m_partition(acc, o)
    elif k == "boxes":
        m_pile(acc, o, "cardboard")
    elif k == "clutter":
        m_pile(acc, o, "clutter")
    elif k == "duct_roll":
        m_duct_roll(acc, o)
    else:
        print("[build_objects] unknown kind", k, o["name"]); continue
    to_blender(acc, o["name"]); done.append(export(o["name"]))
if D.get("ducts") and ("--ducts" in argv or (ONLY and "ducts" in ONLY)):   # only when asked (build_room.py --ducts)
    acc = Acc()
    for d in D["ducts"]:
        for ln in d["polylines"]:
            if len(ln) >= 2:
                tube(acc, ln, d["diameter"])
                CAPS.setdefault("ducts", []).extend(capsules(ln, d["diameter"]))
    to_blender(acc, "ducts"); done.append(export("ducts"))
print(f"[build_objects] wrote {len(done)} assets under {os.path.join(OUT, 'objects')}")

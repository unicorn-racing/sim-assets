"""Blender: the visual meshes of the carbon-plate car from ``carbon_spec.py`` -> ``carbon_visuals.usda`` (+ textures/).

    $BL -b --factory-startup -P tools/carbon/build_visuals.py -- <out_dir> [--plate-texture <png>]

One Xform per articulation body (``/root/<body>``, identity), its meshes in that body's frame (the body origins are
``SPEC["bodies"]``), metres, Z up. ``build_usd.py`` references ``/root/<body>`` under each rigid body. Materials are
UsdPreviewSurface (constant colours from ``SPEC["materials"]``; the plate's top and bottom use the photo texture
``plate_top.png`` from sim2real ``scripts/car/plate_outline.py``), no MaterialX (Isaac Sim 6.2 rules, skill blender-usd-isaac).
"""
import json
import math
import os
import shutil
import sys

import bpy
from mathutils import Matrix, Vector, geometry

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import carbon_spec as cs  # noqa: E402

argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
OUT = os.path.abspath(argv[0])
os.makedirs(os.path.join(OUT, "textures"), exist_ok=True)
tex_dst = None
S = cs.SPEC
MM = 0.001

bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene


def material(name):
    """A constant-colour material from SPEC["materials"], "plate_top" (the plate photo) or "tex:<png in parts/>"."""
    if name in bpy.data.materials:
        return bpy.data.materials[name]
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    bsdf = m.node_tree.nodes["Principled BSDF"]
    if name in cs.TEXTURED:
        alb, rough, nrm, met = cs.TEXTURED[name]

        def img_node(fn, noncolor):
            shutil.copyfile(os.path.join(cs.HERE, "textures", fn), os.path.join(OUT, "textures", fn))
            t = m.node_tree.nodes.new("ShaderNodeTexImage")
            t.image = bpy.data.images.load(os.path.join(OUT, "textures", fn))
            if noncolor:
                t.image.colorspace_settings.name = "Non-Color"
            return t
        m.node_tree.links.new(img_node(alb, False).outputs["Color"], bsdf.inputs["Base Color"])
        if isinstance(rough, str):
            m.node_tree.links.new(img_node(rough, True).outputs["Color"], bsdf.inputs["Roughness"])
        else:
            bsdf.inputs["Roughness"].default_value = rough
        if nrm:
            nm = m.node_tree.nodes.new("ShaderNodeNormalMap")
            m.node_tree.links.new(img_node(nrm, True).outputs["Color"], nm.inputs["Color"])
            m.node_tree.links.new(nm.outputs["Normal"], bsdf.inputs["Normal"])
        bsdf.inputs["Metallic"].default_value = met
        return m
    if name.startswith("tex:"):
        src = os.path.join(cs.HERE, "parts", name[4:])
        dst = os.path.join(OUT, "textures", name[4:])
        shutil.copyfile(src, dst)
        t = m.node_tree.nodes.new("ShaderNodeTexImage")
        t.image = bpy.data.images.load(dst)
        m.node_tree.links.new(t.outputs["Color"], bsdf.inputs["Base Color"])
        bsdf.inputs["Metallic"].default_value = 0.0
        bsdf.inputs["Roughness"].default_value = 0.45
    elif name == "plate_top":
        img = bpy.data.images.load(tex_dst)
        t = m.node_tree.nodes.new("ShaderNodeTexImage")
        t.image = img
        m.node_tree.links.new(t.outputs["Color"], bsdf.inputs["Base Color"])
        bsdf.inputs["Metallic"].default_value = 0.0
        bsdf.inputs["Roughness"].default_value = 0.35
    else:
        col, met, rough = S["materials"][name]
        bsdf.inputs["Base Color"].default_value = (*col, 1.0)
        bsdf.inputs["Metallic"].default_value = met
        bsdf.inputs["Roughness"].default_value = rough
    return m


def link(obj, parent, mat):
    bpy.context.collection.objects.link(obj) if obj.name not in bpy.context.collection.objects else None
    obj.parent = parent
    if mat is not None:
        obj.data.materials.append(material(mat))
    return obj


def mesh_from(name, verts, faces, uvs=None, face_mats=None):
    me = bpy.data.meshes.new(name)
    me.from_pydata(verts, [], faces)
    if uvs is not None:
        uv = me.uv_layers.new(name="st")
        for poly in me.polygons:
            for li in poly.loop_indices:
                uv.data[li].uv = uvs[me.loops[li].vertex_index]
    if face_mats is not None:
        for poly, mi in zip(me.polygons, face_mats):
            poly.material_index = mi
    me.update()
    return bpy.data.objects.new(name, me)


def box(name, size, pos):
    sx, sy, sz = (0.5 * v * MM for v in size)
    v = [(x, y, z) for x in (-sx, sx) for y in (-sy, sy) for z in (-sz, sz)]
    f = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
    o = mesh_from(name, v, f)
    o.location = Vector(pos)
    return o


def cyl(name, d, L, pos, axis, tilt_deg=0.0, n=40):
    r, h = 0.5 * d * MM, 0.5 * L * MM
    v = [(r * math.cos(2 * math.pi * i / n), r * math.sin(2 * math.pi * i / n), z) for z in (-h, h) for i in range(n)]
    f = [tuple(range(n))[::-1], tuple(range(n, 2 * n))] + [(i, (i + 1) % n, n + (i + 1) % n, n + i) for i in range(n)]
    o = mesh_from(name, v, f)
    rot = {"z": Matrix.Identity(3), "x": Matrix.Rotation(math.pi / 2, 3, "Y"), "y": Matrix.Rotation(-math.pi / 2, 3, "X")}[axis]
    if tilt_deg:
        rot = Matrix.Rotation(math.radians(tilt_deg), 3, "X") @ rot
    o.matrix_world = Matrix.Translation(Vector(pos)) @ rot.to_4x4()
    return o


def prism(name, loops, z0, z1, uv_of=None):
    """Extrude a polygon with holes (loops[0] outer, rest holes; mm, xy) between z0 and z1 [m]. Material 0 on the top and
    bottom faces (with uv_of(x, y) UVs), 1 on the sides."""
    loops = [[Vector((x * MM, y * MM, 0)) for x, y in lp] for lp in loops]
    tris = geometry.tessellate_polygon([[v for v in lp] for lp in loops])
    flat = [v for lp in loops for v in lp]
    n = len(flat)
    verts = [(v.x, v.y, z1) for v in flat] + [(v.x, v.y, z0) for v in flat]
    faces, mats = [], []
    for a, b, c in tris:
        tri = [flat[a], flat[b], flat[c]]
        ccw = (tri[1] - tri[0]).cross(tri[2] - tri[0]).z > 0
        faces.append((a, b, c) if ccw else (a, c, b)); mats.append(0)
        faces.append((n + a, n + c, n + b) if ccw else (n + a, n + b, n + c)); mats.append(0)
    k = 0
    for li, lp in enumerate(loops):
        m = len(lp)
        area = sum(lp[i].x * lp[(i + 1) % m].y - lp[(i + 1) % m].x * lp[i].y for i in range(m))
        out_ccw = area > 0
        for i in range(m):
            a, b = k + i, k + (i + 1) % m
            q = (a, n + a, n + b, b) if (out_ccw == (li == 0)) else (a, b, n + b, n + a)
            faces.append(q); mats.append(1)
        k += m
    uvs = None
    if uv_of is not None:
        uvs = [uv_of(v[0] / MM, v[1] / MM) for v in verts]
    o = mesh_from(name, verts, faces, uvs, mats)
    return o


def arm(name, inner, outer, length, thick, pos, side):
    """Trapezoid A-arm in the xy plane: inner edge (width `inner`) at y = pos.y, outer edge (`outer`) at pos.y + side*length."""
    x, y, z = pos
    pts = [(x - inner / 2, y), (x + inner / 2, y), (x + outer / 2, y + side * length), (x - outer / 2, y + side * length)]
    if side < 0:
        pts = pts[::-1]
    return prism(name, [pts], (z - thick / 2) * MM, (z + thick / 2) * MM)


AX = {"+x": Vector((1, 0, 0)), "-x": Vector((-1, 0, 0)), "+y": Vector((0, 1, 0)), "-y": Vector((0, -1, 0)),
      "+z": Vector((0, 0, 1)), "-z": Vector((0, 0, -1))}


def axis_rot(axis):
    """Rotation taking the local z axis to the car axis 'x' | 'y' | 'z'."""
    return {"z": Matrix.Identity(3), "x": Matrix.Rotation(math.pi / 2, 3, "Y"), "y": Matrix.Rotation(-math.pi / 2, 3, "X")}[axis]


def place(o, pos, R):
    o.matrix_world = Matrix.Translation(Vector(pos)) @ R.to_4x4()
    return o


def lathe(name, prof, n=48, cap=True, uv_v=None):
    """Surface of revolution about local z from profile [(r, z)] in metres (open profile, r > 0). With uv_v (one v per profile
    point) the mesh gets UVs u = angle / 2 pi (a seam column is duplicated), v = uv_v."""
    verts, faces, uvs = [], [], []
    m = len(prof)
    cols = n + 1 if uv_v is not None else n
    for i in range(cols):
        a = 2 * math.pi * i / n
        verts += [(r * math.cos(a), r * math.sin(a), z) for r, z in prof]
        if uv_v is not None:
            uvs += [(i / n, vv) for vv in uv_v]
    for i in range(n):
        j = (i + 1) if uv_v is not None else (i + 1) % n
        for k in range(m - 1):
            faces.append((i * m + k, j * m + k, j * m + k + 1, i * m + k + 1))
    return mesh_from(name, verts, faces, uvs if uv_v is not None else None)


def seg_matrix(p0, p1):
    """4x4 placing local z along p0 -> p1 (metres), origin at the midpoint."""
    a, b = Vector(p0), Vector(p1)
    d = (b - a).normalized()
    R = d.to_track_quat("Z", "Y").to_matrix().to_4x4()
    return Matrix.Translation((a + b) / 2) @ R


def bevel(o, w=0.0006):
    m = o.modifiers.new("bevel", "BEVEL")
    m.width = w; m.segments = 2; m.limit_method = "ANGLE"
    return o


def helix_tube(name, r_coil, r_wire, turns, length, n_path=24, n_ring=8):
    """Coil spring along local z from -length/2 to +length/2."""
    verts, faces = [], []
    N = int(turns * n_path)
    for i in range(N + 1):
        t = i / N; a = 2 * math.pi * turns * t
        c = Vector((r_coil * math.cos(a), r_coil * math.sin(a), -length / 2 + length * t))
        tang = Vector((-r_coil * math.sin(a) * 2 * math.pi * turns, r_coil * math.cos(a) * 2 * math.pi * turns, length)).normalized()
        nrm = Vector((math.cos(a), math.sin(a), 0)); bin_ = tang.cross(nrm)
        for k in range(n_ring):
            b = 2 * math.pi * k / n_ring
            verts.append(c + r_wire * (math.cos(b) * nrm + math.sin(b) * bin_))
    for i in range(N):
        for k in range(n_ring):
            k2 = (k + 1) % n_ring
            faces.append((i * n_ring + k, i * n_ring + k2, (i + 1) * n_ring + k2, (i + 1) * n_ring + k))
    return mesh_from(name, [tuple(v) for v in verts], faces)


def gear_profile(d, teeth, depth=1.3):
    """Spur gear outline [mm] in the xy plane: trapezoidal teeth."""
    ro, rr = d / 2, d / 2 - depth
    pts = []
    for i in range(teeth):
        a0 = 2 * math.pi * i / teeth; w = 2 * math.pi / teeth
        for frac, r in ((0.0, rr), (0.15, ro), (0.45, ro), (0.6, rr)):
            pts.append((r * math.cos(a0 + frac * w), r * math.sin(a0 + frac * w)))
    return pts


def circle_mm(r, n=24, cx=0.0, cy=0.0):
    return [(cx + r * math.cos(2 * math.pi * i / n), cy + r * math.sin(2 * math.pi * i / n)) for i in range(n)][::-1]


def add(o, body, mat):
    bpy.context.collection.objects.link(o)
    o.parent = empties[body]
    if isinstance(mat, (list, tuple)):
        for mm_ in mat:
            o.data.materials.append(material(mm_))
    else:
        o.data.materials.append(material(mat))
    return o


def textured_cylinder(name, r, L, tex_mat, cap_mat, n=64):
    """Cylinder along local z with UVs u = angle / 2pi, v = (z + L/2) / L on the side (material 0), plain caps (material 1)."""
    verts, faces, uvs, mats = [], [], [], []
    for z, vv in ((-L / 2, 0.0), (L / 2, 1.0)):
        for i in range(n + 1):
            a = 2 * math.pi * i / n
            verts.append((r * math.cos(a), r * math.sin(a), z)); uvs.append((i / n, vv))
    for i in range(n):
        faces.append((i, i + 1, n + 1 + i + 1, n + 1 + i)); mats.append(0)
    faces.append(tuple(range(n))[::-1]); mats.append(1)
    faces.append(tuple(range(n + 1, 2 * n + 1))); mats.append(1)
    me = bpy.data.meshes.new(name)
    me.from_pydata(verts, [], faces)
    uv = me.uv_layers.new(name="st")
    for poly in me.polygons:
        for li in poly.loop_indices:
            uv.data[li].uv = uvs[me.loops[li].vertex_index]
    for poly, mi in zip(me.polygons, mats):
        poly.material_index = mi
    me.update()
    o = bpy.data.objects.new(name, me)
    return o


empties = {}
for body in S["bodies"]:
    e = bpy.data.objects.new(body, None)
    bpy.context.collection.objects.link(e)
    empties[body] = e

outer, holes = cs.plate_polygons()
xs = [p[0] for p in outer]; ys = [p[1] for p in outer]
x0, x1, y0, y1 = min(xs), max(xs), min(ys), max(ys)

for p in S["parts"]:
    if not p["visual"]:
        continue
    bx, by, bz = S["bodies"][p["body"]]
    local = tuple((a - b) * MM for a, b in zip(p["pos"], (bx, by, bz)))
    look = p.get("look")
    if p["shape"] == "extrude":
        d = json.load(open(os.path.join(cs.HERE, "parts", f"{p['outline']}.json")))
        su, sv = d["size_mm"]
        t = p["size"][0]
        o = prism(p["name"], [d["outer_mm"]] + d["holes_mm"], -0.5 * t * MM, 0.5 * t * MM,
                  uv_of=lambda x, y: (x / su + 0.5, y / sv + 0.5))
        u, v = AX[p["u"]], AX[p["v"]]
        R = Matrix((u, v, u.cross(v))).transposed()
        place(o, local, R)
        add(o, p["body"], [p["mat"], p["mat"]])
        bev = o.modifiers.new("bevel", "BEVEL")
        bev.width = 0.00035; bev.segments = 2; bev.limit_method = "ANGLE"
        continue
    if p["shape"] == "seg":
        p0 = [(a - b) * MM for a, b in zip(p["p0"], (bx, by, bz))]
        p1 = [(a - b) * MM for a, b in zip(p["p1"], (bx, by, bz))]
        M = seg_matrix(p0, p1)
        L = p["size"][1] * MM
        n = p["name"]
        if look == "rod":
            parts = [(cyl(n, p["size"][0], p["size"][1], (0, 0, 0), "z"), 0.0, p["mat"])]
        elif look == "link":           # turnbuckle: steel rod, black rod ends, steel balls
            parts = [(cyl(n, 3.5, p["size"][1] - 18, (0, 0, 0), "z"), 0.0, "steel")]
            for sg in (-1, 1):
                parts.append((cyl(f"{n}_end{sg}", 7.5, 13, (0, 0, 0), "z"), sg * (L / 2 - 0.0085), "black_plastic"))
                parts.append((cyl(f"{n}_ball{sg}", 6, 7, (0, 0, 0), "x"), sg * (L / 2 - 0.002), "steel"))
        elif look == "cvd":            # driveshaft with two rubber boots
            parts = [(cyl(n, p["size"][0], p["size"][1], (0, 0, 0), "z"), 0.0, "black_plastic")]
            for sg in (-1, 1):
                parts.append((cyl(f"{n}_boot{sg}", 16, 16, (0, 0, 0), "z"), sg * (L / 2 - 0.009), "rubber"))
        elif look == "shock":          # p0 = upper eye (tower), p1 = lower eye (arm); local +z points to the lower eye
            parts = [(cyl(n + "_body", 14, 40, (0, 0, 0), "z"), -L / 2 + 0.026, "blue_anodized"),
                     (cyl(n + "_cap", 17, 6, (0, 0, 0), "z"), -L / 2 + 0.008, "blue_anodized"),
                     (cyl(n + "_collar", 22, 4, (0, 0, 0), "z"), -L / 2 + 0.030, "blue_anodized"),
                     (cyl(n + "_rod", 3.2, 30, (0, 0, 0), "z"), L / 2 - 0.022, "steel"),
                     (helix_tube(n + "_spring", 0.0105, 0.0012, 7, 0.046), L / 2 - 0.029, "gold"),
                     (cyl(n + "_seat", 21, 3, (0, 0, 0), "z"), L / 2 - 0.006, "blue_anodized"),
                     (cyl(n + "_eye_hi", 8, 8, (0, 0, 0), "x"), -L / 2, "blue_anodized"),
                     (cyl(n + "_eye_lo", 8, 8, (0, 0, 0), "x"), L / 2, "black_plastic")]
        else:
            raise ValueError(look)
        for o, off, mat in parts:
            o.matrix_world = M @ Matrix.Translation((0, 0, off)) @ o.matrix_world
            add(o, p["body"], mat)
        continue
    if p["shape"] == "box" and look:
        n = p["name"]
        sx, sy, sz = p["size"]
        lx, ly, lz = local
        if look == "servo":
            add(bevel(box(n, p["size"], local), 0.0008), p["body"], "black_plastic")
            add(box(n + "_label", (sx * 0.92, sy * 0.95, 0.6), (lx, ly, lz + sz * MM / 2 + 0.0002)), p["body"], "rim")
            add(box(n + "_stripe", (sx * 0.92, sy * 0.18, 0.7), (lx, ly - sy * 0.25 * MM, lz + sz * MM / 2 + 0.0003)), p["body"], "red")
            add(cyl(n + "_spline", 6, 5, (lx + sx * 0.3 * MM, ly, lz + sz * MM / 2 + 0.0025), "z"), p["body"], "steel")
        elif look == "pcb":
            add(box(n, (sx, sy, 1.6), (lx, ly, lz - sz * MM / 2 + 0.0008)), p["body"], p["mat"])
            for k, (fx, fy, w, d, h, m_) in enumerate([(-0.25, -0.2, 0.3, 0.25, sz - 2, "black_anodized"),
                                                        (0.2, 0.25, 0.25, 0.2, sz * 0.6, "rim"),
                                                        (0.3, -0.3, 0.15, 0.3, sz * 0.5, "black_plastic"),
                                                        (-0.3, 0.3, 0.2, 0.15, sz * 0.4, "steel")]):
                add(box(f"{n}_c{k}", (sx * w, sy * d, h), (lx + fx * sx * MM, ly + fy * sy * MM,
                                                          lz - sz * MM / 2 + 0.0016 + h * MM / 2)), p["body"], m_)
        elif look == "nuc":
            add(bevel(box(n, p["size"], local), 0.004), p["body"], p["mat"])
            add(box(n + "_sticker", (22, 34, 0.4), (lx + 0.03, ly - 0.035, lz + sz * MM / 2 + 0.0002)), p["body"], "rim")
        elif look == "lidar":
            add(bevel(box(n + "_base", (sx, sy, sz * 0.55), (lx, ly, lz - sz * MM * 0.225)), 0.002), p["body"], "black_plastic")
            add(cyl(n + "_head", 42, sz * 0.45, (lx, ly, lz + sz * MM * 0.275), "z"), p["body"], "black_anodized")
            add(cyl(n + "_window", 43, sz * 0.18, (lx, ly, lz + sz * MM * 0.27), "z"), p["body"], "glass_dark")
        elif look == "carrier":
            add(bevel(box(n, p["size"], local), 0.0015), p["body"], p["mat"])
        else:
            raise ValueError(look)
        continue
    if p["shape"] == "cyl" and look:
        d, L = p["size"][0] * MM, p["size"][1] * MM
        R = axis_rot(p["axis"])
        if p.get("tilt_deg"):
            R = Matrix.Rotation(math.radians(p["tilt_deg"]), 3, "X") @ R
        n = p["name"]
        if look == "motor":       # can (photo) + end bell side facing -x: the shaft end (img04: logo end = shaft end)
            o = textured_cylinder(n, d / 2, L, p["mat"], "black_anodized")
            # v = 1 (the end bell, shaft end) faces -x (towards the motor mount)
            place(o, local, axis_rot("x") @ Matrix.Rotation(math.pi, 3, "X"))
            add(o, p["body"], [p["mat"], "black_anodized"])
            sh = cyl(n + "_shaft", 5, 16, (local[0] - (L / 2 + 0.008), local[1], local[2]), "x")
            add(sh, p["body"], "steel")
            continue
        if look == "gear":
            o = prism(n, [gear_profile(p["size"][0], p["teeth"]), circle_mm(2.5)], -L / 2, L / 2)
            place(o, local, R)
            add(o, p["body"], ["steel", "steel"])
            hub = cyl(n + "_slipper", 22, 10, (local[0] + 0.007, local[1], local[2]), "x")
            add(hub, p["body"], "black_plastic")
            continue
        if look == "shaft":
            o = cyl(n, p["size"][0], p["size"][1], local, "x")
            add(o, p["body"], p["mat"])
            for sgn in (-1, 1):
                col = cyl(f"{n}_end{'ab'[sgn > 0]}", 11, 9, (local[0] + sgn * (L / 2 - 0.0045), local[1], local[2]), "x")
                add(col, p["body"], "steel")
            continue
        if look == "shock":
            Rm = R.to_4x4()
            parts = [(cyl(n + "_body", 13, 46, (0, 0, 0), "z"), (0, 0, -0.012), "blue_anodized"),
                     (cyl(n + "_rod", 3.2, 34, (0, 0, 0), "z"), (0, 0, 0.026), "steel"),
                     (helix_tube(n + "_spring", 0.0085, 0.0011, 8, 0.058), (0, 0, 0.004), "gold"),
                     (cyl(n + "_cap", 16, 4, (0, 0, 0), "z"), (0, 0, 0.034), "blue_anodized"),
                     (cyl(n + "_eye_lo", 7, 8, (0, 0, 0), "y"), (0, 0, -0.038), "black_plastic"),
                     (cyl(n + "_eye_hi", 7, 8, (0, 0, 0), "y"), (0, 0, 0.044), "black_plastic")]
            for o, off, mat in parts:
                o.matrix_world = Matrix.Translation(Vector(local)) @ Rm @ Matrix.Translation(Vector(off)) @ o.matrix_world
                add(o, p["body"], mat)
            continue
        if look == "wheel":       # tyre with the pin tread (UV textured), white dish rim (img26), blue hex nut
            r, w = d / 2, L
            rr = r - 0.0155                        # rim radius (img26: rim 0.76 of the tyre diameter)
            prof = [(rr, -w / 2), (r - 0.007, -w / 2), (r - 0.002, -w / 2 + 0.004), (r, -w / 2 + 0.009),
                    (r, w / 2 - 0.009), (r - 0.002, w / 2 - 0.004), (r - 0.007, w / 2), (rr, w / 2)]
            vv = [0.0, 0.0, 0.03, 0.08, 0.92, 0.97, 1.0, 1.0]
            Rw = axis_rot("y")
            tire = place(lathe(n, prof, n=96, uv_v=vv), local, Rw)
            add(tire, p["body"], "tire_pins")
            barrel = place(lathe(n + "_barrel", [(rr, -w / 2 + 0.001), (rr, w / 2 - 0.001)], cap=False), local, Rw)
            add(barrel, p["body"], "rim")
            s_ = p.get("side", 1)
            for sgn, depth in ((1, 0.008), (-1, 0.002)):
                face = (local[0], local[1] + s_ * sgn * (w / 2 - depth), local[2])
                add(cyl(f"{n}_dish{sgn}", 2 * rr / MM, 2.0, face, "y"), p["body"], "rim")
            hub = (local[0], local[1] + s_ * (w / 2 - 0.006), local[2])
            add(cyl(n + "_hubring", 26, 6, hub, "y"), p["body"], "rim")
            nut = prism(n + "_nut", [circle_mm(9.5, 6)], -0.004, 0.004)
            place(nut, (local[0], local[1] + s_ * (w / 2 - 0.001), local[2]), axis_rot("y"))
            add(nut, p["body"], ["blue_anodized", "blue_anodized"])
            continue
        raise ValueError(look)
    if p["shape"] == "box":
        o = box(p["name"], p["size"], local)
    elif p["shape"] == "cyl":
        o = cyl(p["name"], p["size"][0], p["size"][1], local, p["axis"], p.get("tilt_deg", 0.0))
    elif p["shape"] == "plate":
        geo = json.load(open(os.path.join(cs.HERE, "plate_geometry.json")))
        z0 = S["plate_bottom"] * MM
        z1 = (S["plate_bottom"] + S["plate_thickness"]) * MM
        zp = z1 - geo["pocket_depth_mm"] * MM
        tile = cs.TWILL_TILE_MM
        uv = lambda x, y: (x / tile, y / tile)       # noqa: E731
        for layer, za, zb, top in (("lower", z0, zp, "carbon_milled"), ("upper", zp, z1, "carbon_twill")):
            for k, loops in enumerate(geo[layer]):
                o = prism(f"plate_{layer}{k}", loops, za, zb, uv_of=uv)
                add(o, p["body"], [top, "carbon_edge"])
        continue
    elif p["shape"] == "arm":
        inner, outer_w, length, thick = p["size"]
        side = 1 if p["pos"][1] > 0 else -1
        lx, ly, lz = (v / MM for v in local)
        o = arm(p["name"], inner, outer_w, length, thick, (lx, ly, lz), side)
    else:
        raise ValueError(p["shape"])
    bpy.context.collection.objects.link(o)
    o.parent = empties[p["body"]]
    o.data.materials.append(material(p["mat"]))

out_usd = os.path.join(OUT, "carbon_visuals.usda")
bpy.ops.wm.usd_export(filepath=out_usd, selected_objects_only=False, export_materials=True,
                      generate_preview_surface=True, generate_materialx_network=False, convert_orientation=False,
                      convert_scene_units="METERS", export_textures_mode="KEEP", relative_paths=True,
                      root_prim_path="/root", export_uvmaps=True, export_normals=True)
print(f"[build_visuals] wrote {out_usd} ({sum(1 for o in bpy.data.objects if o.type == 'MESH')} meshes, "
      f"{len(empties)} bodies)")

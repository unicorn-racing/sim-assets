"""The carbon-plate car as an articulation: ``carbon_spec.py`` + ``carbon_visuals.usda`` (Blender) -> ``carbon.usda``.

    python tools/carbon/build_usd.py <dir with carbon_visuals.usda> [--report report.json]

Python with pxr (Isaac Sim's, or usd-core). 11 rigid bodies in a tree, no loop closures:

    base_link ─┬─ <c>_suspension_joint (prismatic, chassis z, +-travel, spring + damper drive) ── <c>_hub      (c = fl fr rl rr)
               │      front: <c>_hub ── <c>_steering_joint (revolute z, +-30 deg, position drive) ── <c>_steering
               └─ wheel: <c>_steering (front) / <c>_hub (rear) ── <c>_wheel_joint (revolute y, free, velocity drive) ── <c>_wheel

Body origins (``SPEC["bodies"]``): base_link at the car origin, every corner body at its wheel centre, all axes along the car.
Mass, centre of mass and principal inertia of each body are summed from its parts (boxes, cylinders, the plate as its
bounding box, arms as boxes, parallel-axis theorem) and authored explicitly, so the colliders' density plays no part.
Colliders (purpose guide): the parts with ``collide=True`` as boxes (the plate: its outline's bounding box) or cylinders
(wheels: UsdGeom.Cylinder on y, as SRC_simple). Visuals: ``/root/<body>`` of the visuals file copied under ``<body>/visuals``,
materials to ``/carbon/Looks``. ``base_link/cam`` is the camera mount the UNICORN camera factory expects.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import carbon_spec as cs  # noqa: E402

S = cs.SPEC
MM, G = 0.001, 0.001
ROOT = "/carbon"
CAMERA_MOUNT_ROS = (316.0, 0.0, 51.0)
"""mm, relative to the rear axle (UNICORN_5 CAMERA_MOUNT): the camera mount prim base_link/cam."""


def part_inertia(p):
    """(mass kg, centre m in the car frame, 3x3 inertia about the centre, car axes)."""
    m = p["mass"] * G
    pos = np.array(p["pos"], float) * MM
    if p["shape"] == "box":
        a, b, c = (np.array(p["size"]) * MM)
        I = m / 12 * np.diag([b * b + c * c, a * a + c * c, a * a + b * b])
    elif p["shape"] == "cyl":
        r, L = 0.5 * p["size"][0] * MM, p["size"][1] * MM
        ia, ip = 0.5 * m * r * r, m * (3 * r * r + L * L) / 12
        k = "xyz".index(p["axis"])
        d = [ip, ip, ip]; d[k] = ia
        I = np.diag(d)
        if p.get("tilt_deg"):
            t = math.radians(p["tilt_deg"]); R = np.array([[1, 0, 0], [0, math.cos(t), -math.sin(t)], [0, math.sin(t), math.cos(t)]])
            I = R @ I @ R.T
    elif p["shape"] == "seg":
        r, L = 0.5 * p["size"][0] * MM, p["size"][1] * MM
        dvec = (np.array(p["p1"], float) - np.array(p["p0"], float)); dvec /= np.linalg.norm(dvec)
        ia, ip = 0.5 * m * r * r, m * (3 * r * r + L * L) / 12
        I = ip * np.eye(3) + (ia - ip) * np.outer(dvec, dvec)
    elif p["shape"] == "extrude":
        d = json.load(open(os.path.join(cs.HERE, "parts", f"{p['outline']}.json")))
        a_, b_, c_ = d["size_mm"][0] * MM, d["size_mm"][1] * MM, p["size"][0] * MM
        Il = m / 12 * np.diag([b_ * b_ + c_ * c_, a_ * a_ + c_ * c_, a_ * a_ + b_ * b_])
        ax = {"+x": (1, 0, 0), "-x": (-1, 0, 0), "+y": (0, 1, 0), "-y": (0, -1, 0), "+z": (0, 0, 1), "-z": (0, 0, -1)}
        u, v = np.array(ax[p["u"]], float), np.array(ax[p["v"]], float)
        Rm = np.stack([u, v, np.cross(u, v)], 1)
        I = Rm @ Il @ Rm.T
    elif p["shape"] == "plate":
        outer, _ = cs.plate_polygons()
        xy = np.array(outer); lo, hi = xy.min(0), xy.max(0)
        a, b, c = (hi[0] - lo[0]) * MM, (hi[1] - lo[1]) * MM, S["plate_thickness"] * MM
        I = m / 12 * np.diag([b * b + c * c, a * a + c * c, a * a + b * b])
        pos = np.array([0.5 * (lo[0] + hi[0]) * MM, 0.5 * (lo[1] + hi[1]) * MM, pos[2]])
    elif p["shape"] == "arm":
        inner, outer, length, thick = p["size"]
        side = 1 if p["pos"][1] > 0 else -1
        a, b, c = 0.5 * (inner + outer) * MM, length * MM, thick * MM
        I = m / 12 * np.diag([b * b + c * c, a * a + c * c, a * a + b * b])
        pos = pos + np.array([0, side * 0.5 * length * MM, 0])
    else:
        raise ValueError(p["shape"])
    return m, pos, I


def body_mass_props():
    out = {}
    for body, origin in S["bodies"].items():
        parts = [p for p in S["parts"] if p["body"] == body and p["mass"] > 0]
        M = sum(part_inertia(p)[0] for p in parts)
        com = sum(part_inertia(p)[0] * part_inertia(p)[1] for p in parts) / M
        I = np.zeros((3, 3))
        for p in parts:
            m, c, Ic = part_inertia(p)
            d = c - com
            I += Ic + m * (d @ d * np.eye(3) - np.outer(d, d))
        w, V = np.linalg.eigh(I)
        if np.linalg.det(V) < 0:
            V[:, 2] *= -1
        q = Gf.Matrix3d(*V.T.flatten().tolist()).ExtractRotation().GetQuaternion()   # rows of V.T = principal axes
        out[body] = dict(mass=M, com_world=com, com_local=com - np.array(origin) * MM, I=I, principal=w,
                         axes=Gf.Quatf(q.GetReal(), *q.GetImaginary()), n_parts=len(parts))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dir"); ap.add_argument("--report")
    a = ap.parse_args()
    vis_path = os.path.join(a.dir, "carbon_visuals.usda")
    out_path = os.path.join(a.dir, "carbon.usda")
    vis = Sdf.Layer.FindOrOpen(vis_path)
    props = body_mass_props()

    layer = Sdf.Layer.CreateNew(out_path) if not os.path.exists(out_path) else Sdf.Layer.FindOrOpen(out_path)
    layer.Clear()
    st = Usd.Stage.Open(layer)
    UsdGeom.SetStageUpAxis(st, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(st, 1.0)
    UsdPhysics.SetStageKilogramsPerUnit(st, 1.0)
    root = UsdGeom.Xform.Define(st, ROOT).GetPrim()
    st.SetDefaultPrim(root)
    root.SetCustomDataByKey("licence", "own work (MIT, UNICORN Racing (HMCLab, UNIST))")
    root.SetCustomDataByKey("source", "sim-assets tools/carbon (carbon_spec.py, build_visuals.py, build_usd.py)")
    UsdPhysics.ArticulationRootAPI.Apply(root)

    # materials
    Sdf.CopySpec(vis, "/root/_materials", layer, f"{ROOT}/Looks")

    for body, origin in S["bodies"].items():
        path = f"{ROOT}/{body}"
        x = UsdGeom.Xform.Define(st, path)
        x.AddTranslateOp().Set(Gf.Vec3d(*(np.array(origin) * MM)))
        prim = x.GetPrim()
        UsdPhysics.RigidBodyAPI.Apply(prim)
        mp = props[body]
        mapi = UsdPhysics.MassAPI.Apply(prim)
        mapi.CreateMassAttr(float(mp["mass"]))
        mapi.CreateCenterOfMassAttr(Gf.Vec3f(*map(float, mp["com_local"])))
        mapi.CreateDiagonalInertiaAttr(Gf.Vec3f(*map(float, np.maximum(mp["principal"], 1e-7))))
        mapi.CreatePrincipalAxesAttr(mp["axes"])
        if vis.GetPrimAtPath(f"/root/{body}"):
            Sdf.CopySpec(vis, f"/root/{body}", layer, f"{path}/visuals")
        cols = UsdGeom.Scope.Define(st, f"{path}/collisions")
        for p in S["parts"]:
            if p["body"] != body or not p["collide"]:
                continue
            local = (np.array(p["pos"]) - np.array(origin)) * MM
            cp = f"{path}/collisions/{p['name']}"
            if p["shape"] in ("box", "plate", "extrude"):
                if p["shape"] == "extrude":     # its bounding box, axis-aligned in the car frame
                    d = json.load(open(os.path.join(cs.HERE, "parts", f"{p['outline']}.json")))
                    ax = {"+x": 0, "-x": 0, "+y": 1, "-y": 1, "+z": 2, "-z": 2}
                    size = [0.0, 0.0, 0.0]
                    size[ax[p["u"]]] = d["size_mm"][0]; size[ax[p["v"]]] = d["size_mm"][1]
                    size[3 - ax[p["u"]] - ax[p["v"]]] = p["size"][0]
                elif p["shape"] == "plate":
                    outer, _ = cs.plate_polygons()
                    xy = np.array(outer); lo, hi = xy.min(0), xy.max(0)
                    size = ((hi[0] - lo[0]), (hi[1] - lo[1]), S["plate_thickness"])
                    local = np.array([0.5 * (lo[0] + hi[0]) * MM, 0.5 * (lo[1] + hi[1]) * MM, local[2]])
                else:
                    size = p["size"]
                g = UsdGeom.Cube.Define(st, cp)
                g.CreateSizeAttr(1.0)
                g.AddTranslateOp().Set(Gf.Vec3d(*local))
                g.AddScaleOp().Set(Gf.Vec3f(*(np.array(size) * MM)))
            elif p["shape"] == "cyl":
                g = UsdGeom.Cylinder.Define(st, cp)
                g.CreateRadiusAttr(0.5 * p["size"][0] * MM)
                g.CreateHeightAttr(p["size"][1] * MM)
                g.CreateAxisAttr(p["axis"].upper())
                g.AddTranslateOp().Set(Gf.Vec3d(*local))
            else:
                raise ValueError(p["shape"])
            g.CreatePurposeAttr(UsdGeom.Tokens.guide)
            UsdPhysics.CollisionAPI.Apply(g.GetPrim())

    # textures tile (carbon twill)
    for prim in st.Traverse():
        if prim.GetTypeName() == "Shader" and prim.GetAttribute("info:id").Get() == "UsdUVTexture":
            sh = UsdShade.Shader(prim)
            sh.CreateInput("wrapS", Sdf.ValueTypeNames.Token).Set("repeat")
            sh.CreateInput("wrapT", Sdf.ValueTypeNames.Token).Set("repeat")

    # visuals: two-sided (some generated faces are wound either way)
    for prim in st.Traverse():
        if prim.IsA(UsdGeom.Mesh):
            UsdGeom.Mesh(prim).CreateDoubleSidedAttr(True)

    # material bindings: /root/_materials/... -> /carbon/Looks/...
    for prim in st.Traverse():
        rel = prim.GetRelationship("material:binding")
        if rel and rel.GetTargets():
            rel.SetTargets([Sdf.Path(str(t).replace("/root/_materials", f"{ROOT}/Looks")) for t in rel.GetTargets()])

    # camera mount (UNICORN_5.make_camera spawns <robot>/base_link/cam/front_cam)
    cam = UsdGeom.Xform.Define(st, f"{ROOT}/base_link/cam")
    cam.AddTranslateOp().Set(Gf.Vec3d((S["rear_x"] + CAMERA_MOUNT_ROS[0]) * MM, CAMERA_MOUNT_ROS[1] * MM, CAMERA_MOUNT_ROS[2] * MM))

    def joint(kind, name, b0, b1, axis, lo=None, hi=None):
        cls = UsdPhysics.PrismaticJoint if kind == "prismatic" else UsdPhysics.RevoluteJoint
        j = cls.Define(st, f"{ROOT}/joints/{name}")
        j.CreateBody0Rel().SetTargets([f"{ROOT}/{b0}"])
        j.CreateBody1Rel().SetTargets([f"{ROOT}/{b1}"])
        d = (np.array(S["bodies"][b1]) - np.array(S["bodies"][b0])) * MM
        j.CreateLocalPos0Attr(Gf.Vec3f(*map(float, d)))
        j.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0))
        j.CreateLocalRot0Attr(Gf.Quatf(1, 0, 0, 0)); j.CreateLocalRot1Attr(Gf.Quatf(1, 0, 0, 0))
        j.CreateAxisAttr(axis)
        if lo is not None:
            j.CreateLowerLimitAttr(lo); j.CreateUpperLimitAttr(hi)
        return j

    # spring preload: the chassis (base_link) weight on each corner over the spring, so the sliders rest near 0
    g = 9.81
    bc = props["base_link"]["com_world"]
    bfx = (bc[0] - S["rear_x"] * MM) / (S["wheelbase"] * MM)
    share = {"fl": bfx * (0.5 + bc[1] / (S["track"] * MM)), "fr": bfx * (0.5 - bc[1] / (S["track"] * MM)),
             "rl": (1 - bfx) * (0.5 + bc[1] / (S["track"] * MM)), "rr": (1 - bfx) * (0.5 - bc[1] / (S["track"] * MM))}
    preload = {k: -float(props["base_link"]["mass"] * g * v) / S["spring"] for k, v in share.items()}

    UsdGeom.Scope.Define(st, f"{ROOT}/joints")
    travel = S["travel"] * MM
    for c in ("fl", "fr", "rl", "rr"):
        j = joint("prismatic", f"{c}_suspension_joint", "base_link", f"{c}_hub", "Z", -travel, travel)
        d = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "linear")
        d.CreateTypeAttr("force"); d.CreateStiffnessAttr(S["spring"]); d.CreateDampingAttr(S["damper"])
        d.CreateTargetPositionAttr(preload[c])
        if c[0] == "f":
            j = joint("revolute", f"{c}_steering_joint", f"{c}_hub", f"{c}_steering", "Z", -S["steer_limit_deg"], S["steer_limit_deg"])
            d = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "angular")
            d.CreateTypeAttr("force"); d.CreateStiffnessAttr(800.0 * math.pi / 180); d.CreateDampingAttr(60.0 * math.pi / 180)
            d.CreateTargetPositionAttr(0.0)
            parent = f"{c}_steering"
        else:
            parent = f"{c}_hub"
        j = joint("revolute", f"{c}_wheel_joint", parent, f"{c}_wheel", "Y")
        d = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "angular")
        d.CreateTypeAttr("force"); d.CreateStiffnessAttr(0.0); d.CreateDampingAttr(0.0); d.CreateTargetVelocityAttr(0.0)

    layer.Save()
    tot = sum(v["mass"] for v in props.values())
    com = sum(v["mass"] * v["com_world"] for v in props.values()) / tot
    rep = {"total_mass_kg": round(tot, 4), "com_car_frame_m": [round(float(v), 4) for v in com],
           "bodies": {k: {"mass_kg": round(v["mass"], 4), "com_local_m": [round(float(x), 4) for x in v["com_local"]],
                          "principal_inertia": [float(f"{x:.3e}") for x in v["principal"]], "parts": v["n_parts"]}
                      for k, v in props.items()}}
    # static corner loads with the car at rest (all four wheels on the ground, rigid chassis): moment balance in x and y
    fx = (com[0] - S["rear_x"] * MM) / (S["wheelbase"] * MM)
    sprung = tot - sum(props[b]["mass"] for b in props if b != "base_link")
    rep["front_axle_share"] = round(float(fx), 4)
    rep["corner_load_N"] = {"fl": tot * g * fx * (0.5 + com[1] / (S["track"] * MM)),
                            "fr": tot * g * fx * (0.5 - com[1] / (S["track"] * MM)),
                            "rl": tot * g * (1 - fx) * (0.5 + com[1] / (S["track"] * MM)),
                            "rr": tot * g * (1 - fx) * (0.5 - com[1] / (S["track"] * MM))}
    rep["spring_load_N"] = {k: round(float(props["base_link"]["mass"] * g * v), 3) for k, v in share.items()}
    rep["spring_preload_target_m"] = {k: round(v, 5) for k, v in preload.items()}
    rep["corner_load_N"] = {k: round(float(v), 3) for k, v in rep["corner_load_N"].items()}
    rep["sprung_mass_kg"] = round(float(sprung), 4)
    print(json.dumps(rep, indent=1))
    if a.report:
        json.dump(rep, open(a.report, "w"), indent=1)


if __name__ == "__main__":
    main()

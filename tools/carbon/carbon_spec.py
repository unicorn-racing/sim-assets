"""Parts of the carbon-plate car (2026-11-25): what each part is, its size, where it sits, its mass, which body it moves with
and where each number comes from. ``build_visuals.py`` (Blender) and ``build_usd.py`` (pxr) both read ``SPEC`` from here; edit
this file when a part is measured and rebuild (README.md in this folder).

Units: mm and g. Car frame: x forward, y left, z up; origin on the centre line, half way between the axles, at wheel-centre
height with the car at rest (the ROS base frame of the stack, the rear-axle centre, is at (REAR_X, 0, 0)).

Sources (``src`` of each part):
- ``photo:<img> <label>``: the user's photo with the mass written on it (2026-11-25), sizes measured against the ruler in the
  photo (sim2real ``scripts/car/ruler_scale.py``, 1 mm ticks; results folder ``2026-11-25-carbon-car/measure``).
- ``derived:``: computed from measured numbers (written out).
- ``assumed:``: not measured; the value and why. These are the numbers to replace first.
"""
from __future__ import annotations

import json
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))

# ── axles, wheels, plate ────────────────────────────────────────────────────────────────────────────────────────────
WHEELBASE = 325.0
"""derived: plate length 325.6 mm (img01, 4.186 px/mm); the front axle (front bulkhead centre line) is 34.4 mm ahead of the
plate's front end (img14, round hole -> axle 70.7 mm, round hole -> plate end 36.3 mm) and the rear axle 34.4 mm inside the
rear end (img15 axle -> big pocket edge 125.0 mm, img01 pocket edge -> rear end 159.4 mm). +-10 mm (where the axle sits under
the bulkhead). The Traxxas Slash 4x4, whose drivetrain parts these are, has 330 mm."""
FRONT_X, REAR_X = 0.5 * WHEELBASE, -0.5 * WHEELBASE
AXLE_OFFSET = 34.4
"""derived: front axle ahead of the plate's front end, rear axle inside the plate's rear end (both 34.4 mm, see WHEELBASE)."""
TRACK = 290.0
"""derived + assumed: inner arm pivots at +-40 mm (front bulkhead 92 mm wide, img14), arm pivot to pivot 92 mm (A-arm 100 mm
overall, img19 8.57 px/mm), knuckle + hub 13 mm (assumed). +-20 mm."""
WHEEL_RADIUS = 52.5
WHEEL_WIDTH = 45.0
"""assumed: the UNICORN_5 / SRC wheel (no wheel in the photos)."""
RIDE_HEIGHT = 22.0
"""assumed: ground to the plate's underside at rest."""
PLATE_THICKNESS = 3.2
"""derived: 175 g / (1.55 g/cm^3 carbon laminate x 35 802 mm^2 outline area) = 3.15 mm (the milled pockets make the real
plate a little thicker)."""
PLATE_BOTTOM = RIDE_HEIGHT - WHEEL_RADIUS
PLATE_TOP = PLATE_BOTTOM + PLATE_THICKNESS
PLATE_FRONT_END = FRONT_X - AXLE_OFFSET
PLATE_REAR_END = REAR_X - AXLE_OFFSET
PLATE_OUTLINE = os.path.join(HERE, "plate_outline.json")
"""sim2real ``scripts/car/plate_outline.py`` on img01 (rear end at x -196.9 mm, re-centred), shifted here so that its rear
end is at PLATE_REAR_END."""

STEER_LIMIT_DEG = 30.0
SUSPENSION_TRAVEL = 25.0
"""assumed: slider limits +-25 mm (Slash shocks have about 30 mm of stroke)."""
SPRING_N_PER_M = 400.0
DAMPER_NS_PER_M = 18.0
"""assumed: about 3.5 Hz heave per corner, damping ratio about 0.5. Not fitted to the real car."""

# ── colours (UsdPreviewSurface: diffuse, metallic, roughness) ────────────────────────────────────────────────────────
MATERIALS = {
    # UsdPreviewSurface (diffuse, metallic, roughness). Machined aluminium is bead-blasted (matte silver), the blue parts are
    # anodised aluminium (metal under a dyed oxide): both metallic 1. Textured ones: TEXTURED below.
    "carbon": ((0.035, 0.035, 0.04), 0.0, 0.35),
    "carbon_edge": ((0.05, 0.05, 0.055), 0.0, 0.6),
    "blue_anodized": ((0.05, 0.27, 0.85), 1.0, 0.33),
    "aluminium": ((0.86, 0.87, 0.88), 1.0, 0.38),
    "black_plastic": ((0.022, 0.022, 0.024), 0.0, 0.55),
    "black_anodized": ((0.03, 0.03, 0.035), 1.0, 0.4),
    "steel": ((0.78, 0.78, 0.80), 1.0, 0.22),
    "rubber": ((0.018, 0.018, 0.018), 0.0, 0.9),
    "rim": ((0.88, 0.88, 0.88), 0.0, 0.45),
    "battery": ((0.10, 0.10, 0.12), 0.0, 0.5),
    "gold": ((1.0, 0.74, 0.30), 1.0, 0.25),
    "pcb": ((0.06, 0.25, 0.10), 0.0, 0.6),
}
TEXTURED = {
    # name: (albedo, roughness map or constant, normal map or None, metallic); files in tools/carbon/textures/
    "carbon_twill": ("carbon_twill_albedo.png", "carbon_twill_rough.png", "carbon_twill_normal.png", 0.0),
    "carbon_milled": ("carbon_milled_albedo.png", 0.75, None, 0.0),
    "motor_stripes": ("motor_stripes_albedo.png", 0.3, None, 1.0),
}
TWILL_TILE_MM = 24.0
"""One carbon_twill tile = 8 tows of 3 mm (the 2x2 twill of the plate in img01)."""


def P(name, body, shape, size, pos, mass, src, mat, axis="z", visual=True, collide=False, **kw):
    """One part. shape: box (size = x, y, z), cyl (size = diameter, length; axis x|y|z), plate (the outline), arm
    (size = inner span, outer span, length, thickness: a trapezoid frame from the inner pivots at pos to the wheel side)."""
    return dict(name=name, body=body, shape=shape, size=list(size), pos=list(pos), mass=float(mass), src=src, mat=mat,
                axis=axis, visual=visual, collide=collide, **kw)


def X(name, body, outline, thickness, pos, u, v, mass, src, mat, **kw):
    """A flat part from its photo (sim2real scripts/car/part_outline.py -> parts/<outline>.json + .png): the outline with its
    holes extruded by ``thickness`` [mm] (centred on ``pos``), the photo on its two faces. ``u`` / ``v`` are the car axes
    ("+x", "-y", ...) of the photo's right / up directions; the extrusion is along u x v."""
    return P(name, body, "extrude", (thickness,), pos, mass, src, mat, outline=outline, u=u, v=v, **kw)


def AL(mass, area_mm2):
    """Thickness [mm] of an aluminium part (2.70 g/cm^3) of this mass and top-view area."""
    return round(mass / 2.70 * 1000.0 / area_mm2, 2)


T = PLATE_TOP
FX, RX = FRONT_X, REAR_X
_corner_y = 0.5 * TRACK
_area = {k: json.load(open(os.path.join(HERE, "parts", f"{k}.json")))["area_mm2"] for k in
         ("a_arm", "motor_mount", "diff_mount", "h_bracket", "rail", "bellcrank_8", "bellcrank_12", "l_bracket")}
GEARBOX_H = 50.0
"""assumed: gearbox height (top view only in the photos)."""
BULKHEAD_H = 22.0
"""assumed: bulkhead height."""

PARTS = [
    # ── chassis (body base_link) ─────────────────────────────────────────────────────────────────────────────────────
    P("plate", "base_link", "plate", (0, 0, PLATE_THICKNESS), (0, 0, PLATE_BOTTOM + 0.5 * PLATE_THICKNESS), 175,
      "photo:img01 175 (outline 325.6 x 140.2 mm, the window, round hole, 4 slots, 20 screw holes and 7 milled pockets "
      "from the photo; make_plate.py)", "carbon_twill", collide=True),
    X("front_diff_mount", "base_link", "diff_mount", AL(45, _area["diff_mount"]), (PLATE_FRONT_END + 9, 0, T + 3.2), "+y", "-x", 45,
      "photo:img07 45 (outline 40.4 x 70.0 mm; thickness from mass, aluminium); wide part on the plate's front tab (img14)",
      "aluminium"),
    X("rear_diff_mount", "base_link", "diff_mount", AL(45, _area["diff_mount"]), (-168.0, 0, T + 3.2), "+y", "+x", 45,
      "assumed: the same part as img07; under the rear gearbox, centre from img15 in the car frame (figs/zc_rear.png)", "aluminium"),
    X("front_gearbox", "base_link", "rear_gearbox", GEARBOX_H, (171.5, 0, T + 6.4 + 0.5 * GEARBOX_H), "-y", "+x", 406,
      "derived: img14 680 minus the parts in that photo (plate 175, shaft 26, diff mount 45, rails 16, 2 posts and 2 L "
      "brackets at 3 g assumed) = 406 g: gearbox, differential, bulkhead, outdrives. Outline: the rear gearbox (img15, same "
      "part; the front one is hidden under its bulkhead in img14); height assumed", "black_plastic", collide=True),
    X("front_bulkhead", "base_link", "front_bulkhead", BULKHEAD_H, (163.0, 0, -12), "+y", "-x", 0,
      "photo:img14 outline 94 x 20 mm (mass inside front_gearbox); height assumed", "blue_anodized"),
    X("rear_gearbox", "base_link", "rear_gearbox", GEARBOX_H, (-174.7, 0, T + 6.4 + 0.5 * GEARBOX_H), "+y", "-x", 406,
      "assumed: as front_gearbox; outline and centre (x -174.7) from img15 (37.8 x 49.4 mm)", "black_plastic", collide=True),
    X("rear_bulkhead", "base_link", "rear_bulkhead", BULKHEAD_H, (-158.8, 0, -12), "+y", "-x", 0,
      "photo:img15 outline 122 x 29 mm with the arm-mount wings (mass inside rear_gearbox)", "blue_anodized"),
    P("spur_gear", "base_link", "cyl", (43.5, 6), (-129.0, 0, -4.0), 40,
      "photo:img15 (43.5 mm diameter at x -129, y 0 in the car frame); 40 g with the slipper: assumed; height assumed "
      "(clears the plate)", "steel", axis="x",
      look="gear", teeth=70),
    P("center_shaft", "base_link", "cyl", (8, 229), (2.0, -2.0, -4.0), 26,
      "photo:img03 26 (229 mm, 5.19 px/mm)", "blue_anodized", axis="x", look="shaft"),
    P("motor", "base_link", "cyl", (36, 65), (-78.5, -28.3, T + 18), 303,
      "photo:img04 303 (Hobbywing EZRUN 3665 3200KV, 37 x 70 mm with the end bell, 5.10 px/mm); not in the assembly photos: "
      "on the motor plate of the mount, its pinion on the spur (spur radius 21.75 + pinion about 7 mm), in the big pocket",
      "motor_stripes", axis="x", collide=True, look="motor"),
    X("motor_mount", "base_link", "motor_mount", AL(36, _area["motor_mount"]), (-116.0, -20.0, T + 18.9), "-y", "+z", 36,
      "photo:img06 36 (outline 64.5 x 37.7 mm, 6.50 px/mm); stands across the car at the spur, bearing on the shaft side (img15)",
      "aluminium"),
    P("battery", "base_link", "box", (150, 48, 40), (-17, 35.5, T + 20), 550,
      "assumed: 4S LiPo (the car runs 15.2-16.5 V, 2026-11-23 VESC note), 550 g; between the rails (y 7 and 64, img15) and the "
      "post pairs (x -96 and 62). Not in the photos: placeholder box",
      "battery", collide=True),
    X("battery_rail_inner", "base_link", "rail", AL(8, _area["rail"]), (-24.0, 7.0, T + 3.6), "+y", "+x", 8,
      "photo:img11 8*2 (outline 5.2 x 89.6 mm, 8.05 px/mm); at y 7 and 64, x -64..+17 (img15/img14 in the car frame)", "aluminium"),
    X("battery_rail_outer", "base_link", "rail", AL(8, _area["rail"]), (-24.0, 64.0, T + 3.6), "+y", "+x", 8, "photo:img11 8*2",
      "aluminium"),
    P("post_rl", "base_link", "cyl", (5, 43), (-96, 22.5, T + 21.5), 3, "photo:img12 (5 x 43 mm; 3 g assumed, no mass written); in the slots, img15",
      "aluminium"),
    P("post_rr", "base_link", "cyl", (5, 43), (-96, 50, T + 21.5), 3, "photo:img12", "aluminium"),
    P("post_fl", "base_link", "cyl", (5, 43), (62, 22.5, T + 21.5), 3, "photo:img12; img14", "aluminium"),
    P("post_fr", "base_link", "cyl", (5, 43), (62, 50, T + 21.5), 3, "photo:img12; img14", "aluminium"),
    P("servo", "base_link", "box", (20, 40, 38), (65, -41, T + 19), 60,
      "assumed: standard servo 60 g, between the L brackets (img14, img15); not in the photos: placeholder box", "black_plastic"),
    X("servo_bracket_l", "base_link", "l_bracket", 10, (65, -16, T + 15.2), "+x", "+z", 3,
      "photo:img13 (outline 13 x 30 mm; 3 g assumed); position from img14/img15", "aluminium"),
    X("servo_bracket_r", "base_link", "l_bracket", 10, (65, -66, T + 15.2), "+x", "+z", 3, "photo:img13", "aluminium"),
    P("bellcrank_post_l", "base_link", "cyl", (6, 24), (114, 19, T + 15), 4, "photo:img13 standoffs (2 of 4, 2 g each assumed); "
      "at (114, +-19) in img14", "aluminium"),
    P("bellcrank_post_r", "base_link", "cyl", (6, 24), (114, -19, T + 15), 4, "photo:img13 standoffs", "aluminium"),
    X("h_bracket_l", "base_link", "h_bracket", AL(6, _area["h_bracket"]), (85, 40, T + 3.3), "+x", "+y", 6,
      "photo:img08 6*2 (outline 12.6 x 43.3 mm); where it sits is not in the photos: position assumed (free space, front left)",
      "aluminium"),
    X("h_bracket_r", "base_link", "h_bracket", AL(6, _area["h_bracket"]), (100, 40, T + 3.3), "+x", "+y", 6,
      "photo:img08 6*2; position assumed", "aluminium"),
    P("small_block", "base_link", "box", (12, 6, 6), (FX - 60, 0, T + 3), 1, "photo:img10 1", "aluminium", visual=False),
    X("bellcrank_l", "base_link", "bellcrank_8", AL(8, _area["bellcrank_8"]), (114, 19, T + 30), "+x", "+y", 8,
      "photo:img16 8 (outline 41 x 44 mm, 10.6 px/mm); on the post at (114, 19) on the front diff mount (img14), height assumed",
      "blue_anodized"),
    X("bellcrank_r", "base_link", "bellcrank_12", AL(12, _area["bellcrank_12"]), (114, -19, T + 30), "+x", "+y", 12,
      "photo:img17 12 (outline 61 x 24 mm, 9.92 px/mm); on the post at (114, -19) (img14), height assumed", "blue_anodized"),
    P("vesc", "base_link", "box", (40, 40, 20), (-130, 40, T + 10), 100, "assumed: VESC 6 with wires; placeholder box", "pcb"),
    # sensors and compute: the real car's kit at its mounts (UNICORN_5, relative to the rear axle); none in the photos
    P("upper_deck", "base_link", "box", (240, 120, 3), (-17, 0, T + 44.5), 120,
      "assumed: deck on the four posts (3 mm carbon); placeholder", "carbon"),
    P("nuc", "base_link", "box", (117, 112, 37), (-40, 0, T + 46 + 18.5), 550,
      "assumed: ASUS NUC 14 Pro slim; placeholder box", "black_plastic"),
    P("mid360", "base_link", "cyl", (65, 65), (RX + 300, 0, 225 - 32.5), 265,
      "assumed: Livox Mid-360 (datasheet 265 g) at the UNICORN_5 mount; placeholder", "black_plastic"),
    P("hokuyo", "base_link", "box", (50, 50, 70), (RX + 270, 0, 127 - 20), 130,
      "assumed: Hokuyo UST-10LX (130 g) at the UNICORN_5 laser mount; placeholder", "black_plastic"),
    P("camera", "base_link", "box", (30, 30, 30), (RX + 316, 0, 51), 40,
      "assumed: front camera at the UNICORN_5 mount; placeholder", "black_plastic"),
    P("sensor_tower", "base_link", "box", (14, 60, 160 - (T + 43)), (RX + 312, 0, 0.5 * (160 + T + 43)), 0,
      "visual only: plate from the deck to the Mid-360 (the Hokuyo hangs in front of it)", "carbon"),
    P("wiring", "base_link", "box", (200, 80, 10), (0, 0, T + 8), 80, "assumed: cables, receiver, switches", "black_plastic",
      visual=False),
]

# ── corners: hub (suspension slider), steering (front), wheel ─────────────────────────────────────────────────────────
for c, x, s in (("fl", FX, 1), ("fr", FX, -1), ("rl", RX, 1), ("rr", RX, -1)):
    y = s * _corner_y
    front = c[0] == "f"
    hub_mass = 55.0 if front else 75.0
    arm_len = json.load(open(os.path.join(HERE, "parts", "a_arm.json")))["size_mm"][0]
    PARTS += [
        X(f"{c}_arm", f"{c}_hub", "a_arm", 8.0, (x, s * (40 + 0.5 * arm_len), -22), "+y" if s > 0 else "-y",
          "-x" if s > 0 else "+x", 12.5, "photo:img19 25 (outline 100.7 x 44.5 mm with its two windows, 8.57 px/mm); half of "
          "the mass on the hub, half on the chassis below; 8 mm thick (visual)", "blue_anodized"),
        P(f"{c}_arm_inner", "base_link", "box", (1, 1, 1), (x, s * 40, -22), 12.5, "photo:img19 25 (inner half)",
          "blue_anodized", visual=False),
        P(f"{c}_knuckle", f"{c}_hub", "box", (22, 14, 44), (x, y - s * 18, 0), hub_mass - 12.5 - 12.5,
          "assumed: hub carrier, bearings, axle, dogbone (front: the steering part is on the steering body); not in the "
          "photos: placeholder box", "blue_anodized"),
        P(f"{c}_shock", f"{c}_hub", "cyl", (16, 80), (x + (-8 if front else 8), s * 82, 12), 12.5,
          "assumed: shock 25 g, half here (blue body, gold spring as in img15)", "gold", axis="y", tilt_deg=-s * 40,
          look="shock"),
        P(f"{c}_shock_top", "base_link", "box", (1, 1, 1), (x, s * 50, 40), 12.5, "assumed: shock 25 g, half on the tower",
          "gold", visual=False),
        P(f"{c}_dogbone", f"{c}_hub", "cyl", (8, 0.5 * TRACK - 28 - 18), (x, s * 0.5 * (28 + 0.5 * TRACK - 18), 0), 0,
          "visual only (mass in knuckle)", "steel", axis="y"),
    ]
    if front:
        PARTS.append(P(f"{c}_steer_arm", f"{c}_steering", "box", (18, 10, 30), (x - 14, y - s * 14, 4), 20,
                       "assumed: steering block of the knuckle; placeholder", "blue_anodized"))
    PARTS += [
        P(f"{c}_tire", f"{c}_wheel", "cyl", (2 * WHEEL_RADIUS, WHEEL_WIDTH), (x, y, 0), 123,
          "assumed: UNICORN_5 wheel (123 g, r 52.5 mm, 45 mm wide); not in the photos", "rubber", axis="y", collide=True,
          tire=True, look="wheel", side=s),
    ]

BODIES = {"base_link": (0.0, 0.0, 0.0)}
for c, x, s in (("fl", FX, 1), ("fr", FX, -1), ("rl", RX, 1), ("rr", RX, -1)):
    BODIES[f"{c}_hub"] = (x, s * _corner_y, 0.0)
    if c[0] == "f":
        BODIES[f"{c}_steering"] = (x, s * _corner_y, 0.0)
    BODIES[f"{c}_wheel"] = (x, s * _corner_y, 0.0)

SPEC = dict(wheelbase=WHEELBASE, track=TRACK, front_x=FRONT_X, rear_x=REAR_X, wheel_radius=WHEEL_RADIUS,
            wheel_width=WHEEL_WIDTH, plate_bottom=PLATE_BOTTOM, plate_thickness=PLATE_THICKNESS, plate_rear_end=PLATE_REAR_END,
            plate_outline=PLATE_OUTLINE, steer_limit_deg=STEER_LIMIT_DEG, travel=SUSPENSION_TRAVEL,
            spring=SPRING_N_PER_M, damper=DAMPER_NS_PER_M, materials=MATERIALS, parts=PARTS, bodies=BODIES)


def plate_polygons():
    """Plate outline and holes [mm] in the car frame (outer, [holes]), shifted so the rear end is at PLATE_REAR_END."""
    d = json.load(open(PLATE_OUTLINE))
    dx = PLATE_REAR_END - d["x_range_mm"][0]
    outer = [(x + dx, y) for x, y in d["outer_mm"]]
    holes = [[(x + dx, y) for x, y in h] for h in d["holes_mm"]]
    return outer, holes


if __name__ == "__main__":
    tot = sum(p["mass"] for p in PARTS)
    by = {}
    for p in PARTS:
        by[p["body"]] = by.get(p["body"], 0.0) + p["mass"]
    print(f"total {tot:.0f} g; " + ", ".join(f"{k} {v:.0f}" for k, v in by.items()))
    for kind in ("photo", "derived", "assumed"):
        m = sum(p["mass"] for p in PARTS if p["src"].startswith(kind))
        print(f"  {kind:8s} {m:6.0f} g ({100 * m / tot:.0f} %)")

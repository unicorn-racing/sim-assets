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
the bulkhead). The Traxxas Slash 4x4, whose drivetrain parts these are, has 324 mm.
2026-11-26 check on the full-chassis photos (img20, img21, img34: hub hexes 851-933 px apart) gives 320-345 mm depending on
the height of the hubs above the ruler (the camera's distance is not known; the motor top reads 13 % larger than the plate);
325 is inside that range and stays."""
FRONT_X, REAR_X = 0.5 * WHEELBASE, -0.5 * WHEELBASE
AXLE_OFFSET = 34.4
"""derived: front axle ahead of the plate's front end, rear axle inside the plate's rear end (both 34.4 mm, see WHEELBASE)."""
TRACK = 275.0
"""photo (2026-11-26): hub hexes 255-264 mm apart at the ruler's scale (img20, img21; hubs above the ruler, so a little less),
the wheel's centre plane about 12 mm outboard of the hex; full car on its wheels (img35) 275-283 mm between the tyre
centres. +-15 mm. (2026-11-25: 290 from the arm length.)"""
WHEEL_RADIUS = 60.0
WHEEL_WIDTH = 55.0
"""photo (2026-11-26, img26 wheel 123 g lying flat, img27 tread, img35 on the car): outer diameter 127-133 mm and width 55-63 mm
at the rulers' scale; the tyre stands above the ruler, so the true size is a little smaller: 120 x 55 mm, +-6 mm."""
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
SPRING_N_PER_M = 340.0
DAMPER_NS_PER_M = 15.0
"""assumed: about 3.5 Hz heave per corner for the measured 3.56 kg car (0.70 kg sprung per corner), damping ratio about 0.5.
Not fitted to the real car (the shock's spring rate is not known; shock 44 g, 82 mm eye to eye, img28)."""

# ── colours (UsdPreviewSurface: diffuse, metallic, roughness) ────────────────────────────────────────────────────────
MATERIALS = {
    # UsdPreviewSurface (diffuse, metallic, roughness). Machined aluminium is bead-blasted (matte silver), the blue parts are
    # anodised aluminium (a dyed oxide over the metal). Metallic 0.5 / 0.7, not 1: in Isaac's hall (no environment map, dim
    # lights) fully metallic parts rendered almost black (2026-11-26 replay_v5). Textured ones: TEXTURED below.
    "carbon": ((0.035, 0.035, 0.04), 0.0, 0.35),
    "carbon_edge": ((0.05, 0.05, 0.055), 0.0, 0.6),
    "blue_anodized": ((0.05, 0.27, 0.85), 0.5, 0.33),
    "aluminium": ((0.86, 0.87, 0.88), 0.7, 0.38),
    "black_plastic": ((0.022, 0.022, 0.024), 0.0, 0.55),
    "black_anodized": ((0.03, 0.03, 0.035), 1.0, 0.4),
    "steel": ((0.78, 0.78, 0.80), 1.0, 0.22),
    "rubber": ((0.018, 0.018, 0.018), 0.0, 0.9),
    "rim": ((0.88, 0.88, 0.88), 0.0, 0.45),
    "battery": ((0.10, 0.10, 0.12), 0.0, 0.5),
    "gold": ((1.0, 0.74, 0.30), 1.0, 0.25),
    "pcb": ((0.06, 0.25, 0.10), 0.0, 0.6),
    "pcb_black": ((0.03, 0.03, 0.035), 0.0, 0.45),
    "pcb_gold": ((0.80, 0.62, 0.22), 0.6, 0.4),
    "foam": ((0.04, 0.04, 0.045), 0.0, 0.95),
    "nuc_grey": ((0.10, 0.10, 0.11), 0.6, 0.45),
    "red": ((0.75, 0.04, 0.04), 0.0, 0.5),
    "glass_dark": ((0.01, 0.01, 0.012), 0.0, 0.08),
}
TEXTURED = {
    # name: (albedo, roughness map or constant, normal map or None, metallic); files in tools/carbon/textures/
    "carbon_twill": ("carbon_twill_albedo.png", "carbon_twill_rough.png", "carbon_twill_normal.png", 0.0),
    "carbon_milled": ("carbon_milled_albedo.png", 0.75, None, 0.0),
    "motor_stripes": ("motor_stripes_albedo.png", 0.3, None, 1.0),
    "tire_pins": ("tire_pins_albedo.png", 0.92, "tire_pins_normal.png", 0.0),
}
TWILL_TILE_MM = 24.0
"""One carbon_twill tile = 8 tows of 3 mm (the 2x2 twill of the plate in img01)."""


def P(name, body, shape, size, pos, mass, src, mat, axis="z", visual=True, collide=False, **kw):
    """One part. shape: box (size = x, y, z), cyl (size = diameter, length; axis x|y|z), plate (the outline), extrude (a photo
    outline, X below), seg (a round part between two points, S below)."""
    return dict(name=name, body=body, shape=shape, size=list(size), pos=list(pos), mass=float(mass), src=src, mat=mat,
                axis=axis, visual=visual, collide=collide, **kw)


def X(name, body, outline, thickness, pos, u, v, mass, src, mat, **kw):
    """A flat part from its photo (sim2real scripts/car/part_outline.py -> parts/<outline>.json): the outline with its holes
    extruded by ``thickness`` [mm] (centred on ``pos``). ``u`` / ``v`` are the car axes ("+x", "-y", ...) of the photo's right
    / up directions; the extrusion is along u x v."""
    return P(name, body, "extrude", (thickness,), pos, mass, src, mat, outline=outline, u=u, v=v, **kw)


def S(name, body, d, p0, p1, mass, src, mat, look="rod", **kw):
    """A round part between two points [mm] (shock, link, axle, tube): diameter d; ``look`` rod | shock | link | cvd."""
    mid = [0.5 * (a + b) for a, b in zip(p0, p1)]
    L = math.dist(p0, p1)
    return P(name, body, "seg", (d, L), mid, mass, src, mat, p0=list(p0), p1=list(p1), look=look, **kw)


def AL(mass, area_mm2):
    """Thickness [mm] of an aluminium part (2.70 g/cm^3) of this mass and top-view area."""
    return round(mass / 2.70 * 1000.0 / area_mm2, 2)


T = PLATE_TOP
PB = PLATE_BOTTOM
FX, RX = FRONT_X, REAR_X
_corner_y = 0.5 * TRACK
_area = {k: json.load(open(os.path.join(HERE, "parts", f"{k}.json")))["area_mm2"] for k in
         ("a_arm", "motor_mount", "diff_mount", "h_bracket", "rail", "bellcrank_8", "bellcrank_12", "l_bracket")}
GEARBOX_H = 50.0
"""assumed: gearbox height (top view only in the photos)."""
BULKHEAD_H = 22.0
"""assumed: bulkhead height."""
ARM_Z = PB + 8.5
"""Lower-arm plane (8.5 mm above the plate's underside, from the 2026-11-25 model)."""
SHOCK_TOP_Z = T + 72.0
"""assumed: upper shock eyes on the towers; with the lower eyes on the arms this gives the measured 82 mm eye to eye."""
DECK_Z = T + 44.5
"""Upper deck height on the 43 mm posts (img12)."""

# 2026-11-26 positions along the car from the full-chassis photos: x = 162.5 - (row - row_front_hub) / (row_rear_hub -
# row_front_hub) * 325 (img20: hubs at rows 856 / 1707; img34: 387 / 1320; img35: tyre centres 1364 / 559, front at the
# bottom), sideways from the centre shaft at the scale between the hubs. This keeps the 325 mm wheelbase and is free of the
# unknown camera distance to first order.
PARTS = [
    # ── chassis (body base_link) ─────────────────────────────────────────────────────────────────────────────────────
    P("plate", "base_link", "plate", (0, 0, PLATE_THICKNESS), (0, 0, PB + 0.5 * PLATE_THICKNESS), 175,
      "photo:img01 175 (outline 325.6 x 140.2 mm, the window, round hole, 4 slots, 20 screw holes and 7 milled pockets "
      "from the photo; make_plate.py)", "carbon_twill", collide=True),
    X("front_diff_mount", "base_link", "diff_mount", AL(45, _area["diff_mount"]), (PLATE_FRONT_END + 9, 0, T + 3.2), "+y", "-x", 45,
      "photo:img07 45 (outline 40.4 x 70.0 mm; thickness from mass, aluminium); wide part on the plate's front tab (img14)",
      "aluminium"),
    X("rear_diff_mount", "base_link", "diff_mount", AL(45, _area["diff_mount"]), (-168.0, 0, T + 3.2), "+y", "+x", 45,
      "assumed: the same part as img07; under the rear gearbox, centre from img15 in the car frame (figs/zc_rear.png)", "aluminium"),
    X("front_gearbox", "base_link", "rear_gearbox", GEARBOX_H, (171.5, 0, T + 6.4 + 0.5 * GEARBOX_H), "-y", "+x", 117,
      "derived (2026-11-26): the rolling chassis weighs 1940 g (img34); 1940 minus every other part of it (weighed or "
      "assumed below) leaves 234 g for the two gearbox assemblies (housing, differential, outdrives, bulkhead). Outline: the "
      "rear gearbox (img15); height assumed", "black_plastic", collide=True),
    X("front_bulkhead", "base_link", "front_bulkhead", BULKHEAD_H, (163.0, 0, PB + 18.5), "+y", "-x", 0,
      "photo:img14 outline 94 x 20 mm (mass inside front_gearbox); height assumed", "blue_anodized"),
    X("rear_gearbox", "base_link", "rear_gearbox", GEARBOX_H, (-174.7, 0, T + 6.4 + 0.5 * GEARBOX_H), "+y", "-x", 117,
      "derived: as front_gearbox; outline and centre (x -174.7) from img15 (37.8 x 49.4 mm)", "black_plastic", collide=True),
    X("rear_bulkhead", "base_link", "rear_bulkhead", BULKHEAD_H, (-158.8, 0, PB + 18.5), "+y", "-x", 0,
      "photo:img15 outline 122 x 29 mm with the arm-mount wings (mass inside rear_gearbox)", "blue_anodized"),
    P("spur_gear", "base_link", "cyl", (43.5, 8), (-140.5, 0, PB + 26.5), 40,
      "photo:img15 43.5 mm; img20 row 1650 -> x -140.5 (2026-11-26); 40 g with the slipper: assumed", "steel", axis="x",
      look="gear", teeth=70),
    P("center_shaft", "base_link", "cyl", (8, 229), (2.0, -2.0, PB + 26.5), 26,
      "photo:img03 26 (229 mm, 5.19 px/mm)", "blue_anodized", axis="x", look="shaft"),
    P("motor", "base_link", "cyl", (37, 70), (-86.0, -28.3, T + 18.5), 303,
      "photo:img04 303 (Hobbywing EZRUN 3665 3200KV, 37 x 70 mm with the end bell); img20 rows 1411-1602 -> x -49 .. -122, "
      "28 mm right of the shaft (2026-11-26)", "motor_stripes", axis="x", collide=True, look="motor"),
    X("motor_mount", "base_link", "motor_mount", AL(36, _area["motor_mount"]), (-129.0, -20.0, T + 18.9), "-y", "+z", 36,
      "photo:img06 36 (outline 64.5 x 37.7 mm); stands across the car behind the motor, img20 row 1620 -> x -129", "aluminium"),
    X("battery_rail_inner", "base_link", "rail", AL(8, _area["rail"]), (-24.0, 7.0, T + 3.6), "+y", "+x", 8,
      "photo:img11 8*2 (outline 5.2 x 89.6 mm, 8.05 px/mm); at y 7 and 64, x -64..+17 (img15/img14 in the car frame)", "aluminium"),
    X("battery_rail_outer", "base_link", "rail", AL(8, _area["rail"]), (-24.0, 64.0, T + 3.6), "+y", "+x", 8, "photo:img11 8*2",
      "aluminium"),
    P("post_rl", "base_link", "cyl", (5, 43), (-96, 22.5, T + 21.5), 3, "photo:img12 (5 x 43 mm; 3 g assumed); in the slots, img15",
      "aluminium"),
    P("post_rr", "base_link", "cyl", (5, 43), (-96, 50, T + 21.5), 3, "photo:img12", "aluminium"),
    P("post_fl", "base_link", "cyl", (5, 43), (62, 22.5, T + 21.5), 3, "photo:img12; img14", "aluminium"),
    P("post_fr", "base_link", "cyl", (5, 43), (62, 50, T + 21.5), 3, "photo:img12; img14", "aluminium"),
    P("servo", "base_link", "box", (40, 20, 38), (44.5, -41, T + 19), 65,
      "assumed 65 g (Highest HV brushless standard servo, 40 x 20 x 38 mm, seen in img20/img34, not weighed); "
      "img20 row 1165 -> x 44.5, 41 mm right (2026-11-26)", "black_plastic", look="servo"),
    X("servo_bracket_l", "base_link", "l_bracket", 10, (44.5, -16, T + 15.2), "+x", "+z", 3,
      "photo:img13 (outline 13 x 30 mm; 3 g assumed); beside the servo", "aluminium"),
    X("servo_bracket_r", "base_link", "l_bracket", 10, (44.5, -66, T + 15.2), "+x", "+z", 3, "photo:img13", "aluminium"),
    P("bellcrank_post_l", "base_link", "cyl", (6, 24), (114, 19, T + 15), 4, "photo:img13 standoffs (2 of 4, 2 g each assumed); "
      "at (114, +-19) in img14", "aluminium"),
    P("bellcrank_post_r", "base_link", "cyl", (6, 24), (114, -19, T + 15), 4, "photo:img13 standoffs", "aluminium"),
    X("h_bracket_l", "base_link", "h_bracket", AL(6, _area["h_bracket"]), (85, 40, T + 3.3), "+x", "+y", 6,
      "photo:img08 6*2 (outline 12.6 x 43.3 mm); where it sits is not in the photos: position assumed", "aluminium"),
    X("h_bracket_r", "base_link", "h_bracket", AL(6, _area["h_bracket"]), (100, 40, T + 3.3), "+x", "+y", 6,
      "photo:img08 6*2; position assumed", "aluminium"),
    P("small_block", "base_link", "box", (12, 6, 6), (FX - 60, 0, T + 3), 1, "photo:img10 1", "aluminium", visual=False),
    X("bellcrank_l", "base_link", "bellcrank_8", AL(8, _area["bellcrank_8"]), (114, 19, T + 30), "+x", "+y", 8,
      "photo:img16 8 (outline 41 x 44 mm); on the post at (114, 19) (img14), height assumed", "blue_anodized"),
    X("bellcrank_r", "base_link", "bellcrank_12", AL(12, _area["bellcrank_12"]), (114, -19, T + 30), "+x", "+y", 12,
      "photo:img17 12 (outline 61 x 24 mm); on the post at (114, -19) (img14), height assumed", "blue_anodized"),
    P("vesc", "base_link", "box", (75, 73, 14), (-5.7, -55, T + 47), 223,
      "photo:img29 223 (Trampa VESC 6 MkVI HP board 75 x 73 mm, 6.9 px/mm); on the servo side of the upper deck, img34 "
      "(2026-11-26)", "pcb_black", look="pcb"),
    P("power_board", "base_link", "box", (60, 37, 8), (40.6, 46, T + 12), 34,
      "photo:img31 34 (Matek power board 60 x 37 mm); left of the shaft, img34", "pcb_gold", look="pcb"),
    X("center_deck", "base_link", "center_deck", 2.5, (9.0, 0, T + 33), "+x", "+y", 25,
      "photo:img23/img34 (the narrow carbon top deck over the shaft with oval holes, 29 x 250 mm, x -116 .. 134 in img34); "
      "25 g and its height assumed", "carbon_twill"),
    X("front_bumper", "base_link", "front_bumper", 18, (205.0, 0, PB + 12), "+x", "+y", 45,
      "photo:img20/img34 (Traxxas bumper ahead of the front axle, about 140 x 50 mm, x 183 .. 253 with its foam); 45 g assumed",
      "black_plastic", collide=True),
    P("bumper_foam", "base_link", "box", (12, 176, 22), (246.0, 0, PB + 13), 0, "photo:img20 (foam in front of the bumper)",
      "foam"),
    # rear bumper cage (tube frame), img21 rows 1215-1470 -> x -173 .. -269, 50 -> 160 mm wide; rising height assumed
    S("cage_side_l", "base_link", 7, (-170, 25, T + 10), (-268, 80, T + 55), 15, "assumed 55 g for the cage (img21/img24)",
      "black_plastic", look="rod"),
    S("cage_side_r", "base_link", 7, (-170, -25, T + 10), (-268, -80, T + 55), 15, "assumed", "black_plastic", look="rod"),
    S("cage_end", "base_link", 7, (-268, 82, T + 55), (-268, -82, T + 55), 10, "assumed", "black_plastic", look="rod"),
    S("cage_mid", "base_link", 7, (-215, 52, T + 31), (-215, -52, T + 31), 8, "assumed", "black_plastic", look="rod"),
    S("cage_diag_l", "base_link", 6, (-215, 52, T + 31), (-268, 0, T + 55), 4, "assumed", "black_plastic", look="rod"),
    S("cage_diag_r", "base_link", 6, (-215, -52, T + 31), (-268, 0, T + 55), 3, "assumed", "black_plastic", look="rod"),
    P("front_shock_tower", "base_link", "box", (6, 140, SHOCK_TOP_Z + 6 - (T + 6.4 + GEARBOX_H)), (FX - 6, 0,
      0.5 * (SHOCK_TOP_Z + 6 + T + 6.4 + GEARBOX_H)), 0, "photo:img25/img34 (blue shock tower on the gearbox; shape and size "
      "assumed, mass in the gearbox assembly)", "blue_anodized"),
    P("rear_shock_tower", "base_link", "box", (6, 140, SHOCK_TOP_Z + 6 - (T + 6.4 + GEARBOX_H)), (RX + 6, 0,
      0.5 * (SHOCK_TOP_Z + 6 + T + 6.4 + GEARBOX_H)), 0, "photo:img24/img34 (as the front one)", "blue_anodized"),
    P("wiring", "base_link", "box", (200, 80, 10), (0, 0, T + 8), 30, "assumed: cables, switch", "black_plastic", visual=False),
    # payload on the full car (img35, 3560 g): 3560 - 1940 (rolling chassis) - 4 x 123 (wheels) = 1128 g for these
    P("battery", "base_link", "box", (150, 48, 40), (-17, 35.5, T + 20), 500,
      "derived/assumed: 1128 g of payload (3560 - 1940 - 492) shared as battery 500, NUC 450, lidar 130, deck 40, receiver 8; "
      "the battery is not visible in img35 (under the NUC deck), placed between the rails", "battery", collide=True),
    P("nuc_deck", "base_link", "box", (130, 125, 3), (-71, 0, DECK_Z), 40, "assumed (carries the NUC, img35)", "carbon"),
    P("nuc", "base_link", "box", (117, 112, 37), (-71, 0, DECK_Z + 1.5 + 18.5), 450,
      "photo:img35 (mini PC 117 x 112 mm seen from above, centre 92 mm ahead of the rear axle); 450 g assumed (see battery)",
      "nuc_grey", look="nuc"),
    P("lidar_bracket", "base_link", "box", (40, 46, 8.4), (136.7, 0, T + 6.4 + GEARBOX_H + 4.2), 0,
      "assumed: carbon bracket on top of the front gearbox carrying the lidar (img35 shows the lidar there, not its mount)",
      "carbon"),
    P("lidar", "base_link", "box", (50, 50, 70), (136.7, 0, T + 6.4 + GEARBOX_H + 8.4 + 35), 130,
      "photo:img35 (round sensor head 38 mm across, 299 mm ahead of the rear axle on the centre line); Hokuyo UST-10LX "
      "130 g assumed; sits on a bracket on the front gearbox (height assumed)", "black_plastic", look="lidar"),
    P("receiver", "base_link", "box", (22, 12, 5), (-24.8, 35, DECK_Z + 40), 8, "photo:img35 (receiver with T antenna)",
      "pcb_black"),
]

# ── corners: hub (suspension slider), steering (front), wheel ─────────────────────────────────────────────────────────
_arm_len = json.load(open(os.path.join(HERE, "parts", "a_arm.json")))["size_mm"][0]
for c, x, s in (("fl", FX, 1), ("fr", FX, -1), ("rl", RX, 1), ("rr", RX, -1)):
    y = s * _corner_y
    front = c[0] == "f"
    PARTS += [
        X(f"{c}_arm", f"{c}_hub", "a_arm", 8.0, (x, s * (40 + 0.5 * _arm_len), ARM_Z), "+y" if s > 0 else "-y",
          "-x" if s > 0 else "+x", 12.5, "photo:img19 25 (outline 100.7 x 44.5 mm with its two windows); half of the mass on "
          "the hub, half on the chassis; 8 mm thick (visual)", "blue_anodized"),
        P(f"{c}_arm_inner", "base_link", "box", (1, 1, 1), (x, s * 40, ARM_Z), 12.5, "photo:img19 25 (inner half)",
          "blue_anodized", visual=False),
        P(f"{c}_carrier", f"{c}_hub", "box", (24, 16, 46), (x, y - s * 22, 0), 12.0 if front else 22.0,
          "assumed: hub carrier and bearings 22 g per corner (front: 10 g of it on the steering block); shape from img25", 
          "blue_anodized", look="carrier"),
        S(f"{c}_cvd", f"{c}_hub", 10, (x, s * 30, 0), (x, y - s * 30, 0), 9,
          "assumed: CVD axle 18 g, half on the hub, half on the chassis; black boots (img20)", "black_plastic", look="cvd"),
        P(f"{c}_cvd_inner", "base_link", "box", (1, 1, 1), (x, s * 30, 0), 9, "assumed (inner half of the CVD)",
          "black_plastic", visual=False),
        # shock: lower eye on the arm, upper eye on the tower; 82 mm eye to eye (img28); half the mass each side
        S(f"{c}_shock", "base_link", 21, (x + (-6 if front else 6), s * 62, SHOCK_TOP_Z), (x, s * 108, ARM_Z), 22,
          "photo:img28 44 (82 mm eye to eye, 14 mm body, 21 mm spring); the upper half on the chassis", "blue_anodized",
          look="shock"),
        P(f"{c}_shock_low", f"{c}_hub", "box", (1, 1, 1), (x, s * 108, ARM_Z), 22, "photo:img28 44 (lower half on the hub)",
          "gold", visual=False),
        S(f"{c}_camber_link", "base_link", 5, (x, s * 35, T + 52), (x, y - s * 20, 22), 8,
          "photo:img22 8 (turnbuckle 83 mm with rod ends); upper link from the tower to the hub top, img25/img34", "steel",
          look="link"),
    ]
    if front:
        PARTS.append(P(f"{c}_steer_arm", f"{c}_steering", "box", (18, 12, 26), (x - 16, y - s * 16, 6), 10,
                       "assumed: steering block of the hub carrier (10 g)", "blue_anodized"))
        PARTS.append(S(f"{c}_tie_rod", "base_link", 5, (FX - 34, s * 30, T + 30), (x - 22, y - s * 18, 8), 8,
                       "photo:img22 8 (the same turnbuckle); from the bellcrank to the steering block, img25", "steel",
                       look="link"))
    PARTS += [
        P(f"{c}_tire", f"{c}_wheel", "cyl", (2 * WHEEL_RADIUS, WHEEL_WIDTH), (x, y, 0), 123,
          "photo:img26 123 (wheel with tyre; 120 x 55 mm, pin tread as img27)", "rubber", axis="y", collide=True,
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

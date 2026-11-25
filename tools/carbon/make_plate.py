"""Plate layers and procedural textures for the carbon-plate car (run before build_visuals.py; python with shapely, numpy, PIL).

    python tools/carbon/make_plate.py

- plate_geometry.json: two slabs as polygons with holes, car frame mm. "lower" = outline minus the through holes (window,
  round hole, slots, screw holes), from the plate's underside to the pocket floor; "upper" = the same minus the milled
  pockets (plate_features.json), from the pocket floor to the top. Pockets that reach the plate's edge are cut open there.
- textures/ (next to this script, copied by build_visuals.py): carbon_twill_{albedo,normal,rough}.png (2x2 twill, 3 mm tows,
  one tile = 24 mm), carbon_milled_albedo.png (the matte grey of a milled pocket floor), motor_stripes_albedo.png (the EZRUN
  3665 can: black anodised with diagonal bright stripes, as in img04).
"""
import json
import math
import os

import numpy as np
from PIL import Image
from shapely.geometry import Point, Polygon, box
from shapely.ops import unary_union

import carbon_spec as cs

HERE = cs.HERE
TEX = os.path.join(HERE, "textures")
os.makedirs(TEX, exist_ok=True)


def rrect(x0, x1, y0, y1, r):
    return box(x0 + r, y0 + r, x1 - r, y1 - r).buffer(r, resolution=6)


def polys(geom):
    out = []
    for g in getattr(geom, "geoms", [geom]):
        if g.area < 1.0:
            continue
        g = g.simplify(0.05)
        out.append([list(map(list, np.round(np.array(g.exterior.coords)[:-1], 3)))] +
                   [list(map(list, np.round(np.array(i.coords)[:-1], 3))) for i in g.interiors])
    return out


def plate():
    outer, holes = cs.plate_polygons()
    f = json.load(open(os.path.join(HERE, "plate_features.json")))
    dx = cs.PLATE_REAR_END - json.load(open(cs.PLATE_OUTLINE))["x_range_mm"][0]   # same shift as the outline
    r = f["corner_radius_mm"]
    P = Polygon(outer)
    through = [Polygon(h) for h in holes]
    through += [rrect(x0 + dx, x1 + dx, y0, y1, 1.9) for x0, x1, y0, y1 in f["slots"].values()]
    through += [Point(x + dx, y).buffer(rr, resolution=8) for x, y, rr in f["holes"]]
    lower = P.difference(unary_union(through))
    pockets = unary_union([rrect(x0 + dx, x1 + dx, y0, y1, r) for x0, x1, y0, y1 in f["pockets"].values()])
    upper = lower.difference(pockets)
    out = {"pocket_depth_mm": f["pocket_depth_mm"], "lower": polys(lower), "upper": polys(upper),
           "area_lower_mm2": round(lower.area, 1), "area_upper_mm2": round(upper.area, 1)}
    json.dump(out, open(os.path.join(HERE, "plate_geometry.json"), "w"))
    print("plate:", len(out["lower"]), "lower polygon(s),", len(out["upper"]), "upper; areas", out["area_lower_mm2"],
          out["area_upper_mm2"])


def twill(n=1024, tows=8, seed=3):
    """2x2 twill: tow (i, j) runs along u if (i + j) % 4 < 2 else along v. Per tow a lengthwise sheen and a crowned cross
    section (normal map). Returns albedo, normal, roughness (uint8 images)."""
    rng = np.random.default_rng(seed)
    t = n // tows
    yy, xx = np.mgrid[0:n, 0:n]
    i, j = xx // t, yy // t
    fu, fv = (xx % t) / t, (yy % t) / t
    along_u = ((i + j) % 4) < 2
    across = np.where(along_u, fv, fu)          # position across the tow 0..1
    along = np.where(along_u, fu, fv)
    crown = np.sin(np.pi * across)              # height across the tow
    # fibre streaks along the tow
    streak = rng.normal(0, 1, (n, n))
    k = np.ones(25) / 25
    su = np.apply_along_axis(lambda r: np.convolve(r, k, "same"), 1, streak)
    sv = np.apply_along_axis(lambda c: np.convolve(c, k, "same"), 0, streak)
    fib = np.where(along_u, su, sv)
    base = 0.045 + 0.025 * crown + 0.006 * fib + 0.012 * np.where(along_u, 1.0, 0.0)
    alb = np.clip(base, 0, 1)
    # normal: gradient of the crown across the tow
    d = np.pi * np.cos(np.pi * across) * 0.35
    nx = np.where(along_u, 0.0, -d); ny = np.where(along_u, -d, 0.0)
    nz = np.ones_like(nx)
    L = np.sqrt(nx ** 2 + ny ** 2 + nz ** 2)
    nrm = np.stack([nx / L, ny / L, nz / L], -1) * 0.5 + 0.5
    rough = np.clip(0.28 + 0.06 * (1 - crown) + 0.02 * fib, 0, 1)
    to8 = lambda a: (np.clip(a, 0, 1) * 255).astype(np.uint8)   # noqa: E731
    srgb = np.power(alb, 1 / 2.2)
    return to8(np.stack([srgb] * 3, -1)), to8(nrm), to8(rough)


def textures():
    a, nm, r = twill()
    Image.fromarray(a).save(os.path.join(TEX, "carbon_twill_albedo.png"))
    Image.fromarray(nm).save(os.path.join(TEX, "carbon_twill_normal.png"))
    Image.fromarray(r).save(os.path.join(TEX, "carbon_twill_rough.png"))
    rng = np.random.default_rng(5)
    milled = 0.30 + 0.02 * rng.normal(0, 1, (512, 512))
    yy, xx = np.mgrid[0:512, 0:512]
    milled += 0.015 * np.sin(2 * np.pi * yy / 6.0)       # tool-path lines
    Image.fromarray((np.clip(np.power(np.clip(milled, 0, 1), 1 / 2.2), 0, 1) * 255).astype(np.uint8)).convert("RGB").save(
        os.path.join(TEX, "carbon_milled_albedo.png"))
    # motor can: u around (0..1), v along the axis; stripes at 40 deg, 9 across the half circumference
    W, H = 1024, 512
    yy, xx = np.mgrid[0:H, 0:W]
    phase = (xx / W * 18 + yy / H * 18 * math.tan(math.radians(40)) * (H / W) * 2) % 1.0
    stripe = (phase < 0.32).astype(float)
    band = (yy > H * 0.16) & (yy < H * 0.86)               # stripes only on the can's middle band (ends plain black)
    img = np.where(band & (stripe > 0), 0.80, 0.035)
    Image.fromarray((np.power(img, 1 / 2.2) * 255).astype(np.uint8)).convert("RGB").save(os.path.join(TEX, "motor_stripes_albedo.png"))
    print("textures in", TEX)


if __name__ == "__main__":
    plate()
    textures()

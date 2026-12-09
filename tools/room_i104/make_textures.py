"""Procedural textures of room I104 (python with numpy + PIL): textures/ next to this script.

    python tools/room_i104/make_textures.py

floor_epoxy_{albedo,rough}.png: the grey epoxy floor of the frames (light grey, fine speckle, soft wear patches, a faint
sheen variation), one tile = 4 m. wall_paint_albedo.png: off-white paint with a faint roller texture, one tile = 2 m.
duct_alu_{albedo,rough}.png: flexible aluminium duct, 16 ribs per 0.5 m tile along the duct. cardboard_albedo.png: brown
board, one tile = 0.5 m. Colours are estimates from the bag's frames (auto exposure, no grey card): not measured albedo.
"""
import os

import numpy as np
from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "textures")
os.makedirs(OUT, exist_ok=True)
rng = np.random.default_rng(104)


def smooth_noise(n, scale, octaves=4):
    """Tileable value noise: sum of upsampled random grids (wrap)."""
    acc = np.zeros((n, n))
    amp, tot = 1.0, 0.0
    for o in range(octaves):
        g = max(2, int(n / scale * 2 ** o))
        r = rng.random((g, g))
        img = Image.fromarray((r * 255).astype(np.uint8)).resize((n, n), Image.BICUBIC)
        a = np.asarray(img, float) / 255
        acc += amp * a; tot += amp; amp *= 0.5
    return acc / tot


def to_srgb8(x):
    return (np.clip(np.power(np.clip(x, 0, 1), 1 / 2.2), 0, 1) * 255).astype(np.uint8)


n = 2048
base = 0.45 + 0.04 * (smooth_noise(n, 256) - 0.5) + 0.03 * (smooth_noise(n, 48) - 0.5)
speck = rng.random((n, n))
base += 0.05 * (speck > 0.996) - 0.04 * (speck < 0.003)
alb = np.stack([base * 0.98, base * 1.0, base * 1.02], -1)
Image.fromarray(to_srgb8(alb)).save(os.path.join(OUT, "floor_epoxy_albedo.png"))
rough = 0.55 + 0.15 * smooth_noise(n, 300) + 0.05 * (smooth_noise(n, 40) - 0.5)
Image.fromarray((np.clip(rough, 0, 1) * 255).astype(np.uint8)).save(os.path.join(OUT, "floor_epoxy_rough.png"))
m = 1024
wall = 0.72 + 0.015 * (smooth_noise(m, 64) - 0.5) + 0.01 * (smooth_noise(m, 8) - 0.5)
Image.fromarray(to_srgb8(np.stack([wall * 1.0, wall * 0.99, wall * 0.96], -1))).save(os.path.join(OUT, "wall_paint_albedo.png"))
# flexible aluminium duct: ribs across u (one tile = 0.5 m of duct, 16 ribs, 31 mm pitch), v round the tube
u = np.linspace(0, 1, 1024, endpoint=False)[None, :]
v = np.linspace(0, 1, 256, endpoint=False)[:, None]
rib = 0.5 + 0.5 * np.cos(2 * np.pi * 16 * u)                 # 1 on the crest, 0 in the fold
crease = np.exp(-((((u * 16) % 1) - 0.5) / 0.04) ** 2)        # dark line in the fold
wob = 0.02 * (smooth_noise(1024, 128)[:256, :] - 0.5)
alu = 0.60 + 0.22 * rib - 0.25 * crease + wob + 0.0 * v
Image.fromarray(to_srgb8(np.stack([alu * 0.98, alu * 0.99, alu * 1.0], -1))).save(os.path.join(OUT, "duct_alu_albedo.png"))
Image.fromarray((np.clip(0.30 + 0.25 * (1 - rib) + 0.0 * v, 0, 1) * 255).astype(np.uint8)).save(os.path.join(OUT, "duct_alu_rough.png"))
# cardboard: one tile = 0.5 m, fibre noise and faint flutes
k = 512
cb = 0.50 + 0.05 * (smooth_noise(k, 64) - 0.5) + 0.03 * (smooth_noise(k, 6) - 0.5)
cb += 0.015 * np.cos(2 * np.pi * 60 * np.linspace(0, 1, k))[None, :]
Image.fromarray(to_srgb8(np.stack([cb * 1.10, cb * 0.80, cb * 0.50], -1) ** 1.0)).save(os.path.join(OUT, "cardboard_albedo.png"))
print("textures in", OUT)

"""Prepare a face photo for build_mpfb_avatar.py: paint out the glasses' frame, measure the skin colour.

    python tools/people/prep_face_photo.py --spec <spec.json> [--band-px 40] [--thresh 14]

For each photo in the spec with "glasses_px" (polylines in photo pixels: r_rim, l_rim closed, bridge, pads, r_temple,
l_temple open; drawn by hand, a few px off), the frame is found as the thin bright or dark lines (grey differs from its
21-px median by > --thresh) inside a --band-px band around those polylines, grown a little, and filled from around
(OpenCV Telea inpainting); writes
<photo>_noglasses.png next to the photo and puts it into the spec as "file_clean". The 3-D frame is then built from the
same polylines, so the painted-out frame and the modelled one are the same. "skin_px": boxes [x0, y0, x1, y1] of plain
cheek skin; their median colour (sRGB) goes into the spec's colours_srgb.skin. Needs numpy + OpenCV (not Blender).
"""
import argparse
import json
import os

import cv2
import numpy as np


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--spec", required=True); ap.add_argument("--band-px", type=int, default=40)
    ap.add_argument("--thresh", type=float, default=14.0, help="grey difference to the 21-px median that marks a line")
    a = ap.parse_args()
    spec = json.load(open(a.spec))
    for ph in spec.get("photos", []):
        img = cv2.imread(ph["file"])
        if "glasses_px" in ph:
            band = np.zeros(img.shape[:2], np.uint8)
            for name, pl in ph["glasses_px"].items():
                pts = np.array(pl, np.int32).reshape(-1, 1, 2)
                cv2.polylines(band, [pts], name.endswith("rim"), 255, a.band_px)
            # thin bright or dark lines (the metal frame, its reflections) inside the band around the hand-drawn lines
            g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY).astype(np.float32)
            med = cv2.medianBlur(g.astype(np.uint8), 21).astype(np.float32)
            thin = (np.abs(g - med) > a.thresh).astype(np.uint8) * 255
            mask = cv2.dilate(thin & band, np.ones((5, 5), np.uint8))
            mask |= cv2.dilate(band, np.ones((1, 1), np.uint8)) & cv2.dilate(thin, np.ones((9, 9), np.uint8))
            clean = cv2.inpaint(img, mask, 9, cv2.INPAINT_TELEA)
            out = os.path.splitext(ph["file"])[0] + "_noglasses.png"
            cv2.imwrite(out, clean)
            ph["file_clean"] = out
            print("wrote", out, "mask px", int((mask > 0).sum()))
        if "skin_px" in ph:
            px = np.vstack([img[y0:y1, x0:x1].reshape(-1, 3) for x0, y0, x1, y1 in ph["skin_px"]])
            med = np.median(px, axis=0)[::-1] / 255.0
            spec["colours_srgb"]["skin"] = [round(float(v), 3) for v in med]
            print("skin sRGB", spec["colours_srgb"]["skin"])
    json.dump(spec, open(a.spec, "w"), indent=1)


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""Rebuild car/devices/mid360/patterns/mid360-real-centr.csv from Livox's MIT-licensed scan pattern.

    python3 tools/make_mid360_pattern.py <mid360.csv from Livox-SDK/livox_laser_simulation> [out.csv]

Source: https://github.com/Livox-SDK/livox_laser_simulation , file scan_mode/mid360.csv (MIT, "Copyright (c) 2021 livox";
the licence text is car/devices/mid360/patterns/LICENSE.livox). sha256 of the file used (2026-11-24):
aa1fc08b6a4400608dbd6ee832b7ea3a9c3c37197e734f60f58fe5abf762269a.

The only change: every azimuth minus 180 deg (so that azimuth 0 is the sensor's forward direction in the simulator's frame),
all numbers written with 8 decimals. The output is byte-identical to the file in this repository (checked 2026-11-24).
The same file was published, without a licence, in github.com/fratopa/Mid360_simulation_plugin (scan_mode/); this repo's
copy is the Livox data under Livox's MIT licence.
"""
import hashlib
import sys

src = sys.argv[1]
dst = sys.argv[2] if len(sys.argv) > 2 else "car/devices/mid360/patterns/mid360-real-centr.csv"
lines = open(src).read().splitlines()
out = [lines[0]]
for line in lines[1:]:
    t, az, zen = line.split(",")
    out.append(f"{t},{float(az) - 180.0:.8f},{float(zen):.8f}")
data = ("\n".join(out) + "\n").encode()
open(dst, "wb").write(data)
print(dst, len(out) - 1, "rays, sha256", hashlib.sha256(data).hexdigest())

#!/usr/bin/env python3
"""Bake each Fusion part's placement into its exported STL, so every mesh is in the robot frame.

Fusion's STL export of an occurrence writes the geometry in the PART's own coordinates (the assembly position is only kept when
the part's placement happens to be the identity). Parts placed by a joint (the top arm, wrist, hand, jaws, lower gripper) come out
displaced or rotated. The manifest.json written by the Fusion export script records each part's transform; this applies it.

    python tools/bake_cad_meshes.py src/br_gz/meshes/cad_v9

Idempotent: a part is marked `"baked": true` in the manifest and is not transformed twice.
Units: the STL files are in millimetres (Fusion's export), the transform origin is in centimetres (Fusion's internal unit).
"""
import json
import os
import struct
import sys

import numpy as np

DT = np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])


def read_stl(path):
    data = open(path, "rb").read()
    n = struct.unpack("<I", data[80:84])[0]
    assert 84 + 50 * n == len(data), "%s is not a binary STL" % path
    return data[:80], np.frombuffer(data[84:], dtype=DT, count=n).copy()


def write_stl(path, header, rec):
    with open(path, "wb") as f:
        f.write(header[:80].ljust(80, b" "))
        f.write(struct.pack("<I", len(rec)))
        f.write(rec.tobytes())


def main(base):
    mpath = os.path.join(base, "manifest.json")
    man = json.load(open(mpath))
    worst = 0.0
    for p in man["parts"]:
        t = p.get("transform_cm")
        path = os.path.join(base, p["file"])
        header, rec = read_stl(path)
        if t is not None and not p.get("baked"):
            R = np.array([t["x"], t["y"], t["z"]], dtype=float)          # rows are the part's axes in the robot frame
            o = np.array(t["origin"], dtype=float) * 10.0                # cm -> mm
            v = rec["v"].astype(float) @ R + o                           # v' = vx*X + vy*Y + vz*Z + origin
            n = rec["n"].astype(float) @ R
            rec["v"] = v.astype(np.float32)
            rec["n"] = n.astype(np.float32)
            write_stl(path, header, rec)
            p["baked"] = True
        pts = rec["v"].reshape(-1, 3).astype(float)
        lo, hi = pts.min(0), pts.max(0)
        fb = p["bbox_mm"]
        err = max(max(abs(lo[i] - fb[i]) for i in range(3)), max(abs(hi[i] - fb[3 + i]) for i in range(3)))
        p["bbox_error_mm"] = round(err, 2)
        worst = max(worst, err)
        flag = "" if err < 4.0 else "   <-- still off"
        print("%-22s %-10s baked=%-5s max bbox error vs Fusion %.2f mm%s" % (p["name"][:22], p["link"], p.get("baked", False), err, flag))
    json.dump(man, open(mpath, "w"), indent=1)
    print("worst bounding-box error over all parts: %.2f mm" % worst)
    return 0 if worst < 4.0 else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1]))

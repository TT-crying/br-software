#!/usr/bin/env python3
"""Cross-check exported CAD meshes against Fusion: the mesh's volume centroid must sit on the part's centre of mass.

Note: Fusion's centre of mass of a component is in the component's own coordinates, so it is placed with the part's transform
first. A bounding box comparison is not enough for rotated parts (Fusion's axis-aligned box of a rotated part is looser than the mesh's),
the centre of mass is: it is independent of the box and sensitive to any wrong placement.

    python tools/check_cad_meshes.py src/br_gz/meshes/cad_v9
"""
import json
import os
import struct
import sys

import numpy as np

DT = np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])


def volume_centroid(v):
    """Centroid of the volume enclosed by a triangle mesh (signed tetrahedra against the origin)."""
    a, b, c = v[:, 0], v[:, 1], v[:, 2]
    vol = np.einsum("ij,ij->i", a, np.cross(b, c)) / 6.0
    cen = (a + b + c) / 4.0
    tot = vol.sum()
    return (cen * vol[:, None]).sum(0) / tot, tot


def main(base):
    man = json.load(open(os.path.join(base, "manifest.json")))
    worst, rows = 0.0, []
    for p in man["parts"]:
        data = open(os.path.join(base, p["file"]), "rb").read()
        n = struct.unpack("<I", data[80:84])[0]
        v = np.frombuffer(data[84:], dtype=DT, count=n)["v"].astype(float)
        c, vol = volume_centroid(v)
        com = np.array(p["com_mm"], dtype=float)
        t = p.get("transform_cm")
        if t is not None:      # Fusion reports a component's centre of mass in the COMPONENT's coordinates: place it like the mesh
            R = np.array([t["x"], t["y"], t["z"]], dtype=float)
            com = com @ R + np.array(t["origin"], dtype=float) * 10.0
        d = float(np.linalg.norm(c - com))
        size = float(np.linalg.norm(np.array(p["bbox_mm"][3:]) - np.array(p["bbox_mm"][:3])))
        rows.append((p["name"], d, size))
        worst = max(worst, d)
        print("%-22s mesh centroid (%7.1f %7.1f %7.1f)  Fusion COM (%7.1f %7.1f %7.1f)  distance %6.1f mm  (part is %4.0f mm across)"
              % (p["name"][:22], c[0], c[1], c[2], com[0], com[1], com[2], d, size))
    print("worst centroid-to-COM distance: %.1f mm" % worst)


if __name__ == "__main__":
    main(sys.argv[1])

"""Convex hulls of the Panda's collision meshes.

MoveIt's Panda collision meshes are convex (each one's volume equals its
hull's to 0.03 %), so the hull of each mesh is that mesh as a solid. Prints
`assets/panda_hulls.txt`: the hull vertices in each URDF link's frame (the
hand's two fingers closed, MoveIt's default). Needs scipy.

python3.12 fit_hulls.py [MESH_DIR] > ../../assets/panda_hulls.txt
"""
import math
import sys

import numpy as np
from scipy.spatial import ConvexHull

from fit_capsules import MESHES, rot_z, stl


def main():
    meshes = [(f"panda_link{k}", stl(f"{MESHES}/link{k}.stl")) for k in range(8)]
    finger = stl(f"{MESHES}/finger.stl")
    meshes += [
        ("panda_hand", stl(f"{MESHES}/hand.stl")),
        ("panda_hand", finger + [0, 0, 0.0584]),
        ("panda_hand", rot_z(finger.reshape(-1, 3), math.pi).reshape(-1, 3, 3) + [0, 0, 0.0584]),
    ]
    print("# Convex hulls of the collision meshes of moveit_resources_panda_description")
    print("# (BSD; meshes from Franka Emika, Apache-2.0), from bench/moveit/fit_hulls.py.")
    print("# `hull LINK` starts a hull; each following line `x y z` is a vertex (m) in LINK's")
    print("# URDF frame, each line `f i j k` a triangle of its surface (vertex indices).")
    for name, tris in meshes:
        pts = tris.reshape(-1, 3)
        h = ConvexHull(pts)
        mesh = abs(np.einsum("ij,ij->i", tris[:, 0], np.cross(tris[:, 1], tris[:, 2])).sum()) / 6
        assert mesh > 0.999 * h.volume, f"{name} is not convex"
        print(f"hull {name}")
        for v in pts[h.vertices]:
            print(f"{v[0]:.6f} {v[1]:.6f} {v[2]:.6f}")
        index = {int(k): i for i, k in enumerate(h.vertices)}
        for f in h.simplices:
            print("f " + " ".join(str(index[int(k)]) for k in f))


if __name__ == "__main__":
    main()

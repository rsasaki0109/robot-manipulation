"""Fit capsules that contain the Panda's collision meshes.

Reads the binary STL collision meshes of `moveit_resources_panda_description`
(BSD; meshes from Franka Emika, Apache-2.0) and prints, for every link, one
to four capsules that contain every mesh triangle, as URDF <collision>
cylinders (robot_manipulation reads a cylinder as the capsule around its
axis). The hand includes both fingers closed, MoveIt's default.

python3.12 fit_capsules.py [MESH_DIR]
"""
import math
import struct
import sys

import numpy as np

MESHES = sys.argv[1] if len(sys.argv) > 1 else (
    "/opt/ros/jazzy/share/moveit_resources_panda_description/meshes/collision")


def stl(path):
    """Triangles (T, 3, 3) of a binary STL."""
    data = open(path, "rb").read()
    n = struct.unpack_from("<I", data, 80)[0]
    tri = np.frombuffer(data, dtype=np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")]),
                        count=n, offset=84)
    return tri["v"].reshape(-1, 3, 3).astype(np.float64)


def subdivide(tris, max_edge=0.02):
    """Splits every triangle into four at its edge midpoints until no edge is
    longer than `max_edge`: the same surface, in pieces small enough for a
    split between capsules to follow it."""
    done = []
    while len(tris):
        edge = np.max(np.linalg.norm(tris - np.roll(tris, 1, axis=1), axis=2), axis=1)
        done.append(tris[edge <= max_edge])
        big = tris[edge > max_edge]
        a, b, c = big[:, 0], big[:, 1], big[:, 2]
        ab, bc, ca = (a + b) / 2, (b + c) / 2, (c + a) / 2
        tris = np.concatenate([np.stack(t, axis=1) for t in
                               [(a, ab, ca), (ab, b, bc), (ca, bc, c), (ab, bc, ca)]])
    return np.concatenate(done)


def vertices(tris):
    return np.unique(tris.reshape(-1, 3), axis=0)


def directions(points, extra=600, seed=0):
    c = points - points.mean(axis=0)
    _, _, vt = np.linalg.svd(c, full_matrices=False)
    rng = np.random.default_rng(seed)
    rand = rng.normal(size=(extra, 3))
    dirs = np.vstack([vt, np.eye(3), rand])
    return dirs / np.linalg.norm(dirs, axis=1, keepdims=True)


def capsules_along(points, dirs, iters=600):
    """For each direction, the capsule along it that contains `points`, its
    cross-section from a Badoiu-Clarkson minimum enclosing circle (only its
    optimality is approximate: the radius is measured from its centre)."""
    helper = np.where(np.abs(dirs[:, :1]) < 0.9, [[1.0, 0, 0]], [[0, 1.0, 0]])
    e1 = np.cross(dirs, helper)
    e1 /= np.linalg.norm(e1, axis=1, keepdims=True)
    e2 = np.cross(dirs, e1)
    p2 = np.stack([e1 @ points.T, e2 @ points.T], axis=2)  # (D, N, 2)
    c = (p2.min(axis=1) + p2.max(axis=1)) / 2
    rows = np.arange(len(dirs))
    for i in range(1, iters + 1):
        far = p2[rows, np.argmax(((p2 - c[:, None]) ** 2).sum(axis=2), axis=1)]
        c = c + (far - c) / (i + 1)
    d2 = ((p2 - c[:, None]) ** 2).sum(axis=2)
    r = np.sqrt(d2.max(axis=1)) * (1.0 + 1e-9)
    t = dirs @ points.T
    slack = np.sqrt(np.maximum(r[:, None] ** 2 - d2, 0.0))
    t0, t1 = (t + slack).min(axis=1), (t - slack).max(axis=1)
    mid = np.where(t0 > t1, (t0 + t1) / 2, 0)
    t0, t1 = np.where(t0 > t1, mid, t0), np.where(t0 > t1, mid, t1)
    base = c[:, :1] * e1 + c[:, 1:] * e2
    a, b = base + t0[:, None] * dirs, base + t1[:, None] * dirs
    vol = np.pi * r * r * (t1 - t0) + 4 / 3 * np.pi * r ** 3
    return vol, a, b, r


def best_capsule(points, dirs=None, sample=600):
    """The smallest capsule over the directions, searched on a subsample of
    the points; the chosen capsule is then refitted to all of them, so it
    contains every point."""
    if dirs is None:
        dirs = directions(points, extra=300)
    sub = points
    if len(points) > sample:
        sub = points[np.random.default_rng(1).choice(len(points), sample, replace=False)]
    vol, a, b, r = capsules_along(sub, dirs, iters=200)
    k = int(np.argmin(vol))
    vol, a, b, r = capsules_along(points, dirs[k:k + 1], iters=3000)
    return vol[0], a[0], b[0], r[0]


def subdivide(tris, max_edge=0.02):
    """Splits every triangle into four at its edge midpoints until no edge is
    longer than `max_edge`: the same surface, in pieces small enough for a
    split between capsules to follow it."""
    done = []
    while len(tris):
        edge = np.max(np.linalg.norm(tris - np.roll(tris, 1, axis=1), axis=2), axis=1)
        done.append(tris[edge <= max_edge])
        big = tris[edge > max_edge]
        a, b, c = big[:, 0], big[:, 1], big[:, 2]
        ab, bc, ca = (a + b) / 2, (b + c) / 2, (c + a) / 2
        tris = np.concatenate([np.stack(t, axis=1) for t in
                               [(a, ab, ca), (ab, b, bc), (ca, bc, c), (ab, bc, ca)]])
    return np.concatenate(done)


def vertices(tris):
    return np.unique(tris.reshape(-1, 3), axis=0)


def directions(points, extra=600, seed=0):
    c = points - points.mean(axis=0)
    _, _, vt = np.linalg.svd(c, full_matrices=False)
    rng = np.random.default_rng(seed)
    rand = rng.normal(size=(extra, 3))
    dirs = np.vstack([vt, np.eye(3), rand])
    return dirs / np.linalg.norm(dirs, axis=1, keepdims=True)


def capsules_along(points, dirs, iters=600):
    """For each direction, the capsule along it that contains `points`, its
    cross-section from a Badoiu-Clarkson minimum enclosing circle (only its
    optimality is approximate: the radius is measured from its centre)."""
    helper = np.where(np.abs(dirs[:, :1]) < 0.9, [[1.0, 0, 0]], [[0, 1.0, 0]])
    e1 = np.cross(dirs, helper)
    e1 /= np.linalg.norm(e1, axis=1, keepdims=True)
    e2 = np.cross(dirs, e1)
    p2 = np.stack([e1 @ points.T, e2 @ points.T], axis=2)  # (D, N, 2)
    c = (p2.min(axis=1) + p2.max(axis=1)) / 2
    rows = np.arange(len(dirs))
    for i in range(1, iters + 1):
        far = p2[rows, np.argmax(((p2 - c[:, None]) ** 2).sum(axis=2), axis=1)]
        c = c + (far - c) / (i + 1)
    d2 = ((p2 - c[:, None]) ** 2).sum(axis=2)
    r = np.sqrt(d2.max(axis=1)) * (1.0 + 1e-9)
    t = dirs @ points.T
    slack = np.sqrt(np.maximum(r[:, None] ** 2 - d2, 0.0))
    t0, t1 = (t + slack).min(axis=1), (t - slack).max(axis=1)
    mid = np.where(t0 > t1, (t0 + t1) / 2, 0)
    t0, t1 = np.where(t0 > t1, mid, t0), np.where(t0 > t1, mid, t1)
    base = c[:, :1] * e1 + c[:, 1:] * e2
    a, b = base + t0[:, None] * dirs, base + t1[:, None] * dirs
    vol = np.pi * r * r * (t1 - t0) + 4 / 3 * np.pi * r ** 3
    return vol, a, b, r


def best_capsule(points, dirs=None):
    if dirs is None:
        dirs = directions(points, extra=300)
    vol, a, b, r = capsules_along(points, dirs)
    k = int(np.argmin(vol))
    return vol[k], a[k], b[k], r[k]


def union_volume(caps, probes, box_volume):
    """Monte Carlo volume of the union of capsules."""
    inside = np.zeros(len(probes), dtype=bool)
    for _, a, b, r in caps:
        d = b - a
        u = np.clip((probes - a) @ d / max(d @ d, 1e-18), 0, 1)
        inside |= np.linalg.norm(probes - (a + u[:, None] * d), axis=1) <= r
    return inside.mean() * box_volume


def split(tris, dirs, others=(), probes=None, box_volume=1.0):
    """Best split of the triangles into two capsules, by cuts of their
    centroids across the principal axes; returns (total volume,
    [capsule, capsule], [triangles, triangles]). Each capsule contains every
    vertex of its triangles, so (being convex) the triangles themselves."""
    best = None
    pts = vertices(tris)
    axes = np.linalg.svd(pts - pts.mean(axis=0), full_matrices=False)[2]
    centroids = tris.mean(axis=1)
    for axis in axes:
        t = centroids @ axis
        for f in np.linspace(0.2, 0.8, 7):
            cut = np.quantile(t, f)
            parts = [tris[t <= cut], tris[t > cut]]
            if min(len(x) for x in parts) < 2:
                continue
            caps = [best_capsule(vertices(x), dirs) for x in parts]
            vol = union_volume(list(others) + caps, probes, box_volume)
            if best is None or vol < best[0]:
                best = (vol, caps, parts)
    return best


def fit(tris, max_caps=4, gain=0.9):
    """Capsules covering the triangles: split the piece whose split shrinks
    the union of all capsules the most, while that saves at least 10 %, up
    to `max_caps` capsules."""
    pts = vertices(tris)
    dirs = directions(pts, extra=80)
    first = best_capsule(pts, dirs)
    lo, hi = first[1:3]
    r = first[3]
    lo, hi = np.minimum(first[1], first[2]) - r, np.maximum(first[1], first[2]) + r
    probes = np.random.default_rng(2).uniform(lo, hi, size=(20000, 3))
    box = float(np.prod(hi - lo))
    pieces = [(first, tris)]
    while len(pieces) < max_caps:
        caps = [c for c, _ in pieces]
        now = union_volume(caps, probes, box)
        best = None
        for k, (_, part) in enumerate(pieces):
            s = split(part, dirs, caps[:k] + caps[k + 1:], probes, box)
            if s is not None and s[0] < gain * now and (best is None or s[0] < best[0][0]):
                best = (s, k)
        if best is None:
            break
        (_, new, parts), k = best
        pieces[k:k + 1] = list(zip(new, parts))
    # refine each piece with more directions
    return [best_capsule(vertices(part)) for _, part in pieces]


def check(tris, caps):
    """Largest distance by which a triangle sticks out of every single
    capsule (a triangle is inside a capsule when its three vertices are)."""
    pts = tris.reshape(-1, 3)
    out = np.full(len(tris), np.inf)
    for _, a, b, r in caps:
        d = b - a
        u = np.clip((pts - a) @ d / max(d @ d, 1e-18), 0, 1)
        dist = np.linalg.norm(pts - (a + u[:, None] * d), axis=1) - r
        out = np.minimum(out, dist.reshape(-1, 3).max(axis=1))
    return out.max()


def urdf(a, b, r):
    """A URDF cylinder whose capsule is segment a-b with radius r."""
    mid, d = (a + b) / 2, b - a
    length = np.linalg.norm(d)
    z = d / length if length > 1e-9 else np.array([0, 0, 1.0])
    # rpy taking +z to z: R = Rz(yaw) Ry(pitch)
    pitch = math.acos(max(-1, min(1, z[2])))
    yaw = math.atan2(z[1], z[0]) if pitch > 1e-9 else 0.0
    return (f'    <collision><origin xyz="{mid[0]:.4f} {mid[1]:.4f} {mid[2]:.4f}" '
            f'rpy="0 {pitch:.4f} {yaw:.4f}"/>'
            f'<geometry><cylinder radius="{r:.4f}" length="{length:.4f}"/></geometry></collision>')


def rot_z(p, a):
    c, s = math.cos(a), math.sin(a)
    return p @ np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]])


def main():
    links = {f"panda_link{k}": stl(f"{MESHES}/link{k}.stl") for k in range(8)}
    finger = stl(f"{MESHES}/finger.stl")
    left = finger + [0, 0, 0.0584]
    right = rot_z(finger.reshape(-1, 3), math.pi).reshape(-1, 3, 3) + [0, 0, 0.0584]
    links["panda_hand"] = np.vstack([stl(f"{MESHES}/hand.stl"), left, right])
    for name, tris in links.items():
        tris = subdivide(tris)
        # the wrist links get more, smaller capsules: they decide most of
        # the self-collisions the capsules add to the meshes
        caps = fit(tris, max_caps=6, gain=0.97) if name in ("panda_link5", "panda_link7") else fit(tris)
        # round the radius up so the printed (4-decimal) capsules still contain the mesh
        print(f"  <!-- {name}: {len(caps)} capsule(s), max protrusion {check(tris, caps) * 1e3:.3f} mm -->")
        for _, a, b, r in caps:
            print(urdf(a, b, math.ceil(r * 1e4 + 1) / 1e4))


if __name__ == "__main__":
    main()

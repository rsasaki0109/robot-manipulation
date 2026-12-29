"""Builds web/site/panda_visual.glb, the Panda's visual meshes for the
browser demo, from moveit_resources_panda_description (BSD; meshes from
Franka Emika, Apache-2.0).

Each part is one node named `LINK:CLASS`, its vertices in the frame of
the demo's chain link LINK (0..7; the hand and fingers are fixed to link
7 at the URDF's joint origins, the fingers closed). CLASS is the colour
class the page dresses it in: white, dark or red. Needs trimesh and
pycollada (pip install trimesh pycollada); gltfpack then quantizes and
compresses it (the page decodes it with three.js's meshopt decoder):

    python3 tools/visual/panda_glb.py [path/to/meshes/visual]
    npx gltfpack -i web/site/panda_visual.glb -o web/site/panda_visual.glb -kn -c
"""
import os, sys
import numpy as np
import trimesh
from trimesh.transformations import rotation_matrix, translation_matrix

SRC = sys.argv[1] if len(sys.argv) > 1 else '/opt/ros/jazzy/share/moveit_resources_panda_description/meshes/visual'
OUT = os.path.join(os.path.dirname(__file__), '..', '..', 'web', 'site', 'panda_visual.glb')

hand = translation_matrix([0, 0, 0.107]) @ rotation_matrix(-np.pi / 4, [0, 0, 1])
finger = hand @ translation_matrix([0, 0, 0.0584])
parts = [(f'link{i}', i, np.eye(4)) for i in range(8)] + [
    ('hand', 7, hand), ('finger', 7, finger), ('finger', 7, finger @ rotation_matrix(np.pi, [0, 0, 1]))]


def colour_class(rgb):
    r, g, b = rgb[:3]
    if r > 200 and g < 80:
        return 'red'
    return 'white' if min(r, g, b) > 150 else 'dark'


scene = trimesh.Scene()
tris = 0
for k, (name, link, T) in enumerate(parts):
    loaded = trimesh.load(os.path.join(SRC, f'{name}.dae'), force='scene')
    by_class = {}
    for g in loaded.dump(concatenate=False):
        c = colour_class(g.visual.material.main_color) if hasattr(g.visual, 'material') else 'white'
        by_class.setdefault(c, []).append(trimesh.Trimesh(g.vertices, g.faces, vertex_normals=g.vertex_normals, process=False))
    for c, ms in by_class.items():
        m = trimesh.util.concatenate(ms)
        m.apply_transform(T)
        m.merge_vertices(merge_norm=False, digits_norm=2)
        m.visual = trimesh.visual.ColorVisuals(m)
        tris += len(m.faces)
        scene.add_geometry(m, node_name=f'{link}:{c}:{name}{k}', geom_name=f'{name}{k}_{c}')
open(OUT, 'wb').write(trimesh.exchange.gltf.export_glb(scene, include_normals=True))
print(OUT, os.path.getsize(OUT) // 1024, 'KiB,', tris, 'triangles')

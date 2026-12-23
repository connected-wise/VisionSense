"""3D models for the board images. Runs on the host.

usage: models.py <folder .3dshapes>

Upstream refers to STEP files that are not in its repository. Common packages now point to the KiCad
library (table MODELS in edit_pcb.py). The parts below come from the low detail glTF models of the
Antmicro hardware-components library (Apache-2.0), rewritten as VRML. The FAKRA jack has no free model,
it is a stack of plain boxes: width and depth from the footprint, height and barrel are assumptions.
"""
import os
import sys

import numpy as np
import trimesh

ANT = os.environ.get('RKCAM4_ANT_HOST', '/home/user/antmicro/hardware-components')
GLTF = {
    'L_Coilcraft-PFL1609': 'l-coilcraft-pfl1609', 'L_Coilcraft-1210POC': 'l-coilcraft-1210poc', 'L_Coilcraft-MSS6132T': 'l-coilcraft-mss6132t',
    'L_0806_2016Metric': 'l-0806-2016metric', 'Vishay_PowerPAK_1212-8_Single': 'vishay-powerpak-1212-8-single', 'DFN-10_2.5x1mm': 'dfn-10-2-5x1mm',
    'SOT-523': 'sot-523', 'Conn_FFC_WE_68715014x22': 'conn-ffc-we-68715014x22-wurth-elektronik-68715014522',
    'Conn_Molex_Nano-Fit_1x2_SMD_1054301202': 'conn-molex-nano-fit-1x2-smd-1054301202', 'Spacer_Drill3.7mm_H6mm_9774060151R': 'spacer-drill3-7mm-h6mm-9774060151r',
}
UNIT = 2.54                                  # one VRML unit is 2.54 mm in KiCad


def shape(v, faces, rgb):
    pts = ', '.join(' '.join(f'{c:.4f}' for c in p) for p in v / UNIT)
    idx = ', '.join(f'{a},{b},{c},-1' for a, b, c in faces)
    col = ' '.join(f'{c:.3f}' for c in rgb)
    return (f'Shape {{ appearance Appearance {{ material Material {{ diffuseColor {col} specularColor .2 .2 .2 shininess .3 }} }}\n'
            f' geometry IndexedFaceSet {{ solid FALSE coord Coordinate {{ point [ {pts} ] }} coordIndex [ {idx} ] }} }}\n')


def write(path, shapes):
    with open(path, 'w', encoding='utf-8') as f:
        f.write('#VRML V2.0 utf8\n' + ''.join(shapes))


out = sys.argv[1]
os.makedirs(out, exist_ok=True)
for name, d in GLTF.items():
    folder = f'{ANT}/gltf-models/{d}/LOD2'
    scene = trimesh.load(os.path.join(folder, next(f for f in sorted(os.listdir(folder)) if f.endswith('.gltf'))))
    s = []
    for node in scene.graph.nodes_geometry:
        m, g = scene.graph[node]
        v = trimesh.transform_points(scene.geometry[g].vertices, m)
        if getattr(scene.geometry[g].visual.material, 'name', '').lower().endswith('marking'):
            continue
        c = np.array(getattr(scene.geometry[g].visual.material, 'baseColorFactor', [128, 128, 128, 255]), float)[:3] / 255
        s.append(shape(np.c_[v[:, 0], -v[:, 2], v[:, 1]], scene.geometry[g].faces, c))
    write(f'{out}/{name}.wrl', s)

parts = [((9.6, 13.2, 9.0), (0, -6.3, 4.6), (.10, .10, .11)),           # housing over the pads, board edge at y = 0
         ((9.0, .6, 8.4), (0, -13.0, 4.5), (.55, .56, .58))]
s = []
for size, at, rgb in parts:
    b = trimesh.creation.box(size)
    s.append(shape(b.vertices + np.array(at), b.faces, rgb))
c = trimesh.creation.annulus(r_min=2.6, r_max=3.9, height=12.0, sections=40)
c.apply_transform(trimesh.transformations.rotation_matrix(np.pi / 2, [1, 0, 0]))
s.append(shape(c.vertices + np.array([0, 6.3, 4.6]), c.faces, (.12, .12, .13)))
write(f'{out}/Conn_FAKRA_7-2287906-0.wrl', s)
print(f'3D models: {len(GLTF) + 1} files, {sum(os.path.getsize(f"{out}/{f}") for f in os.listdir(out)) / 1e6:.2f} MB')

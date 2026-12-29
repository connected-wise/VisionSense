"""Tessellation with exact surface normals, GLB, STL and STEP output."""
import numpy as np
import trimesh

from OCP.BRep import BRep_Tool
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.StdPrs import StdPrs_ToolTriangulatedShape
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS

# Linear RGB, metallic, roughness. The names are what the render scripts look for.
COLORS = {
    'white': ((.80, .82, .83), .0, .35), 'grey': ((.25, .29, .33), .1, .5), 'alu': ((.58, .62, .65), 1., .36),
    'alu_dark': ((.10, .115, .13), .85, .42), 'steel': ((.48, .50, .53), 1., .28), 'black': ((.020, .022, .025), .0, .45),
    'lidar_window': ((.012, .012, .016), .0, .08), 'glass': ((.008, .010, .014), .0, .04), 'radar': ((.030, .035, .040), .0, .5),
    'pcb': ((.012, .10, .055), .0, .4), 'rubber': ((.018, .019, .021), .0, .85), 'orange': ((.80, .16, .01), .0, .5),
    'red': ((.55, .015, .012), .0, .4), 'green': ((.02, .35, .07), .0, .4), 'gel': ((.30, .36, .45), .0, .7), 'yellow': ((.72, .42, .01), .0, .45), 'gold': ((.75, .52, .15), 1., .3),
    'field': ((.03, .033, .037), .0, .6), 'gloss': ((.008, .009, .011), .0, .08), 'piano': ((.010, .011, .013), .0, .16), 'satin': ((.045, .049, .055), .0, .5), 'mark': ((.42, .44, .46), .0, .5),
    'silver': ((.62, .65, .68), .15, .42), 'graphite': ((.045, .053, .062), .4, .45), 'window': ((.02, .025, .03), .0, .04), 'blue': ((.02, .17, .36), .0, .4),
}


def mesh(shape, tol=.1, ang=.25):
    """Vertices, normals and triangles of a cadquery shape. Vertices are not shared between faces."""
    s = shape.wrapped
    BRepMesh_IncrementalMesh(s, tol, False, ang, False)
    V, N, F, n0 = [], [], [], 0
    ex = TopExp_Explorer(s, TopAbs_FACE)
    while ex.More():
        f = TopoDS.Face_s(ex.Current()); ex.Next()
        loc = TopLoc_Location()
        t = BRep_Tool.Triangulation_s(f, loc)
        if t is None:
            continue
        StdPrs_ToolTriangulatedShape.ComputeNormals_s(f, t)
        tr = loc.Transformation()
        rev = f.Orientation() == TopAbs_REVERSED
        k = t.NbNodes()
        v = np.empty((k, 3)); n = np.empty((k, 3))
        for i in range(1, k + 1):
            p = t.Node(i).Transformed(tr); d = t.Normal(i).Transformed(tr)
            v[i - 1] = p.X(), p.Y(), p.Z(); n[i - 1] = d.X(), d.Y(), d.Z()
        tri = np.array([t.Triangle(i).Get() for i in range(1, t.NbTriangles() + 1)]) - 1
        if rev:
            n, tri = -n, tri[:, ::-1]
        V.append(v); N.append(n); F.append(tri + n0); n0 += k
    if not V:
        return np.zeros((0, 3)), np.zeros((0, 3)), np.zeros((0, 3), int)
    return np.vstack(V), np.vstack(N), np.vstack(F)


def tmesh(shape, tol=.1, ang=.25):
    v, n, f = mesh(shape, tol, ang)
    return trimesh.Trimesh(v, f, vertex_normals=n, process=False)


def _mat(color):
    c, m, r = COLORS[color]
    g = [int(round(255 * (12.92 * x if x < .0031308 else 1.055 * x ** (1 / 2.4) - .055))) for x in c]
    # glTF factors are linear
    return trimesh.visual.material.PBRMaterial(name=color, baseColorFactor=[*c, 1.0], metallicFactor=m, roughnessFactor=r), g


TO_GLTF = np.array([[1e-3, 0, 0, 0], [0, 0, 1e-3, 0], [0, -1e-3, 0, 0], [0, 0, 0, 1.0]])   # mm z up to m y up


def write_glb(parts, path, tol=.1, ang=.25, fine=()):
    """parts: iterable of objects with name, group, color and shape. One node per part under a node per group."""
    sc = trimesh.Scene(base_frame='rk1')
    mats = {}
    groups = []
    for p in parts:
        t, a = (tol * .6, ang * .5) if p.group in fine else (tol, ang)
        v, n, f = mesh(p.shape, t, a)
        if not len(f):
            continue
        v = (np.c_[v, np.ones(len(v))] @ TO_GLTF.T)[:, :3]
        n = n @ (TO_GLTF[:3, :3] * 1e3).T
        m = trimesh.Trimesh(v, f, vertex_normals=n, process=False)
        if p.color not in mats:
            mats[p.color] = _mat(p.color)[0]
        m.visual = trimesh.visual.TextureVisuals(material=mats[p.color])
        if p.group not in groups:
            sc.graph.update(frame_from='rk1', frame_to=p.group, matrix=np.eye(4)); groups.append(p.group)
        sc.add_geometry(m, node_name=p.name, geom_name=p.name, parent_node_name=p.group)
    sc.export(str(path), include_normals=True)
    return path


def write_stl(shape, path, tol=.05, ang=.15):
    tmesh(shape, tol, ang).export(str(path))


def write_step(shape, path, name):
    """One part, named, with a neutral file header."""
    import cadquery as cq
    cq.Assembly(shape, name=name).export(str(path), 'STEP', write_pcurves=False)      # less than half the size, the reader makes them again
    clean_header(path)


def write_step_assembly(parts, path, name):
    import cadquery as cq
    a = cq.Assembly(name=name)
    for g in dict.fromkeys(p.group for p in parts):
        s = cq.Assembly(name=g)
        for p in parts:
            if p.group == g:
                c = COLORS[p.color][0]
                s.add(p.shape, name=p.name, color=cq.Color(*c, 1.0))
        a.add(s, name=g)
    a.export(str(path), 'STEP', write_pcurves=False)
    clean_header(path)


def clean_header(path):
    """Neutral author fields and a fixed time stamp, so that a rebuild of the same shape gives the same file."""
    import re
    t = open(path, encoding='utf-8', errors='replace').read()
    h, sep, rest = t.partition('ENDSEC;')
    h = re.sub(r"FILE_NAME\(.*?\);", "FILE_NAME('" + str(path).split('/')[-1] + "','2026-12-25T00:00:00',('VisionSense RK1'),('VisionSense RK1'),'CadQuery','CadQuery','');", h, flags=re.S)
    open(path, 'w', encoding='utf-8').write(h + sep + rest)

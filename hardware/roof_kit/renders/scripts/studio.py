"""Shared Blender helpers: scene set-up, materials, lights, cameras. Units in the scene are metres."""
import math

import bpy
from mathutils import Matrix, Vector

M = 0.001


def reset(engine='CYCLES', samples=64, w=1920, h=1080, threads=0):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    s = bpy.context.scene
    s.render.engine = engine
    s.cycles.device = 'CPU'
    s.cycles.samples = samples
    s.cycles.use_adaptive_sampling = True
    s.cycles.adaptive_threshold = 0.02
    s.cycles.use_denoising = True
    s.cycles.denoiser = 'OPENIMAGEDENOISE'
    s.cycles.max_bounces = 8
    s.cycles.glossy_bounces = 4
    s.cycles.transmission_bounces = 6
    s.cycles.caustics_reflective = s.cycles.caustics_refractive = False
    s.render.resolution_x, s.render.resolution_y = w, h
    s.render.image_settings.file_format = 'PNG'
    s.view_settings.view_transform = 'AgX'
    s.view_settings.look = 'AgX - Medium High Contrast'
    if threads:
        s.render.threads_mode, s.render.threads = 'FIXED', threads
    return s


def mat(name, color, metallic=0.0, rough=0.5, coat=0.0, alpha=1.0, emit=0.0, trans=0.0, ior=1.45, bump=0.0, coat_rough=0.05):
    m = bpy.data.materials.get(name)
    if m:
        return m
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    b = m.node_tree.nodes.get('Principled BSDF')
    b.inputs['Base Color'].default_value = (*color, 1)
    b.inputs['Metallic'].default_value = metallic
    b.inputs['Roughness'].default_value = rough
    b.inputs['Coat Weight'].default_value = coat
    b.inputs['Coat Roughness'].default_value = coat_rough
    b.inputs['Alpha'].default_value = alpha
    b.inputs['Transmission Weight'].default_value = trans
    b.inputs['IOR'].default_value = ior
    if emit:
        b.inputs['Emission Color'].default_value = (*color, 1)
        b.inputs['Emission Strength'].default_value = emit
    if bump:
        nt = m.node_tree
        n = nt.nodes.new('ShaderNodeTexNoise')
        n.inputs['Scale'].default_value = 900
        k = nt.nodes.new('ShaderNodeBump')
        k.inputs['Strength'].default_value = bump
        k.inputs['Distance'].default_value = 0.0002
        nt.links.new(n.outputs['Fac'], k.inputs['Height'])
        nt.links.new(k.outputs['Normal'], b.inputs['Normal'])
    return m


def srgb(hexs):
    v = [int(hexs[i:i + 2], 16) / 255 for i in (0, 2, 4)]
    return tuple(c / 12.92 if c <= .04045 else ((c + .055) / 1.055) ** 2.4 for c in v)


def world(top='F4F6F8', bottom='C9D0D6', strength=0.9):
    w = bpy.data.worlds.new('studio')
    bpy.context.scene.world = w
    w.use_nodes = True
    nt = w.node_tree
    bg = nt.nodes['Background']
    tc, sep, ramp = nt.nodes.new('ShaderNodeTexCoord'), nt.nodes.new('ShaderNodeSeparateXYZ'), nt.nodes.new('ShaderNodeValToRGB')
    nt.links.new(tc.outputs['Generated'], sep.inputs[0])
    nt.links.new(sep.outputs['Z'], ramp.inputs[0])
    ramp.color_ramp.elements[0].color = (*srgb(bottom), 1)
    ramp.color_ramp.elements[1].color = (*srgb(top), 1)
    ramp.color_ramp.elements[1].position = .8
    nt.links.new(ramp.outputs[0], bg.inputs[0])
    bg.inputs[1].default_value = strength


def area(name, loc, target, size, power, color=(1, 1, 1), size_y=None):
    l = bpy.data.lights.new(name, 'AREA')
    l.energy, l.size, l.color = power, size, color
    if size_y:
        l.shape, l.size_y = 'RECTANGLE', size_y
    o = bpy.data.objects.new(name, l)
    bpy.context.collection.objects.link(o)
    o.location = loc
    look(o, target)
    return o


def look(o, target):
    d = Vector(target) - Vector(o.location)
    o.rotation_euler = d.to_track_quat('-Z', 'Y').to_euler()


def camera(loc, target, lens=60, fstop=None, focus=None, ortho=None):
    c = bpy.data.cameras.new('cam')
    c.lens = lens
    c.clip_end = 500
    if ortho:
        c.type, c.ortho_scale = 'ORTHO', ortho
    o = bpy.data.objects.new('cam', c)
    bpy.context.collection.objects.link(o)
    o.location = loc
    look(o, target)
    if fstop:
        c.dof.use_dof = True
        c.dof.aperture_fstop = fstop
        c.dof.focus_distance = (Vector(focus or target) - Vector(loc)).length
    bpy.context.scene.camera = o
    return o


def floor(z, color='E4E8EB', size=60, rough=0.35, catcher=False):
    bpy.ops.mesh.primitive_plane_add(size=size, location=(0, 0, z))
    o = bpy.context.object
    o.name = 'floor'
    o.data.materials.append(mat('floor', srgb(color), rough=rough))
    if catcher:
        o.is_shadow_catcher = True
        bpy.context.scene.render.film_transparent = True
    return o


def mesh(name, verts, faces, material=None, smooth=True, scale=M):
    me = bpy.data.meshes.new(name)
    me.from_pydata([tuple(c * scale for c in v) for v in verts], [], faces)
    me.validate()
    me.update()
    o = bpy.data.objects.new(name, me)
    bpy.context.collection.objects.link(o)
    if material:
        me.materials.append(material)
    if smooth:
        for p in me.polygons:
            p.use_smooth = True
    return o


def apply_mods(o):
    dg = bpy.context.evaluated_depsgraph_get()
    me = bpy.data.meshes.new_from_object(o.evaluated_get(dg))
    o.modifiers.clear()
    old = o.data
    o.data = me
    return o


def boolean(o, cutter, op='DIFFERENCE', solver='EXACT', keep=False):
    m = o.modifiers.new('b', 'BOOLEAN')
    m.object, m.operation, m.solver = cutter, op, solver
    apply_mods(o)
    if not keep:
        bpy.data.objects.remove(cutter, do_unlink=True)
    return o


def prism(name, pts, a, b, axis='y', scale=M):
    """Extrude a closed 2D outline between a and b along an axis. pts are (u, v): xz for y, yz for x, xy for z."""
    def p3(u, v, w):
        return {'y': (u, w, v), 'x': (w, u, v), 'z': (u, v, w)}[axis]
    n = len(pts)
    v = [p3(*p, a) for p in pts] + [p3(*p, b) for p in pts]
    f = [tuple(range(n)), tuple(range(2 * n - 1, n - 1, -1))] + [(i, (i + 1) % n, n + (i + 1) % n, n + i) for i in range(n)]
    o = mesh(name, v, f, smooth=False, scale=scale)
    import bmesh
    bm = bmesh.new(); bm.from_mesh(o.data)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    bm.to_mesh(o.data); bm.free()
    return o


def round_poly(pts, r, seg=6):
    """Round the corners of a polygon."""
    out = []
    n = len(pts)
    for i, p in enumerate(pts):
        a, b = Vector(pts[i - 1]), Vector(pts[(i + 1) % n])
        p = Vector(p)
        ua, ub = (a - p), (b - p)
        k = min(r[i] if isinstance(r, (list, tuple)) else r, ua.length * .45, ub.length * .45)
        s, e = p + ua.normalized() * k, p + ub.normalized() * k
        for j in range(seg + 1):
            t = j / seg
            q = s * (1 - t) ** 2 + p * 2 * t * (1 - t) + e * t * t
            out.append((q.x, q.y))
    return out


def render(path):
    bpy.context.scene.render.filepath = path
    bpy.ops.render.render(write_still=True)


def backdrop(path, out, top='EEF2F5', bottom='D3DAE0', quality=92):
    """Place a transparent render on a soft vertical gradient and save a JPEG or PNG."""
    from PIL import Image
    import numpy as np
    im = Image.open(path).convert('RGBA')
    w, h = im.size
    a, b = [np.array([int(c[i:i + 2], 16) for i in (0, 2, 4)], float) for c in (top, bottom)]
    t = np.linspace(0, 1, h)[:, None, None] ** 1.2
    g = np.broadcast_to(a * (1 - t) + b * t, (h, w, 3))
    g = np.clip(g + np.random.default_rng(1).uniform(-.6, .6, (h, w, 1)), 0, 255).astype('uint8')
    bg = Image.fromarray(g).convert('RGBA')
    bg.alpha_composite(im)
    bg.convert('RGB').save(out, quality=quality)

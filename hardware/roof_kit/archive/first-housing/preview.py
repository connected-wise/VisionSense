"""Quick look renders of a GLB.   python preview.py FILE.glb OUT_PREFIX view[,view] [--hide a,b] [--only a,b] [--samples N]

Views are named below or given as az:el:lens:dist:tx:ty:tz (degrees, mm, metres, mm in the kit frame).
"""
import math
import sys

import bpy
from mathutils import Vector

VIEWS = {
    'hero': (38, 17, 70, 3.3, 0, 0, 120), 'rear': (218, 20, 70, 3.3, 0, 0, 120), 'front': (0, 3, 80, 3.6, 0, 0, 130), 'side': (90, 3, 80, 3.6, 0, 0, 130),
    'top': (0, 89.9, 80, 3.9, 0, 0, 100), 'low': (30, 6, 70, 3.2, 0, 0, 120), 'corner': (45, 12, 90, 2.2, 400, 400, 80), 'under': (35, -30, 70, 3.2, 0, 0, 60),
}


def arg(k, d):
    return sys.argv[sys.argv.index(k) + 1] if k in sys.argv else d


def main():
    f, out, views = sys.argv[1:4]
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.import_scene.gltf(filepath=f)
    hide, only = [x for x in arg('--hide', '').split(',') if x], [x for x in arg('--only', '').split(',') if x]

    def chain(o):
        r = []
        while o:
            r.append(o.name); o = o.parent
        return r
    for o in bpy.data.objects:
        if o.type != 'MESH':
            continue
        c = ' '.join(chain(o))
        if any(h in c for h in hide) or (only and not any(h in c for h in only)):
            o.hide_render = True
    sc = bpy.context.scene
    sc.render.engine = 'CYCLES'; sc.cycles.samples = int(arg('--samples', '24')); sc.cycles.use_denoising = True; sc.cycles.device = 'CPU'
    sc.render.threads_mode = 'FIXED'; sc.render.threads = int(arg('--threads', '3'))
    w, h = [int(v) for v in arg('--size', '1400x800').split('x')]
    sc.render.resolution_x, sc.render.resolution_y = w, h
    sc.view_settings.view_transform = 'AgX'
    wd = bpy.data.worlds.new('w'); sc.world = wd; wd.use_nodes = True
    bg = wd.node_tree.nodes['Background']; bg.inputs[0].default_value = (.62, .68, .75, 1); bg.inputs[1].default_value = .55
    if '--floor' in sys.argv:
        bpy.ops.mesh.primitive_plane_add(size=20, location=(0, 0, -.085))
        m = bpy.data.materials.new('fl'); m.use_nodes = True
        m.node_tree.nodes['Principled BSDF'].inputs['Base Color'].default_value = (.30, .32, .34, 1)
        bpy.context.object.data.materials.append(m)
    for loc, size, e in (((1.5, 2.2, 2.4), 2.2, 85), ((2.5, -2.4, 1.4), 1.6, 38), ((-2.6, .4, 1.9), 1.6, 45)):
        L = bpy.data.lights.new('a', 'AREA'); L.energy = e; L.size = size
        o = bpy.data.objects.new('a', L); o.location = loc
        o.rotation_euler = (Vector((0, 0, .1)) - Vector(loc)).to_track_quat('-Z', 'Y').to_euler(); sc.collection.objects.link(o)
    cam = bpy.data.cameras.new('c'); co = bpy.data.objects.new('c', cam); sc.collection.objects.link(co); sc.camera = co
    clip = arg('--clip', '')
    if clip:
        cam.clip_start = float(clip)
    for v in views.split(','):
        p = VIEWS.get(v) or tuple(float(x) for x in v.split(':'))
        az, el, lens, dist, *t = p
        t = Vector([x / 1000 for x in t]); az, el = math.radians(az), math.radians(el)
        co.location = t + dist * Vector((math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)))
        q = (t - co.location).to_track_quat('-Z', 'Y')
        co.rotation_euler = q.to_euler()
        if v == 'top':
            co.rotation_euler = (0, 0, math.radians(-90))
        cam.lens = lens
        sc.render.filepath = f'{out}_{v.replace(":", "_")}.png'
        bpy.ops.render.render(write_still=True)


main()

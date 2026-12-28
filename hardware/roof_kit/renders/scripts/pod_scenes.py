"""Pictures of the compact pod, and with d_ in front of the scene name of the roof unit in rev-d.   python pod_scenes.py SCENE GLB OUT.png [samples] [scale]"""
import math
import os
import sys

import bpy
from mathutils import Vector

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import studio as st
import scenes as sc

v, glb, out = sys.argv[1:4]
samples = int(sys.argv[4]) if len(sys.argv) > 4 else 32
k = float(sys.argv[5]) if len(sys.argv) > 5 else 1.0
sc.GLB = glb
sc.GROUPS = ('skin', 'box', 'boards', 'sensors', 'mounts', 'crossbars', 'rails', 'cabling', 'frame')
w, h = (1200, 1500) if v in ('exploded', 'd_exploded') else (1600, 1000)
st.reset(samples=samples, w=int(w * k), h=int(h * k), threads=2)
bpy.context.scene.view_settings.look = 'AgX - Medium High Contrast'
bpy.context.scene.view_settings.exposure = .42 if v[0] == 'd' else .45
o = sc.load()


# The levels of the exploded view: how far each layer goes up (m), first match counts
LEVELS = [(.60, ('lidar_base', 'lidar_window', 'lidar_cap')), (.51, ('pod_dome', 'pod_seam')), (.34, ('gnss_a', 'gnss_p', 'gnss_t', 'rk_nav', 'nav_sma', 'lidar_p')),
          (.23, ('pod_lid', 'pod_fins')), (.11, ('rk_', 'jetson', 'cam_shelf', 'fan_inside')), (0, ('',))]


def hide(f):
    for n in list(o):
        if f(n.lower(), o[n]['grp']):
            bpy.data.objects.remove(o.pop(n), do_unlink=True)


M = sc.materials()
M['silver'] = st.mat('rk_silver', st.srgb('B4BCC2'), metallic=.35, rough=.42)
M['window'] = st.mat('rk_window', (.012, .015, .02), rough=.03, coat=1)
M['radar'] = st.mat('rk_radar2', st.srgb('59626A'), rough=.5)
M['graphite'] = st.mat('rk_graphite', st.srgb('3B4147'), metallic=.4, rough=.45)
M['piano'] = st.mat('rk_piano', (.006, .0065, .0075), rough=.5)
M['gloss'] = st.mat('rk_gloss', (.004, .0045, .006), rough=.16)
M['bar'] = st.mat('rk_bar', st.srgb('8D959B'), metallic=.6, rough=.42)
M['lens'] = st.mat('rk_lens', (.025, .035, .075), metallic=.6, rough=.06, coat=1)
M['field'] = st.mat('rk_field', st.srgb('2B3035'), rough=.6)
M['satin'] = st.mat('rk_satin', st.srgb('33383D'), rough=.5)
M['mark'] = st.mat('rk_mark', st.srgb('A9B0B6'), rough=.5)
M['orange'] = st.mat('rk_orange', st.srgb('F08A24'), rough=.45)
for n, ob in o.items():
    m = ob.data.materials[0].name.split('.')[0] if ob.data.materials else ''
    if m in M:
        ob.data = ob.data.copy(); ob.data.materials.clear(); ob.data.materials.append(M[m])
    for p in ob.data.polygons:
        p.use_smooth = True

if v[:2] == 'd_':
    for n, ob in o.items():
        m = 'lens' if n.endswith('_lens') else 'bar' if n.startswith('crossbar') else 'satin' if n.startswith(('locks', 'sockets', 'clamp_nuts', 'pads')) and not ('open' in v or 'exp' in v) else None
        if m:
            ob.data = ob.data.copy(); ob.data.materials.clear(); ob.data.materials.append(M[m])

# Revision D
LEVELS_D = [(.70, ('lidar_neck', 'lidar_lip', 'seat_cap')), (.52, ('lid', 'lid_straps')), (.40, ('lidar_', 'seat_')), (.34, ('bridge', 'spacers')), (.27, ('heat_sink', 'air_guide')), (.20, ('carrier', 'jetson', 'module_', 'gnss_receiver')), (.11, ('lid_', 'glands', 'case', 'fan', 'converter', 'rail_', 'hanger', 'beam', 'bracket', 'radar_bracket', 'clamp', 'gnss_antenna', 'camera_', 'radar_front', 'radar_rear')), (0, ('',))]

if v in ('front', 'rear', 'side', 'top', 'open', 'exploded') or (v[:2] == 'd_' and v != 'd_car'):
    st.world('F6F8FA', 'D5DBE0', .62 if v[0] == 'd' else .95)
    if v == 'open':
        hide(lambda n, g: n.startswith(('pod_dome', 'pod_seam', 'pod_lid', 'pod_fins', 'gnss', 'lidar', 'rk_nav', 'nav_sma')) or g in ('crossbars', 'rails', 'cabling'))
        z = sc.box(list(o.values()))[0].z - .001
    elif v == 'exploded':
        hide(lambda n, g: g in ('crossbars', 'rails', 'cabling') or n.startswith(('pad_', 'gel_', 'cable', 'pod_lid_gland')))
        for n, ob in o.items():
            ob.location.z += next(up for up, names in LEVELS if n.lower().startswith(names))
        z = -.06
    elif v == 'd_open':
        hide(lambda n, g: n == 'lid' or n.startswith(('lidar_neck', 'lidar_lip', 'lid_straps', 'seat_cap')) or g == 'crossbars')
        z = sc.box(list(o.values()))[0].z - .001
    elif v == 'd_exploded':
        hide(lambda n, g: g in ('crossbars', 'cabling'))
        up_ = {'lid': .52, 'lid_posts': .11, 'lid_buffers': .11}
        for n, ob in o.items():
            ob.location.z += up_.get(n) or next(up for up, names in LEVELS_D if n.lower().startswith(names))
        z = -.034
    else:
        z = -.032
    st.floor(z, catcher=True)
    if v[:2] == 'd_':
        s = -1 if v == 'd_rear' else 1
        st.area('key', (-1.1 * s, 1.5, 1.35), (0, 0, .05), 1.3, 40)
        st.area('fill', (.9 * s, -2.0, 1.1), (0, 0, .05), 2.0, 15)
        st.area('nose', (2.3 * s, -.3, .5), (.3 * s, 0, .05), 1.0, 9)
        st.area('glint_a', (1.5 * s, .75, .30), (.39 * s, 0, .036), .45, 3)          # reflections in the lenses
        st.area('glint_b', (-1.1 * s, -1.2, .30), (0, -.27, .036), .45, 3)
    else:
        st.area('key', (1.0, -1.3, 1.5), (0, 0, .1), 1.2, 22)
        st.area('fill', (-1.4, 1.0, 1.0), (0, 0, .1), 1.4, 9)
        st.area('rim', (-.9, -1.2, .7), (0, 0, .1), .7, 6)
    cam = {'front': ((1.25, -.86, .60), (0, 0, .105), 62), 'rear': ((-1.25, -.90, .58), (-.02, 0, .10), 60), 'side': ((0, -1.7, .30), (0, 0, .12), 62),
           'top': ((0, -.001, 2.0), (0, 0, 0), 70), 'open': ((.46, -.68, 1.04), (.005, 0, .05), 60), 'exploded': ((1.55, -1.45, 1.10), (0, 0, .44), 70),
           'd_front': ((1.55, -1.10, .66), (0, -.01, .07), 72), 'd_rear': ((-1.55, -1.10, .66), (0, -.01, .07), 72), 'd_side': ((.0, -2.2, .24), (0, 0, .085), 74), 'd_low': ((1.75, -1.0, .24), (0, 0, .08), 74),
           'd_open': ((.95, -1.05, 1.35), (0, 0, .02), 64), 'd_exploded': ((2.0, -1.75, 1.15), (0, 0, .36), 72)}[v]
    st.camera(*cam)
    st.render(out)
    st.backdrop(out, out, *(('EDF0F3', 'CDD5DB') if v[0] == 'd' else ('F7F9FA', 'DDE3E8')))
else:
    import car
    d = v[0] == 'd'
    bpy.context.scene.view_settings.exposure = .35 if d else -.1
    car.build(**({'paint': '56636F'} if d else {}))
    if d:                                               # 60 mm behind the middle, bars 40 mm lower
        for ob in o.values():
            ob.location.x -= .06; ob.location.z -= .04
        bpy.context.view_layer.update()
    bars = [sc.box([ob]) for n, ob in o.items() if n.lower().startswith('crossbar')]
    car.towers([(lo.x + hi.x) / 2 * 1000 for lo, hi in bars], min(lo.z for lo, hi in bars) * 1000)
    st.world('EEF3F7', 'C3CBD2', 1.0)
    st.floor(car.GROUND / 1000, color='D9DEE2', catcher=d)
    st.area('key', (4, -5, 5), (0, 0, -.5), 4, 420)
    st.area('fill', (-5, 4, 4), (0, 0, -.5), 4, 160)
    cam = {'car': ((6.3, -5.7, 1.25), (-.12, 0, -.72), 50), 'car_rear': ((-7.2, -4.3, 1.25), (-.9, 0, -.8), 50), 'car_close': ((2.5, -2.1, .85), (0, 0, -.02), 50), 'd_car': ((2.75, -2.05, .62), (-.03, .02, -.03), 74)}[v]
    st.camera(*cam)
    st.render(out)
    if d:
        st.backdrop(out, out, 'EDF0F3', 'CDD5DB')

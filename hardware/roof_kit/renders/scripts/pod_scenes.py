"""Render the compact pod.   python pod_scenes.py SCENE GLB OUT.png [samples] [scale]"""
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
sc.GROUPS = ('skin', 'box', 'boards', 'sensors', 'mounts', 'crossbars', 'rails', 'cabling')
w, h = (1200, 1500) if v in ('exploded', 'c_exploded') else (1600, 1000)
st.reset(samples=samples, w=int(w * k), h=int(h * k), threads=2)
bpy.context.scene.view_settings.look = 'AgX - Medium High Contrast'
bpy.context.scene.view_settings.exposure = .45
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
M['orange'] = st.mat('rk_orange', st.srgb('F08A24'), rough=.45)
for n, ob in o.items():
    m = ob.data.materials[0].name.split('.')[0] if ob.data.materials else ''
    if m in M:
        ob.data = ob.data.copy(); ob.data.materials.clear(); ob.data.materials.append(M[m])
    for p in ob.data.polygons:
        p.use_smooth = True

# Revision C
LEVELS_C = [(.44, ('lidar_base', 'lidar_window', 'lidar_cap')), (.385, ('lidar_disc', 'seat_screws', 'seat_cap')), (.25, ('pod_cover', 'cover_screws')), (.205, ('gnss',)), (.12, ('pod_lid', 'pod_fins', 'seat', 'fan_', 'rear_grille', 'cover_blocks', 'pod_seam', 'gnss_posts')),
            (.06, ('main_board', 'jetson', 'module_pad', 'ssd')), (0, ('',))]

if v in ('front', 'rear', 'side', 'top', 'open', 'exploded') or (v.startswith('c_') and v != 'c_car'):
    st.world('F6F8FA', 'D5DBE0', .95)
    if v == 'open':
        hide(lambda n, g: n.startswith(('pod_dome', 'pod_seam', 'pod_lid', 'pod_fins', 'gnss', 'lidar', 'rk_nav', 'nav_sma')) or g in ('crossbars', 'rails', 'cabling'))
        z = sc.box(list(o.values()))[0].z - .001
    elif v == 'exploded':
        hide(lambda n, g: g in ('crossbars', 'rails', 'cabling') or n.startswith(('pad_', 'gel_', 'cable', 'pod_lid_gland')))
        for n, ob in o.items():
            ob.location.z += next(up for up, names in LEVELS if n.lower().startswith(names))
        z = -.06
    elif v == 'c_open':
        hide(lambda n, g: n.startswith(('pod_cover', 'cover_', 'pod_seam', 'pod_intake', 'pod_lid', 'pod_fins', 'gnss', 'lidar', 'seat', 'fan_', 'rear_grille', 'wordmark')) or g in ('crossbars', 'rails'))
        z = sc.box(list(o.values()))[0].z - .001
    elif v == 'c_exploded':
        hide(lambda n, g: g in ('crossbars', 'rails') or n.startswith('mount_screws'))
        for n, ob in o.items():
            ob.location.z += next(up for up, names in LEVELS_C if n.lower().startswith(names))
        z = -.02
    else:
        z = -.032
    st.floor(z, catcher=True)
    st.area('key', (1.0, -1.3, 1.5), (0, 0, .1), 1.2, 22)
    st.area('fill', (-1.4, 1.0, 1.0), (0, 0, .1), 1.4, 9)
    st.area('rim', (-.9, -1.2, .7), (0, 0, .1), .7, 6)
    cam = {'front': ((1.25, -.86, .60), (0, 0, .105), 62), 'rear': ((-1.25, -.90, .58), (-.02, 0, .10), 60), 'side': ((0, -1.7, .30), (0, 0, .12), 62),
           'top': ((0, -.001, 2.0), (0, 0, 0), 70), 'open': ((.46, -.68, 1.04), (.005, 0, .05), 60), 'exploded': ((1.55, -1.45, 1.10), (0, 0, .44), 70),
           'c_front': ((1.05, -.72, .50), (-.03, -.02, .115), 62), 'c_rear': ((-1.18, -.86, .56), (-.04, 0, .10), 58), 'c_side': ((0, -1.6, .26), (0, 0, .13), 70),
           'c_open': ((.40, -.55, .86), (.005, 0, .06), 60), 'c_exploded': ((1.35, -1.25, .95), (0, 0, .36), 70)}[v]
    st.camera(*cam)
    st.render(out)
    st.backdrop(out, out, 'F7F9FA', 'DDE3E8')
else:
    import car
    bpy.context.scene.view_settings.exposure = -.1
    car.build()
    bars = [sc.box([ob]) for n, ob in o.items() if n.lower().startswith('crossbar')]
    car.towers([(lo.x + hi.x) / 2 * 1000 for lo, hi in bars], min(lo.z for lo, hi in bars) * 1000)
    dz = float(os.environ.get('POD_DZ', '0'))
    st.world('EEF3F7', 'C3CBD2', 1.0)
    st.floor(car.GROUND / 1000, color='D9DEE2')
    st.area('key', (4, -5, 5), (0, 0, -.5), 4, 420)
    st.area('fill', (-5, 4, 4), (0, 0, -.5), 4, 160)
    cam = {'car': ((6.3, -5.7, 1.25), (-.12, 0, -.72), 50), 'car_rear': ((-7.2, -4.3, 1.25), (-.9, 0, -.8), 50), 'car_close': ((2.5, -2.1, .85), (0, 0, -.02), 50), 'c_car': ((2.3, -1.95, .80), (-.10, 0, -.02), 58)}[v]
    st.camera(*cam)
    st.render(out)

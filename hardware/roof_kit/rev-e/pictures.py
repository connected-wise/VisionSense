"""Labelled pictures of the unit. Needs bpy, Pillow and the models from unit.py.

    python unit.py full.glb && python unit.py half.glb --half && python unit.py plan.glb --plan
    python pictures.py FOLDER_OF_THE_MODELS OUT NAME[,NAME] [samples] [scale]        names: inside plan layers open section

Labels: title, second line, point in millimetres, side, pixels lower (minus: higher) than the point.
"""
import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / 'renders' / 'scripts')]

INTER = '/usr/share/fonts/opentype/inter/Inter-{}.otf'
INK, SOFT, LINE, BLUE = (31, 41, 51), (90, 103, 115), (70, 84, 96), (35, 116, 190)

covers = lambda n, g: n in ('lid', 'lid_lip', 'lid_fasteners', 'grille', 'seat_cap', 'shell', 'shell_clips', 'hatch', 'head', 'band', 'locks') or n.startswith(('wordmark', 'edge'))
SENSOR = lambda n, g: not n.startswith('camera_board') and g == 'sensors' or not n.startswith('camera_board') and n.startswith(('sensor_plate', 'bridge', 'lidar', 'seat', 'camera_', 'radar_', 'antenna', 'lid_posts', 'nav')) or n.startswith('cable_') and n not in ('cable_power', 'cable_network', 'cable_drive')

UP = dict(lid=1040, body=970, ring=620, plate=240, base=100)           # how far the layers are pulled apart

# name: model, picture size, camera (from, to, lens or -width of a flat view), hide(name, group), shift(name, group) in mm
SCENES = {
    'inside': dict(glb='full', size=(1800, 1150), cam=((1.42, 1.42, .98), (0, .0, .140), 68), hide=lambda n, g: covers(n, g)),
    'plan': dict(glb='plan', size=(1800, 1150), cam=((0, 0, 3), (0, 0, 0), -1.32), hide=lambda n, g: g in ('cabling', 'crossbars') or n in ('fan_guard_0', 'panel_wires'), up='x'),
    'layers': dict(glb='full', size=(1500, 1900), cam=((3.0, 3.0, 2.35), (0, 0, .62), 97), hide=lambda n, g: g == 'cabling' and not n.startswith('cable_') or n in ('cable_power', 'cable_network', 'cable_drive', 'shell_clips'),
                   shift=lambda n, g: (0, 0, UP['lid']) if n in ('lid', 'lid_lip', 'lid_fasteners') else (0, 0, UP['body']) if n.startswith(('shell', 'hatch', 'edge', 'wordmark', 'locks')) else (0, 0, UP['ring']) if n in ('head', 'band', 'grille') else (0, 0, UP['plate']) if SENSOR(n, g) else (0, 0, 0) if g == 'crossbars' or n.startswith(('runner', 'clamps', 'front_hooks')) else (0, 0, UP['base'])),
    'open': dict(glb='full', size=(1800, 1150), cam=((-1.75, .78, .62), (-.12, .025, .170), 64), hide=lambda n, g: n.startswith(('hatch', 'edge_hatch', 'locks')) or g == 'cabling', shift=lambda n, g: (-215, 0, 0) if g in ('box', 'boards') else (0, 0, 0)),
    'section': dict(glb='half', size=(1800, 1150), cam=((0, -3, .175), (0, 0, .175), -.90), hide=lambda n, g: n.startswith('cable_')),
}


def draw(name, folder, out, samples, scale):
    import bpy
    import studio as st
    import scenes as sc
    from bpy_extras.object_utils import world_to_camera_view
    from mathutils import Vector
    c = SCENES[name]
    w, h = (round(v * scale) for v in c['size'])
    s = st.reset(samples=samples, w=w, h=h, threads=int(__import__('os').environ.get('THREADS', 2)))
    s.view_settings.exposure = .35
    sc.GLB = str(Path(folder) / f"{c['glb']}.glb")
    sc.GROUPS = ('skin', 'box', 'boards', 'sensors', 'mounts', 'crossbars', 'cabling', 'frame', 'power')
    o, m, q = sc.load(), sc.materials(), st.srgb
    m.update(silver=st.mat('silver', q('B4BCC2'), metallic=.35, rough=.42), window=st.mat('window', (.012, .015, .02), rough=.03, coat=1), piano=st.mat('piano', (.010, .011, .013), rough=.4), graphite=st.mat('graphite', q('3B4147'), metallic=.4, rough=.45),
             satin=st.mat('satin', q('33383D'), rough=.5), mark=st.mat('mark', q('4A5259'), rough=.5), blue=st.mat('blue', q('2F6E9E'), rough=.45), red=st.mat('red', q('C2352B'), rough=.4), gel=st.mat('gel', q('8FA3B8'), rough=.7),
             lens=st.mat('lens', (.025, .035, .075), metallic=.6, rough=.06, coat=1), bar=st.mat('bar', q('8D959B'), metallic=.6, rough=.42))
    m['piano'].node_tree.nodes['Principled BSDF'].inputs['Specular IOR Level'].default_value = .12         # the liner stays dark at a flat angle too
    if name == 'layers':
        m['lidar_window'] = st.mat('lidar_window_soft', (.02, .021, .026), rough=.35)            # no hard reflections of the parts below
    for k, b in o.items():
        n = 'lens' if k.endswith('_lens') else 'bar' if k.startswith('crossbar') else b.data.materials[0].name.split('.')[0]
        if n in m:
            b.data = b.data.copy(); b.data.materials.clear(); b.data.materials.append(m[n])
        b.hide_render = bool(c['hide'](k, b['grp']))
        if k.startswith('crossbar') and name != 'section':
            b.scale.y = .6                                  # shorter bars leave room for the words
        if 'shift' in c:
            b.location = b.location + Vector(c['shift'](k, b['grp'])) / 1000
    if name in ('section', 'plan'):
        bpy.context.view_layer.update()
        cut_faces(o, st, *{'section': (1, 0), 'plan': (2, .092)}[name])
    st.world('F6F8FA', 'D5DBE0', .7)
    if name != 'section' and name != 'plan':
        st.floor(-.028, catcher=True)
    else:
        s.render.film_transparent = True
    a, b, lens = c['cam']
    top = 1.45 if name == 'layers' else 0
    if name == 'section':
        st.area('cut', (.1, -2.4, .55), (0, 0, .17), 1.6, 34)
    st.area('key', (1.1, 1.5, 1.35 + top), (0, 0, .15 + top / 2), 1.3 + top, 40 + 60 * top); st.area('fill', (.9, -2.0, 1.1 + top / 2), (0, 0, .15 + top / 2), 2.0, 15 + 25 * top); st.area('back', (-1.8, .8, 1.0 + top / 2), (0, 0, .15 + top / 2), 1.4, 22 + 25 * top); st.area('nose', (2.3, -.3, .5 + top / 2), (.3, 0, .2 + top / 2), 1.0, 9 + 12 * top)
    cam = st.camera(a, b, lens if lens > 0 else 50, ortho=-lens if lens < 0 else None)
    if c.get('up') == 'x':
        cam.rotation_euler = (0, 0, -math.pi / 2)
    f = str(out / f'{name}.png')
    st.render(f)
    st.backdrop(f, f, 'F1F4F6', 'D6DDE2')
    bpy.context.view_layer.update()
    def on(p):
        v = world_to_camera_view(s, cam, Vector(p) / 1000)
        return v.x, 1 - v.y
    (out / f'{name}.json').write_text(json.dumps(dict(points=[on(t[2]) for t in LABELS.get(name, ())], arrows=[[on((x, 0, z)) for x, z in a] for a in ARROWS.get(name, ())])))


def cut_faces(o, st, axis, at):
    """Faces on the cut get a plain light colour, so that walls and boards read at once."""
    import numpy as np
    tone = dict(white='F4B183', alu='9DB7CB', silver='9DB7CB', steel='7F9BB0', piano='5E6C78', black='4A5661', pcb='3E8E63', gel='E3C567', rubber='39424A', alu_dark='7F9BB0', satin='5E6C78', lidar_window='7A8794', graphite='5E6C78', grey='7F9BB0', glass='7A8794')
    for k, b in o.items():
        me = b.data
        n = len(me.polygons)
        c, v = np.empty(n * 3, 'f4'), np.empty(n * 3, 'f4')
        me.polygons.foreach_get('center', c); me.polygons.foreach_get('normal', v)
        R = np.array(b.matrix_world)[:3, :3]
        y, ny = (c.reshape(-1, 3) @ R.T)[:, axis] + b.matrix_world.translation[axis], (v.reshape(-1, 3) @ np.linalg.inv(R))[:, axis]
        i = np.nonzero((np.abs(y - at) < 2e-5) & (np.abs(ny) > .9 * np.linalg.norm(v.reshape(-1, 3), axis=1)))[0]
        if len(i):
            t = '9DB7CB' if k == 'lidar_seat' else tone.get(me.materials[0].name.split('.')[0].removeprefix('rk_'), '9DB7CB')
            me.materials.append(st.mat(f'cut_{t}', st.srgb(t), rough=.9, emit=.25))
            for j in i:
                me.polygons[int(j)].material_index = 1


LABELS = {
    'inside': [('GNSS antenna, two of them', '510 mm apart, give the heading at standstill', (-59, -250, 278), 'l'), ('Receiver and motion sensor', 'on the same plate as the cameras', (-10, -200, 225), 'l'), ('Radar in each corner', '150 degrees each, 120 m', (135, -198, 238), 'l'),
               ('Four front cameras', 'wide, tele and a stereo pair', (178, -138, 233), 'l'), ('Sensor plate', '5 mm aluminium, carries every sensor', (178, 0, 191), 'l'), ('Computer', 'in a sealed box, slides out to the rear', (163, 20, 62), 'l'), ('Runners', 'stay on the car', (198, -170, 14), 'l'),
               ('Lidar', 'four screws, foot on its own bridge', (-10, 34, 385), 'r'), ('Two fans', 'blow down through the heat sink', (-36, -18, 177), 'r'), ('Side camera', '118 degrees', (0, 292, 236), 'r'), ('Power box', 'converter, fuses, sockets to the car', (-20, 267, 90), 'r'), ('Base plate', '4 mm aluminium', (60, 285, 28), 'r')],
    'plan': [('Post, four of them', 'T-slot 30 x 30, carry the sensor plate', (150, 124, 95), 'l'), ('Power box', 'converter 12 to 24 V, fuses, relays,\nsignals to the car', (-20, 236, 80), 'l'), ('Main switch', 'behind the hatch', (-172, 170, 95), 'l'),
             ('Air and rain outlet', 'four openings with steel mesh', (182, -60, 27), 'r'), ('Carrier board', '168 x 155 mm, camera inputs on top', (90, -72, 76), 'r'), ('Jetson module', 'T4000 or T5000, cooled from above', (10, -30, 95), 'r'), ('Free bay', 'for a box of 260 x 120 x 150 mm', (-25, -225, 28), 'r'), ('Plug panel', 'all plugs in reach behind the hatch', (-153, -40, 95), 'r'), ('Knob', 'two of them hold the unit on its runners', (-186, -170, 42), 'r')],
    'section': [('Air in', 'gap below the lid, all around', (-184, 0, 274), 'l'), ('Plug panel', '', (-153, 0, 168), 'l'), ('Hatch', 'with two key locks', (-206, 0, 118), 'l'), ('Air and rain out', '', (-133, 0, 26), 'l'), ('Crossbar of the car', '260 to 360 mm apart', (-176, 0, -15), 'l'),
                ('Lidar', 'four screws from below', (24, 0, 372), 'r'), ('Lid', 'touches neither foot nor sensors', (112, 0, 306), 'r'), ('Sensor plate', '', (156, 0, 188), 'r'), ('Two fans', 'IP68', (116, 0, 158), 'r'), ('Heat sink', 'standard profile, 200 x 40 mm', (138, 0, 104), 'r'), ('Jetson module', 'gel pad to the floor of the box', (62, 0, 88), 'r'), ('Carrier board', '', (104, 0, 75), 'r'), ('Sealed box', 'IP66, floor up, lid below', (161, 0, 56), 'r')],
    'layers': [('Lid', 'four quarter-turn fasteners', (60, 120, 312 + UP['lid']), 'r'), ('Body', 'lifts off upwards, hatch at the rear', (40, 312, 42 + UP['body']), 'r'), ('Window ring', 'eight dark windows', (126, 239, 233 + UP['ring']), 'r'), ('Sensor plate', '8 cameras, 4 radars, lidar, position', (60, 270, 188 + UP['plate']), 'r'), ('Computer and power box', 'free bay on the other side', (-20, 267, 90 + UP['base']), 'r'), ('Lidar', 'screwed on\nits own foot', (20, -20, 385 + UP['plate']), 'l'), ('Runners', 'clamped to the\ncrossbars, stay\non the car', (192, -178, 24), 'l')],
    'open': [('Main switch', '', (-186, 170, 104), 'l'), ('Computer', 'about 7 kg,\nslides out', (-240, 100, 60), 'l'), ('Data drive', 'comes off without tools', (-384, 10, 58), 'r'), ('Eight cameras', '', (-374, -77, 160), 'r', -70), ('Radars, lidar, position', '', (-374, -66, 130), 'r', -72), ('Network, USB, HDMI, power', '', (-374, -20, 96), 'r', -90)],
}
# one line at the bottom
NOTES = {
    'inside': 'Covers off. Every sensor sits on one stiff plate.',
    'plan': 'Cut level through the computer, front at the top. The box with the computer slides out to the rear.',
    'layers': 'From the car to the lid.',
    'open': 'Hatch off, computer pulled out to the rear. Calibration stays, because no sensor is touched.',
    'section': 'Cut through the middle, front on the right. Blue: cooling air, pushed down by the fans.',
}
# air through the unit, millimetres
ARROWS = {'section': [[(-228, 275), (-170, 274), (-90, 262), (-52, 205), (-44, 178)], [(212, 275), (160, 274), (128, 262), (98, 205), (90, 178)], [(-40, 146), (-48, 122), (-86, 120), (-124, 104), (-131, 40), (-131, 4)], [(92, 146), (100, 122), (140, 120), (172, 104), (180, 40), (180, 4)]]}


def smooth(p, n=14):
    """Rounded line through the points."""
    q = [p[0]] + p + [p[-1]]
    out = []
    for a, b, c, e in zip(q, q[1:], q[2:], q[3:]):
        for i in range(n):
            t = i / n
            out.append(tuple(.5 * (2 * b[j] + (c[j] - a[j]) * t + (2 * a[j] - 5 * b[j] + 4 * c[j] - e[j]) * t * t + (3 * b[j] - a[j] - 3 * c[j] + e[j]) * t ** 3) for j in (0, 1)))
    return out + [p[-1]]


def label(name, out, scale):
    """Text beside the unit, thin lines to the parts."""
    from PIL import Image, ImageDraw, ImageFont
    im = Image.open(out / f'{name}.png').convert('RGB')
    if name not in LABELS:
        im.save(out / f'{name}.jpg', quality=90, optimize=True)
        return
    z = 2                                                  # drawn at double size, then reduced, for smooth lines
    im = im.resize((im.width * z, im.height * z), Image.LANCZOS)
    W, H, k = im.width, im.height, z * scale
    d = ImageDraw.Draw(im)
    big, small = ImageFont.truetype(INTER.format('SemiBold'), round(25 * k)), ImageFont.truetype(INTER.format('Regular'), round(20 * k))
    data = json.loads((out / f'{name}.json').read_text())
    for p in data['arrows']:
        p = smooth([(x * W, y * H) for x, y in p])
        d.line(p, 'white', round(9 * k), joint='curve'); d.line(p, BLUE, round(5 * k), joint='curve')
        (x0, y0), (x1, y1) = p[-12], p[-1]
        q = math.atan2(y1 - y0, x1 - x0)
        tip = [(x1 + 20 * k * math.cos(q), y1 + 20 * k * math.sin(q))] + [(x1 + 13 * k * math.cos(q + m * 2.0), y1 + 13 * k * math.sin(q + m * 2.0)) for m in (1, -1)]
        d.polygon(tip, BLUE)
    items = [(t, sub.split('\n') if sub else [], side, x * W, y * H, y * H + sum(dy) * k) for (t, sub, _, side, *dy), (x, y) in zip(LABELS[name], data['points'])]         # dy: words higher or lower than their point
    for side in 'lr':
        col = sorted((i for i in items if i[2] == side), key=lambda i: i[5])
        high = [(29 + 26 * len(i[1]) + 26) * k for i in col]
        ys = [i[5] for i in col]
        for i in range(len(col)):
            ys[i] = max(ys[i], (ys[i - 1] + high[i - 1]) if i else 44 * k)
        for i in reversed(range(len(col))):
            ys[i] = min(ys[i], (ys[i + 1] if i + 1 < len(col) else H - 60 * k) - high[i])
        for (t, lines, _, px, py, _), y0 in zip(col, ys):
            left, m = side == 'l', 46 * k
            tw = max([d.textlength(t, big)] + [d.textlength(q, small) for q in lines])
            x = m if left else W - m - tw
            d.text((x, y0), t, INK, big, anchor='lm')
            for i, q in enumerate(lines):
                d.text((x, y0 + (29 + 26 * i) * k), q, SOFT, small, anchor='lm')
            xa = x + d.textlength(t, big) + 12 * k if left else x - 12 * k
            d.line([(xa, y0), (xa + 26 * k * (1 if left else -1), y0), (px, py)], LINE, round(1.6 * k), joint='curve')
            r = 5 * k
            d.ellipse([px - r, py - r, px + r, py + r], 'white', LINE, round(1.8 * k))
    if name in NOTES:
        d.text((46 * k, H - 36 * k), NOTES[name], SOFT, small, anchor='lm')
    im.resize((W // z, H // z), Image.LANCZOS).save(out / f'{name}.jpg', quality=90, optimize=True)


if __name__ == '__main__':
    folder, out, names = sys.argv[1], Path(sys.argv[2]), sys.argv[3].split(',')
    samples, scale = int(sys.argv[4]) if len(sys.argv) > 4 else 64, float(sys.argv[5]) if len(sys.argv) > 5 else 1.0
    out.mkdir(exist_ok=True)
    for n in names:
        draw(n, folder, out, samples, scale)
        label(n, out, scale)
        print(n, flush=True)

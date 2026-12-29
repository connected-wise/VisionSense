"""Labelled pictures of the inside of revision F. Needs bpy, Pillow and the models from unit.py.

    python unit.py full.glb && python unit.py half.glb --half && python unit.py open.glb --open
    python photos.py FOLDER_OF_THE_MODELS OUT NAME[,NAME] [samples] [scale]        names: inside lower boards layers section

Drawing and labels come from ../rev-e/pictures.py. Labels: title, second line, point in millimetres, side, pixels lower than the point.
"""
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent / 'rev-e')]
sys.dont_write_bytecode = True
import pictures as V

SKIN = ('housing', 'seam', 'intake_mesh', 'grille', 'wordmark', 'window_', 'radar_cover', 'service_hatch', 'car_connector', 'network_', 'cable_plug', 'cable_to_car', 'skin_inserts', 'hatch_', 'mesh_screws')
DOME = ('dome', 'dome_caps', 'dome_screws')
DECK = ('heat_sink', 'cover_s', 'lidar_', 'air_guide_top', 'air_guide_inserts')
IN_SKIN = ('dome_posts', 'dome_inserts')
CAR = lambda n, g: g == 'crossbars' or n.startswith(('rail_', 'pads_', 'foot_', 't_bolt', 'hook', 'clamp', 'knob'))
outer = lambda n: n.startswith(SKIN + DOME + IN_SKIN)
UP = dict(dome=880, lidar=610, deck=430, skin=190)


def lift(n, g):
    if n in DOME + IN_SKIN:
        return 0, 0, UP['dome']
    if n.startswith('lidar_') and n != 'lidar_posts':
        return 0, 0, UP['lidar']
    if n.startswith(DECK) or n == 'lidar_posts':
        return 0, 0, UP['deck']
    if n.startswith(SKIN):
        return 0, 0, UP['skin']
    return 0, 0, 0


V.SCENES = {
    'inside': dict(glb='full', size=(1800, 1150), cam=((1.30, 1.30, .98), (0, .0, .100), 82), hide=lambda n, g: outer(n) or CAR(n, g) or n.startswith('cover_s')),
    'lower': dict(glb='full', size=(1800, 1150), cam=((.95, 1.05, 1.45), (0, .0, .055), 86), hide=lambda n, g: outer(n) or CAR(n, g) or n.startswith(DECK + ('case_screws',)) or n == 'cable_lidar'),
    'boards': dict(glb='open', size=(1800, 1150), cam=((.62, -.80, 1.62), (.005, -.012, .05), 76), hide=lambda n, g: outer(n) or CAR(n, g) or n.startswith(DECK + ('cable_', 'antenna', 'data_drive', 'drive_', 'module_pad', 'ports'))),
    'layers': dict(glb='full', size=(1500, 1900), cam=((3.0, 3.0, 2.0), (0, 0, .47), 100), hide=lambda n, g: n.startswith('cable_') and n != 'cable_foam' or CAR(n, g), shift=lift),
    'section': dict(glb='half', size=(1800, 1050), cam=((0, -3, .135), (0, 0, .135), -.80), hide=lambda n, g: n.startswith('cable_') and n != 'cable_foam' or n.startswith(('crossbar', 'foot', 't_bolt', 'rail_caps'))),
}
V.LABELS = {
    'inside': [('Lidar', 'on four posts, optional', (0, -40, 240), 'l'), ('Heat sink', 'standard profile, 300 x 40 mm', (60, -120, 138), 'l'), ('Radar in each corner', '2 degrees down', (165, -205, 80), 'l'), ('Front cameras', 'stereo pair, 292 mm apart', (200, -146, 97), 'l'), ('Data drive', 'behind the front panel', (182, -50, 60), 'l'),
               ('Air guide', 'to the two fans at the rear', (-150, 40, 128), 'r'), ('GNSS antenna', 'one on each side, 390 mm apart', (0, 200, 145), 'r'), ('Side cameras', '118 degrees, 3 degrees down', (92, 245, 97), 'r'), ('Radar', '', (165, 212, 70), 'r'), ('Base plate', '5 mm aluminium, carries everything', (125, 235, 29), 'r')],
    'lower': [('Power box', 'switched by the ignition', (20, -140, 82), 'l'), ('Side cameras', '', (90, -232, 105), 'l'), ('Radar', '', (160, -200, 95), 'l'), ('Data drive', '', (176, -30, 95), 'l'), ('Network, USB, HDMI', 'in reach behind the front panel', (168, 58, 66), 'l'),
              ('Two fans', '80 mm, IP68', (-185, -30, 112), 'r'), ('Rear camera', '', (-180, 147, 114), 'r'), ('Sealed computer box', 'bought, 275 x 175 x 67 mm', (-60, 60, 99), 'r'), ('Converter', '12 to 24 V', (-70, 110, 72), 'r'), ('Position receiver', 'with motion sensor', (75, 135, 66), 'r'), ('Radar', '', (165, 212, 70), 'r')],
    'boards': [('Jetson module', 'its plate faces the heat sink', (20, 0, 95), 'r'), ('Carrier board', 'bought, 168 x 155 mm', (92, 66, 74), 'r'), ('RF-IO', 'own board, fuses and CAN', (-95, 40, 90), 'r'), ('Camera boards', 'bought, 8 inputs', (87, -30, 90), 'l'),
               ('RF-PWR', 'own board, protection, ignition', (-20, -120, 42), 'l'), ('Converter', '12 to 24 V', (-30, 150, 72), 'r')],
    'layers': [('Dome', 'eight screws below flush caps', (120, 60, 160 + UP['dome']), 'r'), ('Lidar', 'optional, one plate for two makes', (30, 30, 240 + UP['lidar']), 'r'), ('Heat sink', 'bought profile with cover sheet', (100, 140, 120 + UP['deck']), 'r'), ('Housing', 'carries only windows and covers', (-70, 250, 45 + UP['skin']), 'r'), ('Base plate', 'all sensors and the computer', (125, 240, 29), 'r')],
    'section': [('Fans', '', (-196, 0, 60), 'l'), ('Cable entry', '', (-121, 0, 60), 'l'), ('Rail', '', (-300, 0, 12), 'l'),
                ('Lidar', '', (30, 0, 250), 'r'), ('Dome', '', (120, 0, 161), 'r'), ('Air in', 'gap below the dome', (214, 0, 128), 'r'), ('Heat sink', '', (130, 0, 104), 'r'), ('Jetson module', 'gel pad to the floor of the box', (55, 0, 86), 'r'), ('Carrier board', '', (98, 0, 74), 'r'), ('Service hatch', 'data drive and plugs behind it', (208, 0, 60), 'r')],
}
V.NOTES = {
    'inside': 'Dome and housing off. All sensors stay on the base plate, so the calibration stays.',
    'lower': 'Heat sink and lidar off as well.',
    'boards': 'Cables off, both boxes cut open.',
    'section': 'Cut through the middle, front on the right. Blue: cooling air.',
}
V.ARROWS = {'section': [[(262, 129), (212, 129), (170, 126), (120, 122), (40, 122)], [(-40, 122), (-104, 122), (-134, 112), (-152, 88), (-172, 76)], [(-204, 76), (-262, 76)]]}

if __name__ == '__main__':
    folder, out, names = sys.argv[1], Path(sys.argv[2]), sys.argv[3].split(',')
    samples, scale = int(sys.argv[4]) if len(sys.argv) > 4 else 64, float(sys.argv[5]) if len(sys.argv) > 5 else 1.0
    out.mkdir(exist_ok=True)
    for n in names:
        V.draw(n, folder, out, samples, scale)
        V.label(n, out, scale)
        print(n, flush=True)

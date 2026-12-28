"""Generic mid-size SUV used as a stage for the kit. Original geometry, no brand. Kit frame, millimetres."""
import math
import os

import bpy
import bmesh  # needs bpy loaded first

import studio as st

FRONT, GROUND = 2350.0, -1765.0      # front bumper x, ground z in the kit frame
CONCEPT = os.environ.get('CAR_CONCEPT', '')      # CarConcept.gltf of the glTF Sample Assets, only for the wheels
AX_F, AX_R, R_T = 880.0, 3690.0, 368.0
ROOF_RAIL, RAIL_Y = [(1872, 1530), (1925, 1612), (2060, 1650), (2350, 1668), (2900, 1662), (3400, 1626), (3700, 1590), (3790, 1560)], 578      # s, z

# station s (from the front bumper): half widths and heights for the ring points
# s, [ (y, z) x 11 ] from bottom centre round the side to the top centre
def ring(zb, wb, zs, ws, z3, w3, z4, w4, z5, w5, z6, w6, z7, w7, z8, w8, z9, w9, z10):
    return [(0, zb), (wb, zb), (ws, zs), (w3, z3), (w4, z4), (w5, z5), (w6, z6), (w7, z7), (w8, z8), (w9, z9), (0, z10)]


S = [
    (0,    ring(330, 420, 350, 560, 430, 610, 560, 625, 690, 600, 745, 560, 775, 470, 790, 330, 798, 170, 800)),
    (35,   ring(280, 600, 320, 730, 430, 780, 580, 790, 730, 760, 800, 700, 838, 580, 855, 400, 866, 200, 870)),
    (170,  ring(250, 700, 290, 850, 430, 888, 600, 895, 780, 870, 868, 790, 915, 640, 935, 430, 948, 210, 952)),
    (480,  ring(235, 720, 275, 890, 430, 925, 620, 932, 840, 915, 935, 850, 985, 690, 1005, 450, 1020, 220, 1026)),
    (900,  ring(225, 720, 270, 895, 440, 935, 650, 945, 890, 930, 985, 875, 1030, 730, 1050, 480, 1066, 240, 1072)),
    (1220, ring(220, 720, 270, 890, 440, 928, 680, 938, 930, 925, 1012, 890, 1052, 790, 1082, 560, 1112, 280, 1122)),
    (1420, ring(220, 720, 270, 885, 440, 922, 690, 935, 945, 925, 1022, 893, 1150, 838, 1215, 640, 1272, 320, 1288)),
    (1720, ring(220, 720, 270, 885, 440, 920, 700, 935, 955, 926, 1030, 895, 1370, 748, 1450, 620, 1525, 320, 1545)),
    (1960, ring(220, 720, 270, 885, 440, 920, 700, 936, 962, 928, 1036, 897, 1495, 688, 1575, 600, 1636, 310, 1652)),
    (2350, ring(220, 720, 270, 885, 440, 922, 705, 938, 972, 930, 1044, 898, 1525, 670, 1605, 592, 1664, 305, 1680)),
    (2900, ring(222, 720, 272, 885, 440, 924, 710, 940, 985, 932, 1056, 898, 1518, 664, 1598, 586, 1656, 300, 1672)),
    (3400, ring(228, 720, 278, 888, 445, 930, 715, 945, 1000, 935, 1070, 895, 1486, 660, 1564, 578, 1618, 296, 1633)),
    (3850, ring(240, 720, 290, 890, 450, 932, 722, 946, 1015, 932, 1084, 885, 1436, 662, 1510, 572, 1562, 292, 1576)),
    (4200, ring(275, 710, 320, 870, 460, 915, 730, 930, 1028, 912, 1094, 862, 1385, 670, 1452, 568, 1502, 288, 1515)),
    (4430, ring(310, 690, 350, 830, 470, 880, 735, 898, 1030, 880, 1090, 835, 1250, 742, 1308, 600, 1345, 300, 1355)),
    (4610, ring(340, 640, 375, 780, 480, 830, 730, 850, 1000, 830, 1050, 795, 1110, 725, 1140, 590, 1160, 300, 1166)),
    (4700, ring(390, 480, 420, 620, 500, 700, 700, 725, 900, 710, 950, 670, 985, 590, 1002, 440, 1012, 220, 1016)),
]


def P(s, z):
    return FRONT - s, GROUND + z


def body_mesh(level=3):
    verts, faces, rows = [], [], []
    for s, r in S:
        row = []
        full = [(y, z) for y, z in r] + [(-y, z) for y, z in r[-2:0:-1]]
        for y, z in full:
            row.append(len(verts)); verts.append((FRONT - s, y, GROUND + z))
        rows.append(row)
    n = len(rows[0])
    for a, b in zip(rows, rows[1:]):
        for j in range(n):
            faces.append((a[j], a[(j + 1) % n], b[(j + 1) % n], b[j]))
    # caps: quads across the ring so subdivision stays clean
    for row, flip in ((rows[0], True), (rows[-1], False)):
        half = n // 2
        for j in range(half):
            f = (row[j], row[j + 1], row[(n - j - 1) % n], row[(n - j) % n])
            f = tuple(dict.fromkeys(f))
            if len(f) >= 3:
                faces.append(f[::-1] if flip else f)
    o = st.mesh('car_body', verts, faces)
    bm = bmesh.new(); bm.from_mesh(o.data)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    cr = bm.edges.layers.float.new('crease_edge')
    idx = {}
    for i, row in enumerate(rows):
        for j, v in enumerate(row):
            idx[v] = (i, j)
    bm.verts.ensure_lookup_table()
    for e in bm.edges:
        (i0, j0), (i1, j1) = idx[e.verts[0].index], idx[e.verts[1].index]
        if j0 == j1:
            jj = min(j0, n - j0)
            if jj == 5:
                e[cr] = .35 if min(i0, i1) > 2 else .15
            elif jj == 1:
                e[cr] = .5
            elif jj == 8 and 7 <= min(i0, i1) <= 12:
                e[cr] = .25
    bm.to_mesh(o.data); bm.free()
    m = o.modifiers.new('s', 'SUBSURF'); m.levels = m.render_levels = level
    st.apply_mods(o)
    for p in o.data.polygons:
        p.use_smooth = True
    return o


def shell_patch(body, name, cutter, material, off=1.2, thick=3.0):
    """Skin patch cut from the body surface by a prism, lifted slightly so it reads as a separate panel."""
    o = body.copy(); o.data = body.data.copy(); o.name = name
    bpy.context.collection.objects.link(o)
    dep = o.modifiers.new('d', 'DISPLACE'); dep.strength = off * st.M; dep.mid_level = 0
    st.apply_mods(o)
    st.boolean(o, cutter, 'INTERSECT')
    # keep only outer skin faces: drop faces created by the prism walls
    me = o.data
    me.materials.clear(); me.materials.append(material)
    for p in me.polygons:
        p.material_index = 0
        p.use_smooth = True
    return o


def smooth_by_angle(o, deg=30):
    bpy.context.view_layer.objects.active = o
    for q in bpy.context.selected_objects:
        q.select_set(False)
    o.select_set(True)
    bpy.ops.object.shade_smooth_by_angle(angle=math.radians(deg))


def wheels():
    if not os.path.exists(CONCEPT):
        return simple_wheels()
    before = set(bpy.data.objects)
    bpy.ops.import_scene.gltf(filepath=CONCEPT)
    new = [o for o in bpy.data.objects if o not in before]
    def under(o):
        while o:
            if o.name.split('.')[0] == 'WheelFrontL':
                return True
            o = o.parent
        return False
    keep = [o for o in new if o.type == 'MESH' and under(o)]
    bpy.context.view_layer.update()
    parts = []
    print('wheel parts', [(o.name, o.parent and o.parent.name) for o in keep], 'not found' if not keep else '')
    dg = bpy.context.evaluated_depsgraph_get()
    for o in keep:
        me = bpy.data.meshes.new_from_object(o.evaluated_get(dg))
        me.transform(o.matrix_world)
        for i, mm in enumerate(me.materials):
            nm = mm.name if mm else ''
            if 'Tireside' in nm:
                me.materials[i] = st.mat('tyre_side', (.012, .012, .013), rough=.7)
            elif nm.startswith('Brake'):
                me.materials[i] = st.mat('caliper', (.12, .125, .13), metallic=.6, rough=.45)
            elif nm.startswith('Rim'):
                me.materials[i] = st.mat('rim_' + nm[:4], (.30, .31, .33) if nm.startswith('Rim1') else (.05, .052, .056), metallic=1, rough=.32)
        parts.append((o.name, me))
    for o in new:
        bpy.data.objects.remove(o, do_unlink=True)
    allv = [v.co for n, me in parts for v in me.vertices]
    lo = [min(v[i] for v in allv) for i in range(3)]; hi = [max(v[i] for v in allv) for i in range(3)]
    c = [(a + b) / 2 for a, b in zip(lo, hi)]
    ext = [b - a for a, b in zip(lo, hi)]
    ax = ext.index(min(ext))
    dia = max(ext)
    from mathutils import Matrix, Vector
    k = 2 * R_T * st.M / dia
    out = []
    to_y = Matrix.Identity(4)
    if ax == 0:
        to_y = Matrix.Rotation(math.pi / 2, 4, 'Z')
    base = to_y @ Matrix.Scale(k, 4) @ Matrix.Translation(-Vector(c))
    # which side of the wheel shows the rim face
    for s in (AX_F, AX_R):
        for side in (1, -1):
            for name, me in parts:
                o = bpy.data.objects.new(f'car_{name}_{int(s)}_{side}', me.copy())
                bpy.context.collection.objects.link(o)
                T = Matrix.Translation((*[v * st.M for v in (FRONT - s, side * 812)], (GROUND + R_T) * st.M))
                R = Matrix.Rotation(0 if side == 1 else math.pi, 4, 'Z')
                o.matrix_world = T @ R @ base
                out.append(o)
    return out


def simple_wheels():
    tyre, rim = st.mat('tyre', (.02, .02, .022), rough=.8), st.mat('rim', (.55, .57, .6), metallic=1, rough=.3)
    for s in (AX_F, AX_R):
        for side in (1, -1):
            loc = ((FRONT - s) * st.M, side * .812, (GROUND + R_T) * st.M)
            bpy.ops.mesh.primitive_torus_add(location=loc, rotation=(math.pi / 2, 0, 0), major_radius=.29, minor_radius=.085, major_segments=96, minor_segments=24)
            bpy.context.object.data.materials.append(tyre)
            bpy.ops.mesh.primitive_cylinder_add(location=loc, rotation=(math.pi / 2, 0, 0), radius=.24, depth=.14, vertices=64)
            bpy.context.object.data.materials.append(rim)


def build(paint='7F8B95', level=4, detail=True):
    mp = st.mat('car_paint', st.srgb(paint), metallic=.55, rough=.42, coat=.8, coat_rough=.08)
    glass = st.mat('car_glass', (.012, .015, .018), rough=.04, coat=1.0, metallic=0.0)
    trim = st.mat('car_trim', (.018, .019, .021), rough=.55)
    lamp = st.mat('car_lamp', (.85, .9, .95), rough=.12, coat=1.0, emit=.25)
    tail = st.mat('car_tail', (.45, .01, .012), rough=.15, coat=1.0, emit=.25)
    body = body_mesh(level)
    body.data.materials.append(mp)
    patches = []
    if detail:
        def side(name, pts, r, m, off=1.2, both=True):
            q = [P(s, z) for s, z in st.round_poly(pts, r)]
            for a, b in ((0, 1300), (-1300, 0)):
                patches.append(shell_patch(body, f'{name}_{"l" if a == 0 else "r"}', st.prism('c', q, a + (1 if a == 0 else 0), b - (1 if b == 0 else 0), 'y'), m, off))
        # glass
        side('car_glass_front', [(1905, 1062), (1985, 1345), (2110, 1500), (2560, 1520), (2600, 1064)], [30, 60, 60, 30, 25], glass)
        side('car_glass_rear', [(2690, 1068), (2650, 1518), (3340, 1478), (3420, 1088)], [25, 30, 40, 50], glass)
        side('car_glass_quarter', [(3520, 1108), (3435, 1470), (3860, 1412), (4080, 1285), (4020, 1150)], [40, 40, 60, 50, 50], glass)
        yz = st.round_poly([(-770, 1110), (-560, 1615), (560, 1615), (770, 1110)], [60, 70, 70, 60])
        ws = [(y, GROUND + z) for y, z in yz]
        patches.append(shell_patch(body, 'car_windshield', st.prism('c', ws, FRONT - 1290, FRONT - 1885, 'x'), glass, 1.4))
        rw = [(y, GROUND + z) for y, z in st.round_poly([(-640, 1200), (-520, 1500), (520, 1500), (640, 1200)], 50)]
        patches.append(shell_patch(body, 'car_rear_glass', st.prism('c', rw, FRONT - 4160, FRONT - 4720, 'x'), glass, 1.4))
        # lamps and grille
        for sg in (1, -1):
            hl = [(sg * y, GROUND + z) for y, z in st.round_poly([(455, 800), (470, 838), (900, 868), (900, 800), (700, 770)], 14)]
            patches.append(shell_patch(body, 'car_headlamp', st.prism('c', hl, FRONT - 560, FRONT + 60, 'x'), lamp, 1.5))
            tl = [(sg * y, GROUND + z) for y, z in st.round_poly([(300, 1030), (300, 1062), (930, 1090), (930, 985), (700, 1020)], 12)]
            patches.append(shell_patch(body, 'car_taillamp', st.prism('c', tl, FRONT - 4760, FRONT - 4330, 'x'), tail, 1.5))
        gr = [(y, GROUND + z) for y, z in st.round_poly([(-430, 480), (-520, 640), (520, 640), (430, 480)], 30)]
        patches.append(shell_patch(body, 'car_grille', st.prism('c', gr, FRONT - 300, FRONT + 60, 'x'), trim, 1.5))
        low = [(s, z) for s, z in st.round_poly([(-50, 150), (-50, 400), (420, 400), (1330, 330), (3230, 330), (4140, 400), (4760, 450), (4760, 150)], 40)]
        patches.append(shell_patch(body, 'car_cladding', st.prism('c', [P(*p) for p in low], -1300, 1300, 'y'), trim, 2.5))
        # wheel openings
        for s in (AX_F, AX_R):
            arch = [(s + (R_T + 95) * math.cos(a), R_T + (R_T + 95) * math.sin(a)) for a in [2 * math.pi * i / 96 for i in range(96)]]
            open_ = [(s + (R_T + 48) * math.cos(a), R_T + (R_T + 48) * math.sin(a)) for a in [2 * math.pi * i / 96 for i in range(96)]]
            for a, b in ((550, 1300), (-1300, -550)):
                patches.append(shell_patch(body, 'car_arch', st.prism('c', [P(*p) for p in arch], a, b, 'y'), trim, 4.0))
                for o in [body] + [p for p in patches if p.name.startswith(('car_cladding', 'car_arch'))]:
                    st.boolean(o, st.prism('c', [P(*p) for p in open_], a, b, 'y'), 'DIFFERENCE')
            for sg in (1, -1):
                n, r = 64, R_T + 46
                ang = [math.radians(-14 + 208 * i / n) for i in range(n + 1)]
                vs = [(FRONT - s + r * math.cos(t), sg * y, GROUND + R_T + r * math.sin(t)) for y in (560, 915) for t in ang]
                fs = [(i, i + 1, n + 2 + i, n + 1 + i) for i in range(n)] + [tuple(range(n + 1))]
                st.mesh('car_well', vs, fs, trim)
        # door shut lines
        line = 3.5
        for pts in ([(1850, 380), (1850, 1020), (1905, 1062)], [(2645, 380), (2645, 1560)], [(3300, 380), (3330, 640), (3500, 900), (3480, 1100)], [(1850, 382), (3300, 382)]):
            for (s0, z0), (s1, z1) in zip(pts, pts[1:]):
                L = math.hypot(s1 - s0, z1 - z0); nx, nz = -(z1 - z0) / L * line / 2, (s1 - s0) / L * line / 2
                q = [(s0 + nx, z0 + nz), (s1 + nx, z1 + nz), (s1 - nx, z1 - nz), (s0 - nx, z0 - nz)]
                for a, b in ((820, 1000), (-1000, -820)):
                    st.boolean(body, st.prism('c', [P(*p) for p in q], a, b, 'y'), 'DIFFERENCE')
        # lower intake, rear bumper, handles
        it = [(y, GROUND + z) for y, z in st.round_poly([(-620, 345), (-560, 430), (560, 430), (620, 345)], 20)]
        patches.append(shell_patch(body, 'car_intake', st.prism('c', it, FRONT - 300, FRONT + 60, 'x'), trim, 1.5))
        rb = [(y, GROUND + z) for y, z in st.round_poly([(-900, 300), (-900, 560), (900, 560), (900, 300)], 40)]
        patches.append(shell_patch(body, 'car_rear_bumper', st.prism('c', rb, FRONT - 4760, FRONT - 4420, 'x'), trim, 2.2))
        for sg in (1, -1):
            for s0 in (2480, 3215):
                bpy.ops.mesh.primitive_cube_add(size=1, location=((FRONT - s0) * st.M, sg * .941, (GROUND + 905) * st.M))
                o = bpy.context.object; o.name = 'car_handle'; o.scale = (.19, .022, .026); o.data.materials.append(mp)
                m = o.modifiers.new('b', 'BEVEL'); m.width, m.segments = .008, 4
        # mirrors
        for sg in (1, -1):
            bpy.ops.mesh.primitive_uv_sphere_add(segments=48, ring_count=24, location=((FRONT - 1840) * st.M, sg * 1.03, (GROUND + 1110) * st.M))
            o = bpy.context.object; o.name = 'car_mirror'; o.scale = (.075, .115, .075); o.data.materials.append(mp)
            for p in o.data.polygons:
                p.use_smooth = True
            bpy.ops.mesh.primitive_cube_add(size=1, location=((FRONT - 1855) * st.M, sg * .935, (GROUND + 1065) * st.M))
            o = bpy.context.object; o.name = 'car_mirror_arm'; o.scale = (.05, .12, .03); o.data.materials.append(trim)
        # roof rails
        for sg in (1, -1):
            pts = ROOF_RAIL
            cu = bpy.data.curves.new('rail', 'CURVE'); cu.dimensions = '3D'; cu.bevel_depth = .015; cu.bevel_resolution = 6
            sp = cu.splines.new('BEZIER'); sp.bezier_points.add(len(pts) - 1)
            for bp, (s, z) in zip(sp.bezier_points, pts):
                x, zz = P(s, z); bp.co = (x * st.M, sg * RAIL_Y * st.M, (zz - 8) * st.M); bp.handle_left_type = bp.handle_right_type = 'AUTO'
            o = bpy.data.objects.new('car_rail', cu); bpy.context.collection.objects.link(o); cu.materials.append(trim)
    for o in [body] + patches:
        smooth_by_angle(o, 32)
    wheels()
    return body


def towers(xs, z_bar=-30.0):
    """Feet of the crossbars on the roof rails. xs: middle of each crossbar, z_bar: its underside."""
    m = st.mat('car_tower', (.02, .021, .023), rough=.45)
    for x in xs:
        s = FRONT - x
        (s0, z0), (s1, z1) = next((a, b) for a, b in zip(ROOF_RAIL, ROOF_RAIL[1:]) if a[0] <= s <= b[0])
        z = GROUND + z0 + (z1 - z0) * (s - s0) / (s1 - s0) - 8
        side = [(x - 34, z_bar + 14), (x + 34, z_bar + 14), (x + 46, z - 4), (x + 40, z - 22), (x - 40, z - 22), (x - 46, z - 4)]
        for sg in (1, -1):
            o = st.prism('car_tower', st.round_poly(side, 9), sg * RAIL_Y - 27, sg * RAIL_Y + 27, 'y')
            o.data.materials.append(m)
            b = o.modifiers.new('b', 'BEVEL'); b.width, b.segments, b.limit_method = .006, 3, 'ANGLE'


if __name__ == '__main__':
    import sys
    st.reset(samples=16, w=960, h=540, threads=2)
    st.world('E9EDF0', 'AEB7BE', .55)
    build(level=3)
    st.floor(GROUND * st.M, catcher=True)
    st.area('key', (2, -5, 5), (0, 0, -.8), 5, 420, size_y=2)
    st.area('fill', (-5, 5, 5), (0, 0, -.8), 6, 160)
    v = sys.argv[1] if len(sys.argv) > 1 else 'q'
    if v == 'q':
        st.camera((6.6, -5.6, .9), (0.1, 0, -.95), 52)
    elif v == 's':
        st.camera((0, -12, -.4), (0, 0, -.9), 80)
    else:
        st.camera((-6.6, -5.6, 1.3), (-.1, 0, -.95), 52)
    p = sys.argv[2] if len(sys.argv) > 2 else f'car_{v}.png'
    st.render(p); st.backdrop(p, p)

"""Heat sink, duct, fans, solar load and box air of the RK1 compute box.

Needs results/power.json (power.py)."""
import json
import math

import numpy as np
from scipy.interpolate import PchipInterpolator
from scipy.optimize import brentq
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import splu

import common as c
from common import plt

spec = c.load_spec()
E, T, C, BX = spec['environment'], spec['thermal'], spec['compute'], spec['enclosure']['compute_box']
HS = T['heatsink']
VARS = ('T4000', 'T5000')
LIM = {v: C[v]['ttp_max_c'] for v in VARS}
QMOD = {v: C[v]['power_max_w'] for v in VARS}
power = json.loads((c.RES / 'power.json').read_text())
QBOX = {v: power['budget'][v]['worst']['heat_in_box_w'] - QMOD[v] for v in VARS}
AMB = E['ambient_c'][1]

# ---------------------------------------------------------------- assumptions
# Values marked CAD were read from mechanical/cad/params.py and thermal.py on 2026-12-23.
FANS = {   # one fan at 24 V, from search excerpts of the maker pages (research ME-43, ME-46, ME-45)
    'Sanyo Denki 9WPA0824P4G001': dict(q=2.32 / 60, p=210.0, w=8.64),              # 80 x 80 x 25 mm, the depth used in the CAD
    'Wakefield DC0803824H2B': dict(q=84.8 * 4.71947e-4, p=0.89 * 249.089, w=11.28),
    'Delta PFB0824UHEP6': dict(q=96.8 * 4.71947e-4, p=1.148 * 249.089, w=None),
}
FAN = 'Sanyo Denki 9WPA0824P4G001'
CURVE_Q = [0, .2, .4, .6, .8, 1.0]             # normalised axial fan curve with a stall dip, assumed: no maker curve was available
CURVE_P = [1, .80, .63, .50, .30, 0.0]
CURVE = PchipInterpolator(CURVE_Q, CURVE_P)
VOLT = spec['power']['main_bus']['v'] / 24.0
K_AL, K_BASE = 167.0, 167.0                    # W/mK, 6061-T6: the CAD machines lid and fins from one 6061 plate; 6063-T5 would give 201
TTP = (0.100, 0.087)                           # m, along x and y
TIM = {'gel 0.6 mm': 0.6e-3 / 7.5 * 1e4, 'phase change pad': 0.30}      # C cm2/W; CAD: 7.5 W/mK gel, 0.6 mm; pad: PTM7950 at 0.2 mm bond line
R_PED = 8.65e-3 / (167 * TTP[0] * TTP[1])      # C/W, 8.65 mm pedestal under the lid (CAD)
MODULE_AT = (0.0, 0.0106)                      # m, module centre relative to the fin field (CAD)
COVER_GAP = 1.0                                # mm between fin tips and duct cover (CAD)
K_DUCT = 3.0                                   # intake mesh, two bends, outlet; on the duct face velocity
K_DUCT_FOULED = 10.0
K_ROTOR = 6.0                                  # stopped rotor, on the fan annulus area
A_ROTOR = 0.0035                               # m2
DCP_RAM = 0.30                                 # pressure coefficient difference between intake and outlet when driving
SOLAR_A = {'new white skin': 0.30, 'aged or dirty skin': 0.60}
RECIRC = 0.05                                  # share of outlet air drawn in again when standing
INTAKE_K = 2.0                                 # K, warm air layer over the car roof when standing in the sun
R_NAT = 0.66                                   # C/W, sink with fans off and no wind: twice the 0.33 C/W of a vertical 200 x 250 x 40 mm profile (ME-40)
PHI_WALL = 0.5                                 # share of the box electronics heat that goes into floor and walls through gap pads
H_IN, H_OUT_STAND, H_OUT_DRIVE = 8.0, 8.0, 15.0        # W/m2K, natural convection plus radiation inside and around the box
G_JOINT = 5.0                                  # W/K, box walls to sink base through the bolted joint and the side walls


def air(t):
    k = t + 273.15
    rho = 101325 / (287.05 * k)
    mu = 1.458e-6 * k ** 1.5 / (k + 110.4)
    kf = 0.0263 * (k / 300) ** 0.86
    return rho, mu, kf, 1007.0


class Sink:
    def __init__(s, base=HS['base'][2], h=HS['fin_height'], t=HS['fin_thickness'], pitch=HS['fin_pitch'], L=HS['base'][0], W=HS['base'][1], bypass=COVER_GAP,
                 width_open=None, h_blocked=0.1):
        s.tb, s.H, s.t, s.p, s.L, s.W = base / 1e3, h / 1e3, t / 1e3, pitch / 1e3, L / 1e3, W / 1e3
        s.b = s.p - s.t
        s.bypass = bypass / 1e3
        s.open = (width_open or W) / 1e3
        s.h_blocked = h_blocked
        s.n = s.open / s.p
        s.Af = s.n * s.b * s.H
        s.Dh = 2 * s.b * s.H / (s.b + s.H)

    def dp(s, q, ta, kduct=K_DUCT):
        """Pressure loss of sink and duct for a total flow q."""
        qf = s.split(q, ta)
        rho = air(ta)[0]
        vd = q / (s.W * (s.H + s.tb))
        return s.dp_fins(qf, ta) + kduct * rho * vd ** 2 / 2

    def dp_fins(s, qf, ta):
        rho, mu, _, _ = air(ta)
        v = max(qf, 1e-6) / s.Af
        re = rho * v * s.Dh / mu
        a = s.b / s.H
        fre = 24 * (1 - 1.3553 * a + 1.9467 * a ** 2 - 1.7012 * a ** 3 + .9564 * a ** 4 - .2537 * a ** 5)
        lp = s.L / (s.Dh * re)
        f = math.hypot(3.44 / math.sqrt(lp), fre) / re
        if re > 2300:
            f = max(f, .079 * re ** -.25)
        sig = s.Af / (s.W * s.H)
        return (.42 * (1 - sig ** 2) + (1 - sig) ** 2 + 4 * f * s.L / s.Dh) * rho * v ** 2 / 2

    def split(s, q, ta):
        if s.bypass <= 0:
            return q
        rho = air(ta)[0]
        ab = s.W * s.bypass
        kb = 1.5 + .035 * s.L / (2 * s.bypass)
        g = lambda x: s.dp_fins(q * x, ta) - kb * rho * (q * (1 - x) / ab) ** 2 / 2
        return q * (brentq(g, 1e-4, 1 - 1e-6) if g(1e-4) < 0 else 1e-4)

    laminar_only = False

    def h(s, qf, ta):
        rho, mu, kf, cp = air(ta)
        v = max(qf, 1e-6) / s.Af
        re = rho * v * s.Dh / mu
        pr = mu * cp / kf
        gz = s.Dh / s.L * re * pr
        lam = 7.54 + .03 * gz / (1 + .016 * gz ** (2 / 3))
        nu = lam
        if re > 2300 and not s.laminar_only:
            r = max(re, 4000)
            f = (.79 * math.log(r) - 1.64) ** -2
            tur = f / 8 * (r - 1000) * pr / (1 + 12.7 * math.sqrt(f / 8) * (pr ** (2 / 3) - 1)) * (1 + (s.Dh / s.L) ** (2 / 3))
            w = min(1, (re - 2300) / 1700)
            nu = lam + w * (tur - lam)
        return nu * kf / s.Dh, re, v

    def h_eff(s, h):
        """Conductance per base area, fin efficiency included."""
        m = math.sqrt(2 * h / (K_AL * s.t))
        eta = math.tanh(m * s.H) / (m * s.H)
        return h * (2 * eta * s.H + s.b) / s.p, eta

    def solve(s, qf, ta, natural=None, dead_half=False, centre=(0.0, 0.0), n=(50, 40)):
        """2D conduction in the base with air heating up along x. Returns unit responses of the module and of the ring at the edge."""
        nx, ny = n
        dx, dy = s.L / nx, s.W / ny
        rho, _, _, cp = air(ta)
        x = (np.arange(nx) + .5) * dx - s.L / 2
        y = (np.arange(ny) + .5) * dy - s.W / 2
        if natural is None:
            hc, re, v = s.h(qf, ta)
            he, eta = s.h_eff(hc)
        else:
            hc, re, v, eta = 0, 0, 0, 1
            he = 1 / (natural * s.L * s.W)
        heat = np.full(ny, he)
        flow = np.ones(ny)
        if s.open < s.W and natural is None:
            mid = np.abs(y) < (s.W - s.open) / 2
            heat[mid], flow[mid] = he * s.h_blocked, 0
        if dead_half:
            heat[y > 0], flow[y > 0] = 1 / (R_NAT * s.L * s.W), 0
        mcp = 0 if natural is not None else rho * qf * cp / max(1, (flow > 0).sum())
        idx = lambda i, j: i * ny + j
        N = nx * ny
        r, cc, d = [], [], []

        def add(a, b, val):
            r.append(a)
            cc.append(b)
            d.append(val)
        gx, gy = K_BASE * s.tb * dy / dx, K_BASE * s.tb * dx / dy
        for i in range(nx):
            for j in range(ny):
                a = idx(i, j)
                for ii, jj, g in ((i + 1, j, gx), (i - 1, j, gx), (i, j + 1, gy), (i, j - 1, gy)):
                    if 0 <= ii < nx and 0 <= jj < ny:
                        add(a, a, g)
                        add(a, idx(ii, jj), -g)
                ua = heat[j] * dx * dy
                if natural is None and flow[j] > 0:
                    eps = 1 - math.exp(-ua / mcp)
                    g = mcp * eps                      # heat to air = g (T - Tin of the cell)
                    add(a, a, g)
                    add(a, N + a, -g)
                    add(N + a, N + a, 1.0)             # inlet temperature of cell i, relative to the intake
                    if i > 0:
                        p = idx(i - 1, j)
                        add(N + a, N + p, -(1 - eps))
                        add(N + a, p, -eps)
                else:
                    add(a, a, ua)
                    add(N + a, N + a, 1.0)
        A = splu(coo_matrix((d, (r, cc)), shape=(2 * N, 2 * N)).tocsc())
        X, Y = np.meshgrid(x, y, indexing='ij')
        fx = np.clip((TTP[0] / 2 - np.abs(X - centre[0])) / dx + .5, 0, 1)
        fy = np.clip((TTP[1] / 2 - np.abs(Y - centre[1])) / dy + .5, 0, 1)
        wm = fx * fy
        wm /= wm.sum()
        ring = np.zeros((nx, ny))
        ring[[0, -1], :] = 1
        ring[:, [0, -1]] = 1
        ring /= ring.sum()
        res = {}
        for name, w in (('mod', wm), ('ring', ring)):
            sol = A.solve(np.concatenate([w.ravel(), np.zeros(N)]))[:N].reshape(nx, ny)
            res[name] = dict(field=sol, max_ttp=sol[wm > wm.max() * .4].max(), mean_ttp=(sol * wm).sum(), mean_ring=(sol * ring).sum(), mean=sol.mean())
        res.update(h=hc, re=re, v=v, eta=eta, x=x, y=y)
        return res


def fan_p(q, ta, fan=FAN, volt=VOLT):
    f = FANS[fan]
    x = np.asarray(q) / (f['q'] * volt)
    return np.where(x <= 1, CURVE(np.clip(x, 0, 1)), -1.0) * f['p'] * volt ** 2 * air(ta)[0] / 1.204


def flow(s, ta, mode='both', kduct=K_DUCT, speed=0.0, fan=FAN):
    """Air flow through sink and bypass, m3/s, and the pressure at the fans."""
    rho = air(ta)[0]
    leak = lambda dp: A_ROTOR * math.sqrt(2 * max(dp, 0) / (rho * K_ROTOR))
    if mode == 'both':
        q = brentq(lambda q: float(fan_p(q / 2, ta, fan)) - s.dp(q, ta, kduct), 1e-5, 2 * FANS[fan]['q'])
    elif mode == 'one, open rotor':
        def f(q):
            d = s.dp(q, ta, kduct)
            return float(fan_p(q + leak(d), ta, fan)) - d
        q = brentq(f, 1e-5, FANS[fan]['q'])
    elif mode in ('one, flap', 'one, divider'):
        q = brentq(lambda q: float(fan_p(q, ta, fan)) - s.dp(q, ta, kduct), 1e-5, FANS[fan]['q'])
    elif mode == 'ram':
        pr = DCP_RAM * rho * (speed / 3.6) ** 2 / 2
        q = brentq(lambda q: pr - s.dp(q, ta, kduct) - K_ROTOR * rho * (q / 2 / A_ROTOR) ** 2 / 2, 1e-6, .2)
    else:
        return 0.0, 0.0
    return q, s.dp(q, ta, kduct)


def skin_and_cavity(ta, absorb, driving, box_w):
    """Skin temperature and air temperature between skin, box and car roof."""
    area = spec['frame']['envelope'][0] * spec['frame']['envelope'][1] / 1e6 if 'envelope' in spec.get('frame', {}) else 1.08 * 1.12
    ho = 40.0 if driving else 8.0
    vent = 40.0 if driving else 5.5              # W/K, air exchange through gaps, assumed
    hi = 5.0
    sky = ta - 15 + 273.15
    ts, tc = ta + 10, ta + 3
    for _ in range(60):
        rad = .9 * c.SIGMA * ((ts + 273.15) ** 4 - sky ** 4)
        hr = 4 * .9 * c.SIGMA * (ts + 273.15) ** 3
        g = absorb * E['solar_w_m2'] - ho * (ts - ta) - rad - hi * (ts - tc)
        ts += g / (ho + hr + hi)
        tc = (hi * area * ts + hi * area * (ta + (0 if driving else 5)) + vent * ta + box_w) / (2 * hi * area + vent)
    return ts, tc


A_IN = dict(floor=.292 * .312, side=2 * (.292 + .312) * .074, lid=.292 * .312 - .25 * .2, under=.25 * .2 - TTP[0] * TTP[1])
A_OUT = .300 * .320 + 2 * (.300 + .320) * .082


def case(s, var, ta=AMB, mode='both', speed=0.0, absorb=.30, kduct=K_DUCT, fan=FAN, qmod=None, qbox=None, centre=MODULE_AT,
         dead_half=False, h_in=H_IN, phi=PHI_WALL, tim='gel 0.6 mm'):
    """Steady state of module, sink, box and skin."""
    qm = QMOD[var] if qmod is None else qmod
    qe = QBOX[var] if qbox is None else qbox
    driving = speed > 0
    q, dp = flow(s, ta, mode, kduct, speed, fan)
    qf = s.split(q, ta) if q > 0 else 0
    r = s.solve(qf, ta, natural=R_NAT if q <= 0 else None, dead_half=dead_half or mode == 'one, divider', centre=centre)
    rho = air(ta)[0]
    hout = H_OUT_DRIVE if driving else H_OUT_STAND
    box_out, rise = 5.0, 0.0
    for _ in range(40):
        ts, tc = skin_and_cavity(ta, absorb, driving, box_out)
        warm = (FANS[fan]['w'] or 11.3) * (2 if mode == 'both' else 1) / (rho * q * 1007) if q > 0 and mode != 'ram' else 0       # fans push air into the fins
        tin = ta + warm + (0 if driving else INTAKE_K + RECIRC * rise)
        gi = h_in * (A_IN['floor'] + A_IN['side'] + A_IN['lid'])
        gu = h_in * A_IN['under']
        go = hout * A_OUT
        # unknowns: box air, walls, heat of the box into the sink edge
        rr, rm = r['ring']['mean_ring'], r['mod']['mean_ring']
        M = np.array([[gi + gu, -gi, -gu * rr], [-gi, gi + go + G_JOINT, -G_JOINT * rr], [-gu, -G_JOINT, 1 + (G_JOINT + gu) * rr]])
        base = tin + rm * qm
        b = np.array([(1 - phi) * qe + gu * base, phi * qe + go * tc + G_JOINT * base, -(G_JOINT + gu) * base])
        tb, tw, qs = np.linalg.solve(M, b)
        box_out = go * (tw - tc)
        rise = (qm + qs) / (rho * q * 1007) if q > 0 else 0
    tb_max = tin + r['mod']['max_ttp'] * qm + r['ring']['mean_ttp'] * qs
    r_joint = TIM[tim] / (TTP[0] * TTP[1] * 1e4) + R_PED
    ttp = tb_max + r_joint * qm
    return dict(ttp_c=ttp, limit_c=LIM[var], margin_k=LIM[var] - ttp, ambient_at_limit_c=ta + LIM[var] - ttp, met_at_50=bool(ttp <= LIM[var]),
                r_ttp_to_ambient=(ttp - ta) / qm, r_sink_only=(tb_max - tin - r['ring']['mean_ttp'] * qs) / qm, flow_m3h=q * 3600, flow_cfm=q / 4.71947e-4, dp_pa=dp, fin_velocity=r['v'], reynolds=r['re'],
                h=r['h'], fin_efficiency=r['eta'], air_rise_k=rise, box_heat_into_sink_w=qs, box_air_c=tb, box_wall_c=tw, skin_c=ts, cavity_c=tc, intake_c=tin,
                max_module_w_at_ambient=qm + (LIM[var] - ttp) / (r['mod']['max_ttp'] + r_joint), joint_c_per_w=r_joint), r


CASES = [
    ('Both fans, standing in the sun', dict()),
    ('Both fans, aged skin', dict(absorb=.60)),
    ('Both fans, intake mesh fouled', dict(kduct=K_DUCT_FOULED)),
    ('Both fans, driving 100 km/h', dict(speed=100.0)),
    ('One fan failed, rotor open', dict(mode='one, open rotor')),
    ('One fan failed, back-draught flap', dict(mode='one, flap')),
    ('Fans off, driving 100 km/h', dict(mode='ram', speed=100.0)),
    ('Fans off, driving 50 km/h', dict(mode='ram', speed=50.0)),
    ('Fans off, standing', dict(mode='off')),
]


def table(s):
    out = {}
    for name, kw in CASES:
        out[name] = {v: case(s, v, **kw)[0] for v in VARS}
    return out



# ---------------------------------------------------------------- run
s0 = Sink()
base = table(s0)
STIR = dict(h_in=20.0, phi=0.8)                # small internal fan and gap pads under the hot parts

mast_d = spec['enclosure']['mast']['base_diameter']
gap = spec['envelope']['body_height'] - spec['enclosure']['skin']['thickness'] - (BX['position_z_bottom'] + BX['outer'][2]) - HS['fin_height']
sl = Sink()
sl.laminar_only = True
K_KEEP = K_AL, K_BASE
variants = {
    'design': base[CASES[0][0]],
    f'no duct cover, {gap:.0f} mm open above the fins': {v: case(Sink(bypass=gap), v)[0] for v in VARS},
    f'mast foot {mast_d} mm standing on the lid (spec height_z 94)': {v: case(Sink(width_open=HS['base'][1] - mast_d), v)[0] for v in VARS},
    'phase change pad instead of gel': {v: case(s0, v, tim='phase change pad')[0] for v in VARS},
    'laminar correlation only': {v: case(sl, v)[0] for v in VARS},
    'Wakefield DC0803824H2B fans': {v: case(s0, v, fan='Wakefield DC0803824H2B')[0] for v in VARS},
    'Delta PFB0824UHEP6 fans': {v: case(s0, v, fan='Delta PFB0824UHEP6')[0] for v in VARS},
}
K_AL = K_BASE = 201.0
variants['6063-T5 as in the spec'] = {v: case(s0, v)[0] for v in VARS}
K_AL, K_BASE = K_KEEP

# recommended: 8 mm lid under 38 mm fins in the same total height, phase change pad, stirred box air
REC = dict(base=8, h=38)
REC_KW = dict(tim='phase change pad')
sr = Sink(**REC)
rec = {name: {v: case(sr, v, **{**kw, **STIR, **REC_KW})[0] for v in VARS} for name, kw in CASES}
stir_only = {v: case(s0, v, **STIR)[0] for v in VARS}

sweep = {}
for h in (25, 30, 35, 40, 45):
    sweep[h] = [(p, case(Sink(h=h, pitch=p), 'T5000')[0]['margin_k']) for p in (3.5, 4, 4.5, 5, 6, 7, 8, 10, 12)]
sweep_base = {b: {v: case(Sink(base=b), v)[0]['margin_k'] for v in VARS} for b in (4, 5, 6, 8, 10, 12)}

# model checks: energy balance and grid
qf0, _ = flow(s0, AMB)
chk = s0.solve(s0.split(qf0, AMB), AMB)
rho0 = air(AMB)[0]
hh = s0.h_eff(chk['h'])[0]
fine = s0.solve(s0.split(qf0, AMB), AMB, n=(100, 80))
qf0 = s0.split(qf0, AMB)
checks = dict(max_ttp_coarse_c_per_w=chk['mod']['max_ttp'], max_ttp_fine_c_per_w=fine['mod']['max_ttp'],
              mean_rise_c_per_w=chk['mod']['mean'], mean_rise_from_effectiveness_c_per_w=1 / (rho0 * qf0 * 1007 * (1 - math.exp(-hh * s0.L * s0.W / (rho0 * qf0 * 1007)))))

# speed that keeps the plate below its limit with both fans off, for two pressure coefficients
ram = {}
for dcp in (0.1, 0.3):
    DCP_RAM_OLD, DCP_RAM = DCP_RAM, dcp
    ram[str(dcp)] = {}
    for v in VARS:
        f = lambda k: case(s0, v, mode='ram', speed=k)[0]['margin_k']
        ram[str(dcp)][v] = brentq(f, 5, 200) if f(5) < 0 < f(200) else None
    DCP_RAM = DCP_RAM_OLD

# time to the limit after both fans stop
fins_n = HS['base'][1] / HS['fin_pitch']
m_sink = (HS['base'][0] * HS['base'][1] * HS['base'][2] + fins_n * HS['fin_thickness'] * HS['fin_height'] * HS['base'][0]) * 2.70e-6
t_fail = {v: m_sink * 900 * base[CASES[0][0]][v]['margin_k'] / (QMOD[v] + base[CASES[0][0]][v]['box_heat_into_sink_w']) for v in VARS}

# mast and lidar: half of the lidar heat goes into the mast, 0.5 x 22 W plus sun on a white mast
z0, z1 = spec['enclosure']['mast']['height_z']
dm = (spec['enclosure']['mast']['base_diameter'] + spec['enclosure']['mast']['top_diameter']) / 2e3
a_m = math.pi * dm * (z1 - z0) / 1e3
q_m = .5 * spec['sensors']['lidar']['units'][0]['power_w']['max'] + spec['power']['budget_w']['rk_nav'] + .3 * E['solar_w_m2'] * dm * (z1 - z0) / 1e3
mast = {'standing': AMB + q_m / (10 * a_m), 'driving': AMB + q_m / (40 * a_m), 'heat_w': q_m, 'area_m2': a_m}

# parked and off in the sun
soak = {k: dict(zip(('skin_c', 'cavity_c'), skin_and_cavity(AMB, a, False, 0.0))) for k, a in SOLAR_A.items()}

# coldest start: sink warms with fans off
cold = {v: E['ambient_c'][0] + R_NAT * QMOD[v] for v in VARS}

out = dict(assumptions=dict(fan=FAN, fan_data={k: dict(flow_m3h=v['q'] * 3600, pressure_pa=v['p']) for k, v in FANS.items()}, k_duct=K_DUCT, k_duct_fouled=K_DUCT_FOULED,
                            k_rotor=K_ROTOR, tim_c_cm2_per_w=TIM, pedestal_c_per_w=R_PED, aluminium_w_per_mk=K_AL, dcp_ram=DCP_RAM, natural_c_per_w=R_NAT, recirculation=RECIRC, intake_warm_layer_k=INTAKE_K,
                            solar_absorptance=SOLAR_A, joint_w_per_k=G_JOINT, box_heat_w=QBOX, h_inside=H_IN, wall_share=PHI_WALL, stirred=STIR),
           targets=T['ttp_to_ambient_target_c_per_w'], as_specified=base, variants=variants, recommended_geometry={**REC, **REC_KW}, recommended=rec, stirred_box_only=stir_only,
           sweep_t5000_margin={str(k): v for k, v in sweep.items()}, sweep_base_margin=sweep_base, mast_c=mast, hot_soak=soak, cold_start_sink_c=cold,
           cover_gap_mm=gap, checks=checks, speed_needed_fans_off_kmh=ram, sink_mass_kg=m_sink, seconds_to_limit_after_fan_stop=t_fail)
c.write_results('thermal', out)

# ---------------------------------------------------------------- figures
fig, ax = plt.subplots(figsize=(7.6, 4.8))
q = np.linspace(0, 2 * FANS[FAN]['q'] * .98, 300)
qh = q * 3600
ax.plot(qh, np.where(fan_p(q / 2, AMB) >= 0, fan_p(q / 2, AMB), np.nan), color=c.BLUE, label='Two fans')
ax.plot(qh, np.where(fan_p(q, AMB) >= 0, fan_p(q, AMB), np.nan), color=c.AQUA, label='One fan, other closed by a flap')
for k, ls, lab in ((K_DUCT, '-', 'Sink and duct'), (K_DUCT_FOULED, (0, (4, 3)), 'Sink and duct, fouled mesh')):
    ax.plot(qh[1:], [s0.dp(x, AMB, k) for x in q[1:]], color=c.ORANGE, ls=ls, label=lab)
for mode, k in (('both', K_DUCT), ('one, flap', K_DUCT), ('both', K_DUCT_FOULED)):
    a, b = flow(s0, AMB, mode, k)
    ax.plot(a * 3600, b, 'o', color=c.INK, ms=8, mec='white', mew=1.6, zorder=5)
    ax.annotate(f'{a * 3600:.0f} m³/h, {b:.0f} Pa', (a * 3600, b), xytext=((26, 0) if k == K_DUCT else (15, 9)) if mode == 'both' else (12, -7), textcoords='offset points', fontsize=9.5, va='center')
ax.set_ylim(0, 215)
ax.set_xlim(0, 290)
ax.set_xlabel('Air flow (m³/h)')
ax.set_ylabel('Static pressure (Pa)')
fig.legend(*ax.get_legend_handles_labels(), loc='outside upper left', ncols=2)
c.save(fig, 'thermal_fan_curve')

fig, ax = plt.subplots(figsize=(9.6, 5.0))
names = [n for n, _ in CASES]
y = np.arange(len(names))
for v, col, dy in (('T4000', c.BLUE, -.17), ('T5000', c.ORANGE, .17)):
    val = [base[n][v]['ambient_at_limit_c'] for n in names]
    ax.barh(y + dy, val, height=.30, color=col, label=v)
    for a, b in zip(y + dy, val):
        ax.text(max(b, 0) + .8, a, f'{b:.0f}', va='center', fontsize=9.5)
ax.axvline(AMB, color=c.INK2, lw=1.4, ls=(0, (6, 4)))
ax.annotate(f'{AMB} °C target', (AMB, len(names) - .5), xytext=(6, 2), textcoords='offset points', fontsize=9, color=c.INK2)
ax.axvline(0, color=c.AXIS, lw=.8)
ax.set_yticks(y, names)
ax.invert_yaxis()
ax.set_xlim(-16, 75)
ax.set_xlabel('Ambient at which the transfer plate reaches its limit, module at full power (°C)')
ax.grid(axis='y', visible=False)
fig.legend(*ax.get_legend_handles_labels(), loc='outside upper left', ncols=2)
c.save(fig, 'thermal_cases')

fig, axs = plt.subplots(1, 2, figsize=(10.6, 4.3), sharey=True)
ta = np.array([0, 25, 50, 65.0])
SHOW = [(CASES[0], c.BLUE, 'both fans, standing'), (CASES[4], c.ORANGE, 'one fan failed'), (CASES[7], c.AQUA, 'fans off, 50 km/h'), (CASES[8], c.YELLOW, 'fans off, standing')]
curves = {}
for ax, v in zip(axs, VARS):
    for (n, kw), col, lab in SHOW:
        val = [case(s0, v, ta=t, **kw)[0]['ttp_c'] for t in ta]
        curves.setdefault(v, {})[lab] = val
        ax.plot(ta, val, color=col, label=lab)
    c.refline(ax, LIM[v], f'{LIM[v]} °C, plate limit', where=.52, ha='center')
    ax.axvline(AMB, color=c.INK2, lw=1.4, ls=(0, (6, 4)))
    ax.text(AMB - .8, 6, f'{AMB} °C ambient', rotation=90, ha='right', va='bottom', fontsize=9, color=c.INK2)
    ax.set_title(f'{v} at {QMOD[v]} W')
    ax.set_xlabel('Ambient temperature (°C)')
    ax.set_xlim(0, 65)
    ax.set_ylim(0, 130)
axs[0].set_ylabel('Transfer plate temperature (°C)')
axs[0].legend(loc='upper left')
c.save(fig, 'thermal_ttp_vs_ambient')
out['ttp_vs_ambient'] = dict(ambient=ta, **curves)
c.write_results('thermal', out)

from matplotlib.colors import LinearSegmentedColormap
from matplotlib.patches import Circle, Rectangle
CM = LinearSegmentedColormap.from_list('blues', ['#eef5fe'] + c.BLUES)
fig, axs = plt.subplots(1, 2, figsize=(11.4, 4.5))
fields = []
for s, kw in ((s0, {}), (sr, REC_KW)):
    r, sol = case(s, 'T5000', **kw)
    fields.append((r['intake_c'] + sol['mod']['field'] * QMOD['T5000'] + sol['ring']['field'] * r['box_heat_into_sink_w'], sol))
lo, hi = min(f.min() for f, _ in fields), max(f.max() for f, _ in fields)
lo, hi = math.floor(lo), math.ceil(hi)
for ax, (f, sol), nm in zip(axs, fields, (f"As specified: {HS['base'][2]} mm base", f"Recommended: {REC['base']} mm base")):
    im = ax.contourf(sol['x'] * 1e3, sol['y'] * 1e3, f.T, levels=np.arange(lo, hi + .5, 1), cmap=CM, extend='neither')
    ax.add_patch(Rectangle((-TTP[0] * 500, -TTP[1] * 500 + MODULE_AT[1] * 1e3), TTP[0] * 1e3, TTP[1] * 1e3, fill=False, ec='white', lw=1.6))
    ax.text(0, TTP[1] * 500 + MODULE_AT[1] * 1e3 + 4, 'module', color=c.INK, ha='center', fontsize=9.5)
    ax.annotate(f'max {f.max():.1f} °C', (sol['x'][np.unravel_index(f.argmax(), f.shape)[0]] * 1e3, MODULE_AT[1] * 1e3), color='white', ha='center', fontsize=9.5)
    ax.set_aspect('equal')
    ax.grid(False)
    ax.set_title(nm)
    ax.set_xlabel('x along the air flow, intake left (mm)')
axs[0].set_ylabel('y (mm)')
cb = fig.colorbar(im, ax=axs, shrink=.85, aspect=24)
cb.set_label('Sink base temperature (°C), T5000, 50 °C ambient', color=c.INK2)
cb.outline.set_visible(False)
c.save(fig, 'thermal_base_map')

fig, axs = plt.subplots(1, 2, figsize=(11, 4.3))
ax = axs[0]
for h, col in zip((25, 30, 35, 40, 45), c.BLUES[1:]):
    a = np.array(sweep[h])
    ax.plot(a[:, 0], a[:, 1], color=col, label=f'{h} mm')
p0 = HS['fin_pitch']
m0 = base[CASES[0][0]]['T5000']['margin_k']
ax.plot(p0, m0, 'o', color=c.ORANGE, ms=9, mec='white', mew=1.6, zorder=5)
ax.annotate('spec', (p0, m0), xytext=(4, 9), textcoords='offset points', fontsize=9.5)
ax.set_xlabel('Fin pitch (mm)')
ax.set_ylabel('Margin to the plate limit at 50 °C (K)')
ax.set_title('Fin pitch and height, T5000, two fans')
ax.legend(title='Fin height', loc='lower left', ncols=2, alignment='left')
ax.set_ylim(0, 16)
ax = axs[1]
grp = [('Box air, T4000', base[CASES[0][0]]['T4000']['box_air_c'], stir_only['T4000']['box_air_c']),
       ('Box air, T5000', base[CASES[0][0]]['T5000']['box_air_c'], stir_only['T5000']['box_air_c'])]
for i, (n, a, b) in enumerate(grp):
    for j, (v, col, l) in enumerate(((a, c.BLUE, 'as specified'), (b, c.AQUA, 'gap pads on hot parts and internal fan'))):
        ax.bar(i + (j - .5) * .30, v, width=.27, color=col, label=l if i == 0 else None)
        ax.text(i + (j - .5) * .30, v - 2, f'{v:.0f}', ha='center', va='top', fontsize=9.5, color='white')
c.refline(ax, 70, '70 °C, SSD limit', where=.485, ha='center')
ax.set_xticks([0, 1], [g[0] for g in grp])
ax.set_ylim(0, 108)
ax.set_ylabel('Temperature at 50 °C ambient (°C)')
ax.set_title('Air inside the closed box, worst case')
ax.legend(loc='upper left')
ax.grid(axis='x', visible=False)
c.save(fig, 'thermal_sweep_box')

if __name__ == '__main__':
    a = base[CASES[0][0]]
    print('thermal: margin at 50 C', ', '.join(f"{v} {a[v]['margin_k']:+.1f} K" for v in VARS), '| box air', ', '.join(f"{a[v]['box_air_c']:.0f} C" for v in VARS))

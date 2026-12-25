"""Data rates, bus loads and recording time of the RK1 kit."""
import math

import numpy as np

import common as c
from common import plt

spec = c.load_spec()
S = spec['sensors']
cam = S['camera']['common']
units = S['camera']['units']
W, Hh = cam['resolution']
FPS = cam['fps']
out = {}

# ---------------------------------------------------------------- assumptions
BPP_YUV, BPP_NV12 = 16, 12                   # bits per pixel, YUV422 8 bit from the camera, NV12 after conversion
LANES, PORTS_PER_BOARD = 4, 2                # each deserializer board drives two CSI ports of four lanes
LANE_SAFE, LANE_MAX = 1.5, 2.5               # Gbit/s per lane: highest rate reported to work, D-PHY limit (research M29, M30)
LP_US = 1.0                                  # low-power gap plus headers per line, us
H265 = {'review quality': 0.10, 'training quality': 0.25}   # coded bits per pixel, assumed
NVME_TB, NVME_FILL = 4, 0.93                 # drive size, share usable after formatting and reserve
CYCLE = 0.055                                # s, radar measurement cycle (research R04)
TARGET_BYTES = 16                            # bytes per radar target, assumed: two 8 byte words
LISTS = [64, 128, 255]                       # targets per cycle; 255 is the largest count the driver message can carry
ETH_OVERHEAD = 1 + (8 + 14 + 4 + 12 + 20 + 8) / 1500.0      # preamble, MAC, FCS, gap, IP, UDP on 1,500 byte packets

# ---------------------------------------------------------------- cameras and CSI-2
pix = W * Hh
cam_bps = pix * BPP_YUV * FPS
line_bits_lane = (W * BPP_YUV / 8 + 6) * 8 / LANES


def port(n, lane_gbps):
    """Share of time a CSI port is busy with n cameras."""
    line_us = line_bits_lane / (lane_gbps * 1e3) + LP_US
    return n * Hh * FPS * line_us * 1e-6


csi = {}
for b, n in (('A', sum(u['board'] == 'A' for u in units)), ('B', sum(u['board'] == 'B' for u in units))):
    for p, k in enumerate((math.ceil(n / 2), n // 2)):
        csi[f'board {b} port {p + 1}'] = dict(cameras=k, active_gbps=k * cam_bps / 1e9, active_gbps_per_lane=k * cam_bps / 1e9 / LANES,
                                              load_pct_at_1p5=100 * port(k, LANE_SAFE), load_pct_at_2p5=100 * port(k, LANE_MAX))
what_if = {f'{n} cameras on one port': dict(active_gbps_per_lane=n * cam_bps / 1e9 / LANES, load_pct_at_1p5=100 * port(n, LANE_SAFE),
                                            load_pct_at_2p5=100 * port(n, LANE_MAX)) for n in (1, 2, 3, 4)}
out['camera'] = dict(count=len(units), pixels=pix, gbps_each_yuv422=cam_bps / 1e9, total_gbps_yuv422=len(units) * cam_bps / 1e9,
                     total_gbps_nv12=len(units) * pix * BPP_NV12 * FPS / 1e9, total_mpixel_s=len(units) * pix * FPS / 1e6,
                     encoder_load_4kp60=len(units) * pix * FPS / (3840 * 2160 * 60),
                     h265_mbps={k: len(units) * pix * FPS * v / 1e6 for k, v in H265.items()},
                     gmsl_3g_load_pct=100 * cam_bps * 1.02 / 2.6e9, csi_ports=csi, csi_what_if=what_if)


# ---------------------------------------------------------------- lidar
def ouster(ch, cols, hz, bytes_px=12):
    """Bit rate of the single-return 12 byte profile: 16 columns per packet, 32 byte head and foot, 12 byte column head."""
    pk = cols * hz / 16
    return pk * (32 + 32 + 16 * (12 + bytes_px * ch)) * 8


LMAX = 295e6      # datasheet maximum at 1024 x 10 Hz, 128 channels (research L12)
lidar = {}
for cols, hz in ((1024, 10), (1024, 20), (2048, 10), (2048, 20)):
    lidar[f'{cols}x{hz}'] = dict(points_s=128 * cols * hz, mbps_single_return=ouster(128, cols, hz) / 1e6,
                                 mbps_largest_profile=LMAX * cols * hz / 10240 / 1e6)
out['lidar'] = lidar


# ---------------------------------------------------------------- CAN
def classic_us(n, rate):
    """Worst-case time of an 11 bit classic frame with n data bytes, stuffing and 3 bit gap included."""
    g = 34 + 8 * n
    return (g + 13 + (g - 1) // 4) / rate * 1e6


def fd_us(n, nominal, fast):
    """Worst-case time of an 11 bit CAN FD frame with bit rate switch."""
    arb = 17 + 4 + 13                                # head to BRS, stuff bits, ACK to gap
    crc = 21 if n > 16 else 17
    body = 1 + 4 + 8 * n
    fast_bits = body + (body - 1) // 4 + 4 + crc + math.ceil((crc + 4) / 4) + 1
    return arb / nominal * 1e6 + fast_bits / fast * 1e6


def list_time(targets, mode):
    if mode == 'classic 500 kbit/s':
        return (1 + math.ceil(targets * TARGET_BYTES / 8)) * classic_us(8, 500e3)
    fast = {'FD 500 kbit/s and 2 Mbit/s': 2e6, 'FD 500 kbit/s and 5 Mbit/s': 5e6}[mode]
    per = 64 // TARGET_BYTES
    return fd_us(32, 500e3, fast) + math.ceil(targets / per) * fd_us(64, 500e3, fast)


MODES = ['classic 500 kbit/s', 'FD 500 kbit/s and 2 Mbit/s', 'FD 500 kbit/s and 5 Mbit/s']
can = {m: {str(t): dict(list_ms=list_time(t, m) / 1000, load_pct=list_time(t, m) / 1e6 / CYCLE * 100) for t in LISTS} for m in MODES}
max_t = {m: max((t for t in range(1, 2000) if list_time(t, m) / 1e6 / CYCLE <= 0.7), default=0) for m in MODES}
frames = 1 + math.ceil(255 / 4)
spi_mbps = 5 * frames / CYCLE * (72 + 12 + 10) * 8 / 1e6
out['can'] = dict(modes=can, targets_at_70pct_load=max_t, frames_per_s_five_radars=5 * frames / CYCLE, spi_mbps_five_radars=spi_mbps,
                  radar_payload_mbps=5 * 255 * TARGET_BYTES * 8 / CYCLE / 1e6, cycle_s=CYCLE, target_bytes=TARGET_BYTES)

# ---------------------------------------------------------------- RK-NET 1 Gbit/s uplink
os0 = ouster(32, 1024, 10)
sc = {
    'L0 at 1024 x 10 Hz': ouster(128, 1024, 10),
    'L0 at 2048 x 10 Hz': ouster(128, 2048, 10),
    'L0 at 2048 x 10 Hz and near pair': ouster(128, 2048, 10) + 2 * os0,
    'L0 at 2048 x 20 Hz and near pair': ouster(128, 2048, 20) + 2 * os0,
    'OS1 Max, 256 channels at 2048 x 10 Hz': ouster(256, 2048, 10),
    'L0 at 2048 x 10 Hz, largest profile': LMAX * 2,
    'L0 at 2048 x 10 Hz and near pair, largest profile': LMAX * 2 + 2 * LMAX / 4,
    'L0 at 2048 x 20 Hz, largest profile': LMAX * 4,
}
net = {k: dict(mbps=v * ETH_OVERHEAD / 1e6, load_pct=v * ETH_OVERHEAD / 1e9 * 100) for k, v in sc.items()}
pcie = 2.5e9 * 0.8 * 0.85                      # PCIe gen 1 x1 after line code and packet overhead, one direction
out['rk_net_uplink'] = dict(scenarios=net, pcie_c2_x1_usable_mbps=pcie / 1e6)

# ---------------------------------------------------------------- PCIe budget
lanes = [dict(use='NVMe drive', controller='C5', lanes=4, both=True), dict(use='RK-NET Ethernet controller', controller='C2', lanes=1, both=True),
         dict(use='M.2 key E slot', controller='C1', lanes=1, both=True), dict(use='FMC+ spare', controller='C3', lanes=2, both=True)]
out['pcie'] = dict(lanes=lanes, total=sum(x['lanes'] for x in lanes), available=8, mgbe={'T4000': 3, 'T5000': 4}, mgbe_used=1, nvenc={'T4000': 1, 'T5000': 2},
                   nvme_gen4_x4_gbytes_s=16e9 * 4 * 128 / 130 * 0.9 / 8 / 1e9)

# ---------------------------------------------------------------- recording
lid = ouster(128, 2048, 10)
rad = out['can']['radar_payload_mbps'] * 1e6
nav = 2e6
rec = {
    'all raw, YUV422': len(units) * cam_bps + lid + rad + nav,
    'all raw, NV12': len(units) * pix * BPP_NV12 * FPS + lid + rad + nav,
    'raw at 10 frames per second': len(units) * cam_bps / 3 + lid + rad + nav,
    'H.265 training quality': out['camera']['h265_mbps']['training quality'] * 1e6 + lid + rad + nav,
    'H.265 review quality': out['camera']['h265_mbps']['review quality'] * 1e6 + lid + rad + nav,
}
use = NVME_TB * 1e12 * NVME_FILL
out['recording'] = {k: dict(gbps=v / 1e9, mbytes_s=v / 8e6, hours_on_4tb=use / (v / 8) / 3600) for k, v in rec.items()}
out['uplink_10g'] = dict(usable_gbps=9.4, raw_yuv422_load_pct=100 * rec['all raw, YUV422'] / 9.4e9, raw_nv12_load_pct=100 * rec['all raw, NV12'] / 9.4e9)

# ---------------------------------------------------------------- figures
fig, axs = plt.subplots(1, 2, figsize=(10.6, 4.4), width_ratios=[1, 1.15])
ax = axs[0]
n = np.arange(1, 5)
ax.bar(n, [k * cam_bps / 1e9 / LANES for k in n], width=.5, color=[c.BLUE if k <= 2 else c.BLUES[1] for k in n])
for k in n:
    ax.text(k, k * cam_bps / 4e9 - .06, f'{k * cam_bps / 4e9:.2f}', ha='center', va='top', fontsize=9.5, color='white' if k <= 2 else c.INK)
c.refline(ax, LANE_SAFE, '1.5, highest rate reported to work on Thor')
c.refline(ax, LANE_MAX, '2.5, D-PHY limit')
ax.set_xticks(n, ['1', '2', '3', '4'])
ax.set_ylim(0, 2.9)
ax.set_xlabel('3 MP cameras on one 4-lane port (RK1 uses 1 or 2)')
ax.set_ylabel('Active video, Gbit/s per lane')
ax.set_title('CSI-2 load per lane')
ax.grid(axis='x', visible=False)
ax = axs[1]
bw = .25
for i, (t, col) in enumerate(zip(LISTS, (c.BLUES[1], c.BLUES[3], c.BLUES[5]))):
    v = [can[m][str(t)]['load_pct'] for m in MODES]
    x = np.arange(3) + (i - 1) * (bw + .02)
    ax.bar(x, v, width=bw, color=col, label=f'{t} targets per cycle')
    for a, b in zip(x, v):
        ax.text(a, b + 4, f'{b:.0f}', ha='center', fontsize=9.5)
c.refline(ax, 100, '100 %, list does not fit in one cycle', where=.995, ha='right')
ax.set_xticks(range(3), ['classic\n500 kbit/s', 'CAN FD\n2 Mbit/s', 'CAN FD\n5 Mbit/s'])
ax.set_ylabel('Bus load (%)')
ax.set_ylim(0, 290)
ax.set_title('CAN load per radar, 16 bytes per target, 55 ms cycle')
ax.legend(loc='upper right')
ax.grid(axis='x', visible=False)
c.save(fig, 'data_csi_can')

fig, axs = plt.subplots(1, 2, figsize=(11.4, 4.2), width_ratios=[1.05, 1])
ax = axs[0]
ks = list(net)
v = [net[k]['load_pct'] for k in ks]
ax.barh(range(len(ks)), v, height=.5, color=[c.BLUE if x < 80 else c.ORANGE for x in v])
for i, x in enumerate(v):
    ax.text(x + 1.5, i, f'{x:.0f}', va='center', fontsize=9.5)
ax.set_yticks(range(len(ks)), ks)
ax.invert_yaxis()
ax.axvline(100, color=c.INK2, lw=1.4, ls=(0, (6, 4)))
ax.set_xlim(0, 138)
ax.set_xlabel('Load of the 1 Gbit/s uplink (%). Orange: above 80 %')
ax.set_title('RK-NET uplink')
ax.grid(axis='y', visible=False)
ax = axs[1]
ks = list(rec)
v = [out['recording'][k]['hours_on_4tb'] for k in ks]
ax.barh(range(len(ks)), v, height=.45, color=c.AQUA)
for i, (k, x) in enumerate(zip(ks, v)):
    ax.text(x * 1.08, i, f'{x:.1f} h', va='center', fontsize=9.5)
ax.set_xscale('log')
ax.set_xlim(.4, 90)
ax.set_xticks([.5, 1, 2, 5, 10, 20, 50], ['0.5', '1', '2', '5', '10', '20', '50'])
ax.minorticks_off()
ax.set_yticks(range(len(ks)), ks)
ax.invert_yaxis()
ax.set_xlabel('Hours on a 4 TB drive')
ax.set_title('Recording time, all sensors')
ax.grid(axis='y', visible=False)
c.save(fig, 'data_network_storage')

out['assumptions'] = dict(bpp=BPP_YUV, lane_rates=[LANE_SAFE, LANE_MAX], line_gap_us=LP_US, h265_bits_per_pixel=H265, target_bytes=TARGET_BYTES, radar_cycle_s=CYCLE,
                          usable_share=NVME_FILL)
c.write_results('data', out)
if __name__ == '__main__':
    print(f"data: {out['camera']['total_gbps_yuv422']:.2f} Gbit/s camera raw, CSI {max(p['load_pct_at_1p5'] for p in csi.values()):.0f} % at 1.5 Gbit/s per lane")

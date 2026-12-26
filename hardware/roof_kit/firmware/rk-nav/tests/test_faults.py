#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Puts one fault after the other into a copy of the firmware and checks that a host test fails: test_faults.py FOLDER. The copy goes to FOLDER."""
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
FAULTS = [
    ('test_boot', 'step noted before its copy', 'boot/boot.c', '        bool ok;\n        if (s < n) {',
     '        bool ok;\n        if (!bootlog_add(l, BL_STEP, (uint16_t)s))\n            return false;\n        if (s < n) {'),
    ('test_boot', 'signature not checked', 'boot/boot.c',
     'if (!ed25519_verify(b->key, h->sha256, sizeof h->sha256, h->signature))', 'if (!ed25519_verify(b->key, h->sha256, sizeof h->sha256, h->signature) && false)'),
    ('test_boot', 'firmware takes an older image', 'src/update.c', '!u->older_ok && rk_version_older(', 'false && rk_version_older('),
    ('test_boot', 'loader takes an older image', 'boot/boot.c', 'return h->older_ok == 0u && ', 'return false && '),
    ('test_boot', 'loader does not hear of the service mode', 'src/update.c', 'u->signature, u->older_ok))', 'u->signature, false))'),
    ('test_boot', 'service mode of an earlier FW_BEGIN stays', 'src/update.c', 'u->older_ok = older_ok;', 'u->older_ok = u->older_ok || older_ok;'),
    ('test_boot', 'broken run slot keeps older images out', 'boot/boot.c', 'boot_image_ok(b, b->run, NULL) && rk_version_older', 'rk_version_older'),
    ('test_nav', 'older image without service mode', 'src/nav.c', 'f->len, rk_node_service(&n->node, link), n->now)', 'f->len, true, n->now)'),
    ('test_boot', 'trials not counted', 'boot/boot.c', 'if (!bootlog_add(&l, BL_TRIAL, (uint16_t)(l.arg + 1u)))', 'if (l.arg > 9u)'),
    ('test_time', 'no limit for wrong pulses', 'src/timebase.h', '#define TB_GATE_PPM 50u ', '#define TB_GATE_PPM 50000u '),
    ('test_time', 'drift left out in holdover', 'src/timebase.h', '#define TB_DRIFT_TAU 60.0f', '#define TB_DRIFT_TAU 0.001f'),
    ('test_time', 'wrong sign of xPPSOffset', 'src/timebase.c', 'ns -= t->info.offset_ns;', 'ns += t->info.offset_ns;'),
    ('test_time', 'wrong sign of PPS_DELAY', 'src/timebase.c', 'float ns = -(float)t->delay_ns;', 'float ns = (float)t->delay_ns;'),
    ('test_time', 'noise stays in the capture ring', 'src/timebase.c', '        ev |= sift(t, model);\n', '        (void)sift;\n'),
    ('test_time', 'block awaited for 20 ms only', 'src/timebase.h', '#define TB_BLOCK (500u * TB_MS)', '#define TB_BLOCK (20u * TB_MS) '),
    ('test_time', 'no limit for the crystal', 'src/timebase.c', 't->crystal_bad = fabsf(t->freq) > (float)(TB_US * TB_GATE_PPM);', 't->crystal_bad = false;'),
    ('test_nav', 'wrong sign of xPPSOffset', 'src/timebase.c', 'ns -= t->info.offset_ns;', 'ns += t->info.offset_ns;'),
    ('test_nav', 'wrong sign of PPS_DELAY', 'src/timebase.c', 'float ns = -(float)t->delay_ns;', 'float ns = (float)t->delay_ns;'),
    ('test_nav', 'PPS_SEL switched during a pulse', 'src/mux.h', 'want_own == m->own || gnss_level || own_level || in <',
     'want_own == m->own || (gnss_level && own_level && in < 0) || in <'),
    ('test_nav', 'PPS capture off for ever', 'src/nav.c', 'if (n->pps_storm && !n->pps_on && ', 'if (n->pps_storm && '),
    ('test_nav', 'capture stop without its fault', 'src/nav.c', 'n->pps_noise = n->pps_storm;', 'n->pps_noise = false;'),
    ('test_nav', 'edges planned 3 us ahead only', 'src/pulse.h', '#define PULSE_MARGIN 3400u', '#define PULSE_MARGIN 510u'),
    ('test_nav', 'room for 16 IMU samples', 'src/imu.h', '#define IMU_RING 64', '#define IMU_RING 16'),
]

work = Path(sys.argv[1]).resolve() / 'faults'
shutil.rmtree(work, ignore_errors=True)
shutil.copytree(ROOT, work / ROOT.name, ignore=shutil.ignore_patterns('build', '__pycache__'))
for name in ('common', 'protocol'):
    (work / name).symlink_to(ROOT.parent / name)
missed = 0
for test, name, file, old, new in FAULTS:
    path = work / ROOT.name / file
    text = path.read_text()
    if text.count(old) != 1:
        sys.exit(f'{file} has changed, the fault "{name}" does not fit any more')
    path.write_text(text.replace(old, new))
    build = [f'BUILD={work}/build', f'{work}/build/host/{test}']
    subprocess.run(['make', '-C', str(path.parents[1]), *build], check=True, capture_output=True)
    found = subprocess.run([f'{work}/build/host/{test}'], capture_output=True).returncode != 0
    path.write_text(text)
    missed += not found
    print(f'{"found " if found else "MISSED"} {test:10} {name}', flush=True)
shutil.rmtree(work)
sys.exit(f'{missed} faults missed' if missed else None)

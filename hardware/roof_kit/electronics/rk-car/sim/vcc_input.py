#!/usr/bin/env python3
"""Input ripple of U11 with the ceramic capacitors on VCC, before and after ECO-15. By formula, no circuit simulation.

usage: vcc_input.py

  24 capacitors on VCC, four of them within 11 mm of U11      board file
  15.9 V out, 500 kHz                                         section 4.3 of DESIGN.md, frequency assumed
  5.7 A (T4000, 90 W) and 8.2 A (T5000, 130 W)                module power over 15.9 V
  capacitance left at 23.5 V                                  ASSUMED. The bias curves of the maker could not be opened. Each case is
                                                              given with a low and a high share
"""
import json
import math
import os

V, VOUT, F = 23.5, 15.9, 500e3
D = VOUT / V
N, LOCAL = 24, 4
CASES = {'upstream, 22 uF 25 V X5R, CL21A226MAYNNNE': (22e-6, (0.10, 0.20)), 'ECO-15, 10 uF 35 V X6S, GRM21BC8YA106KE11L': (10e-6, (0.20, 0.30))}

out = {'duty': round(D, 3), 'capacitance_left': 'assumed, low and high share', 'cases': []}
for name, (c, shares) in CASES.items():
    r = {'part': name, 'nominal_uf': round(N * c * 1e6)}
    for what, s in zip(('low', 'high'), shares):
        ct = N * c * s
        r[what] = {'share': s, 'total_uf': round(ct * 1e6), 'ripple_mv_all_24': {}, 'ripple_mv_only_the_4_beside_U11': {}}
        for load, i in (('T4000 5.7 A', 5.7), ('T5000 8.2 A', 8.2)):
            q = i * D * (1 - D) / F                                             # charge that the capacitors move in one period
            r[what]['ripple_mv_all_24'][load] = round(q / ct * 1000)
            r[what]['ripple_mv_only_the_4_beside_U11'][load] = round(q / (LOCAL * c * s) * 1000)
    out['cases'].append(r)
out['ripple_current_a_rms'] = {k: round(i * math.sqrt(D * (1 - D)), 2) for k, i in (('T4000 5.7 A', 5.7), ('T5000 8.2 A', 8.2))}
json.dump(out, open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'vcc-input.json'), 'w'), indent=1)
print(json.dumps(out, indent=1))

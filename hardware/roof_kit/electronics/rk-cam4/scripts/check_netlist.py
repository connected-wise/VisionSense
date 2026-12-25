"""Compare the RK-CAM4 netlist with the upstream netlist, pin by pin. Runs on the host.

usage: check_netlist.py <upstream netlist.json> <rk-cam4 netlist.json> <result.json>

A pin on a kept part counts as changed when the set of kept pins it is joined to is different.
The list of parts that may change is fixed here; anything else fails the build.
"""
import json
import sys

from ecn import ADDED, NEW_DNP, NEW_VALUE, ORDER, REMOVED_REFS

ALLOWED = {
    'PoC feed split into four protected feeds': {'L1', 'L2', 'L3', 'L4', 'R19', 'R20', 'R21', 'R22', 'C6', 'C7', 'C8', 'C9', 'C10', 'C11', 'C12', 'C13'},
    'LED series resistors moved from +5V to FFC_5V': {'R80', 'R81', 'R82'},
}
# parts that keep their net but see other neighbours on it, because the parts above left +12V or joined FFC_5V
GROUP = {'+12V', '/Connectors/FFC_5V'}

up, new = (json.load(open(p)) for p in sys.argv[1:3])
kept = set(up['parts']) - set(REMOVED_REFS)
assert set(new['parts']) == kept | set(ADDED), set(new['parts']) ^ (kept | set(ADDED))


def peers(nl):
    by = {}
    for pin, net in nl['nets'].items():
        if pin.split('.')[0] in kept:
            by.setdefault(net, set()).add(pin)
    return {pin: (net, frozenset(by[net])) for pin, net in nl['nets'].items() if pin.split('.')[0] in kept}


a, b = peers(up), peers(new)
assert set(a) == set(b), sorted(set(a) ^ set(b))[:10]
changed = sorted(p for p in a if a[p][1] != b[p][1] and b[p][0] not in GROUP)
moved = {p.split('.')[0] for p in a if a[p][1] != b[p][1]} & set().union(*ALLOWED.values())
bad = [p for p in changed if p.split('.')[0] not in set().union(*ALLOWED.values())]
# J2 to J5: upstream value names another maker's jack, the part number was right. ORDER: same electrical value, the text names the new part
VALUES = sorted({'J2', 'J3', 'J4', 'J5', *NEW_VALUE, *(r for refs, value, _ in ORDER if value for r in refs if r not in ADDED)})
vals = sorted(r for r in kept if up['parts'][r]['value'] != new['parts'][r]['value'])
dnp = sorted(r for r in kept if up['parts'][r]['dnp'] != new['parts'][r]['dnp'])
ok = not bad and vals == VALUES and dnp == sorted(NEW_DNP) and moved == set().union(*ALLOWED.values())
res = dict(ok=ok, kept=len(kept), removed=len(REMOVED_REFS), added=len(ADDED), pins_compared=len(a), pins_with_new_peers=len(changed), unexpected=bad, value_changes=vals, fit_changes=dnp)
json.dump(res, open(sys.argv[3], 'w'), indent=1)
print(f'netlist against upstream: {len(kept)} parts kept, {len(a)} pins compared, {len(changed)} pins on new nets, all expected: {ok}; not fitted now: {dnp}; value text changed: {vals}')
if not ok:
    raise SystemExit(f'unexpected: {bad[:20]} {moved ^ set().union(*ALLOWED.values())}')

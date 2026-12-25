#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Check the built device trees of RK-CAR against the board facts.

check_dt.py --spec spec.yaml --pins module-pins.csv --build OUT --test-build OUT/test

The release build is checked for the parts that do not need open pins. The test
build has made-up lines on the open pins, so it proves the structure of every
node, not the pin numbers. Every rule is also run against a damaged copy of the
tree, so that a rule that can never fail is found.
"""
import argparse
import csv
import re
import struct
import sys
from pathlib import Path

import yaml

sys.path.insert(0, str(Path(__file__).parent / "pins"))
import make_pins  # noqa: E402

I2C4_MUX = "i2c-mux@70"
PORTS = {}
NVCSI = "/bus@0/host1x@8181200000/nvcsi@8188000000"
PADCTL = "/bus@0/padctl@a808680000"


class Node:
    def __init__(self, name, parent):
        self.name, self.parent = name, parent
        self.props, self.kids = {}, {}

    @property
    def path(self):
        if self.parent is None:
            return "/"
        return self.parent.path.rstrip("/") + "/" + self.name

    def cells(self, prop):
        v = self.props.get(prop, b"")
        return list(struct.unpack(f">{len(v) // 4}I", v))

    def strings(self, prop):
        return [s.decode() for s in self.props.get(prop, b"").split(b"\0") if s]

    def text(self, prop):
        s = self.strings(prop)
        return s[0] if s else None

    def enabled(self):
        n = self
        while n:
            if n.text("status") not in (None, "okay", "ok"):
                return False
            n = n.parent
        return True

    def walk(self):
        yield self
        for k in self.kids.values():
            yield from k.walk()

    def get(self, path):
        n = self
        for part in path.strip("/").split("/"):
            n = n.kids.get(part) if n else None
        return n


def read_fdt(path):
    """Small reader for the flattened device tree format, version 17."""
    d = Path(path).read_bytes()
    magic, size, o_struct, o_str = struct.unpack(">4I", d[:16])
    if magic != 0xD00DFEED or size != len(d):
        raise ValueError(f"{path}: not a device tree")
    pos, node, root = o_struct, None, None
    while True:
        tok = struct.unpack(">I", d[pos:pos + 4])[0]
        pos += 4
        if tok == 1:
            end = d.index(b"\0", pos)
            new = Node(d[pos:end].decode(), node)
            if node is None:
                root = new
            else:
                node.kids[new.name] = new
            node = new
            pos = (end + 4) & ~3
        elif tok == 2:
            node = node.parent
        elif tok == 3:
            n, off = struct.unpack(">2I", d[pos:pos + 8])
            s = o_str + off
            node.props[d[s:d.index(b"\0", s)].decode()] = d[pos + 8:pos + 8 + n]
            pos = (pos + 8 + n + 3) & ~3
        elif tok == 9:
            return root


class Tree:
    def __init__(self, root):
        self.root = root
        self.by_ph = {}
        for n in root.walk():
            for c in n.cells("phandle"):
                if c in self.by_ph:
                    raise ValueError(f"phandle {c} twice")
                self.by_ph[c] = n

    def ref(self, node, prop):
        c = node.cells(prop)
        return self.by_ph.get(c[0]) if c else None

    def label(self, name):
        sym = self.root.get("/__symbols__")
        p = sym.text(name) if sym else None
        return self.root.get(p) if p else None

    def on(self, path):
        n = self.root.get(path)
        return n is not None and n.enabled()


# Every rule gets the tree and the facts and yields error texts.

def rule_phandles(t, f):
    """References that RK-CAR adds point at real, enabled nodes."""
    one = re.compile(r"^(.*-supply|remote-endpoint|rk1,deserializer|"
                     r"rk1,poc-monitor|clocks|i2c-bus)$")
    for n in t.root.walk():
        if not n.enabled() or n.path.startswith(("/__", "/bpmp", "/bus@0/pcie")):
            continue
        for p in n.props:
            if not one.match(p) or not n.cells(p):
                continue
            dst = t.ref(n, p)
            if dst is None:
                yield f"{n.path} {p}: no node with this phandle"
            elif p != "remote-endpoint" and not dst.enabled():
                yield f"{n.path} {p}: {dst.path} is disabled"
    for n in t.root.walk():
        if n.name.startswith("endpoint") and n.enabled() and \
                "remote-endpoint" in n.props:
            peer = t.ref(n, "remote-endpoint")
            if peer and t.ref(peer, "remote-endpoint") is not n:
                yield f"{n.path}: the other end does not point back"


def rule_addresses(t, f):
    """Unit address equals reg, no address twice on one I2C or SPI bus."""
    for bus in t.root.walk():
        if not re.match(r"(i2c|spi)@", bus.name) or not bus.enabled():
            continue
        seen = {}
        for k in bus.kids.values():
            r = k.cells("reg")
            if not r or not k.enabled():
                continue
            if "@" in k.name and int(k.name.split("@")[1], 16) != r[0]:
                yield f"{k.path}: reg is {r[0]:#x}"
            if r[0] in seen:
                yield f"{k.path}: address of {seen[r[0]]} too"
            seen[r[0]] = k.name


def rule_board(t, f):
    """Ports in use are on, ports of the developer kit that RK-CAR lacks are off."""
    on = ["/bus@0/pcie@a808420000", "/bus@0/pcie@a808480000",
          "/bus@0/ethernet@a808a10000", "/bus@0/usb@a80aa10000",
          "/bus@0/usb@a808670000"]
    off = ["/bus@0/pcie@a808400000", "/bus@0/pcie@a808440000",
           "/bus@0/pcie@a808460000", "/bus@0/ethernet@a808b10000",
           "/bus@0/ethernet@a808d10000", "/bus@0/ethernet@a808e10000",
           "/bus@0/mttcan@81102f0000", "/bus@0/mttcan@8110300000",
           "/bus@0/mttcan@8110330000", "/bus@0/mttcan@8110340000",
           "/sound", "/tsc_sig_gen@c230000", "/bus@0/pwm@810c5f0000"]
    gone = ["/regulator-vdd-12v", "/regulator-vdd-5v0-hdmi",
            "/regulator-vdd-3v3-dp", "/bus@0/i2c@810c640000/eeprom@56",
            "/bus@0/i2c@c600000/ina238@44",
            "/bus@0/i2c@810c680000/audio-codec@1c",
            "/bus@0/spi@810c590000/spi@0", "/bus@0/spi@810c440000/spi@0",
            "/bus@0/spi@c6c0000/spi@0"]
    for p in on:
        if not t.on(p):
            yield f"{p} is not enabled"
    for p in off:
        if t.root.get(p) is None:
            yield f"{p} is not in the tree, the rule is out of date"
        elif t.on(p):
            yield f"{p} is enabled"
    for p in gone:
        if t.root.get(p):
            yield f"{p} of the developer kit is still there"
    if "interrupts" in t.root.get("/bus@0/pcie@a808420000").props:
        yield "PCIe C2 still uses the power key as wake line"
    if not t.root.strings("compatible")[0].startswith("rk1,rk-car-t"):
        yield "compatible does not name the carrier"


def rule_fan(t, f):
    """The inside fan of the pod on J15 never runs below 50 %, and its speed can be read."""
    fan = t.root.get("/pwm-fan")
    pwm = t.ref(fan, "pwms")
    if pwm is None or pwm.path != "/bus@0/pwm@c6a0000":
        yield "the fan is not on the PWM of module pin K62"
    for n in (fan, pwm, t.root.get("/bus@0/tachometer@810c5c0000")):
        if n is not None and not n.enabled():
            yield f"{n.path} is off"
    levels = fan.cells("cooling-levels")
    if levels[0] < 128 or levels != sorted(levels) or levels[-1] != 255:
        yield f"cooling-levels {levels}: below 50 %, or not up to full speed"
    maps = t.root.get("/thermal-zones/tj-thermal/cooling-maps")
    top = max(n.cells("cooling-device")[2] for n in maps.kids.values()
              if t.ref(n, "cooling-device") is fan)
    if top != len(levels) - 1:
        yield f"the trip points use level {top} of {len(levels)}"


def rule_usb(t, f):
    """USB pairs as wired: SS0 with USB0, SS2 with USB2, SS1 off."""
    pad = t.root.get(PADCTL)
    for port, comp in (("usb3-0", 0), ("usb3-2", 2)):
        if pad.get(f"ports/{port}").cells("nvidia,usb2-companion") != [comp]:
            yield f"{port}: wrong USB 2.0 companion"
    if pad.get("ports/usb3-1").enabled():
        yield "usb3-1 is enabled, the board does not route it"
    for usb in ("usb@a808670000", "usb@a80aa10000"):
        n = t.root.get(f"/bus@0/{usb}")
        names = [t.by_ph[c].name for c in n.cells("phys") if c in t.by_ph]
        if names != n.strings("phy-names"):
            yield f"{usb}: phys {names} and phy-names differ"


def bus_of(t, f, module):
    v = f["pins"][module]["value"]
    return t.label(v) if v else None


def gpio_of(f, module):
    v = f["pins"][module]["value"]
    if not v:
        return None
    bank, port, line = make_pins.parse_gpio(module, v)
    return make_pins.BANKS[bank][0], PORTS[bank, port] * 8 + int(line)


def rule_can(t, f):
    """Radar CAN controllers sit on the chip select and interrupt of spec.yaml."""
    want = f["spec"]["interfaces"]["radar_spi"]
    found = {}
    for n in t.root.walk():
        if n.name.startswith("can@") and n.parent.name.startswith("spi@"):
            found[n.path] = n
    for w in want:
        bus, cs = w["chip_select"].split()
        spi = bus_of(t, f, bus)
        irq = gpio_of(f, w["interrupt"])
        if spi is None or irq is None:
            continue
        # The SoC names the second select of its SPI3 pads CS3.
        reg = 3 if (bus, cs) == ("SPI3", "CS1") else int(cs[2:])
        path = f"{spi.path}/can@{reg:x}"
        n = found.pop(path, None)
        if n is None:
            yield f"{w['radar']}: no node {path}"
            continue
        if not n.enabled():
            yield f"{w['radar']}: {path} is off"
        c = n.cells("interrupts-extended")
        ctrl = t.label(irq[0])
        if t.by_ph.get(c[0]) is not ctrl or c[1] != irq[1]:
            yield f"{w['radar']}: interrupt is not {w['interrupt']}"
        elif c[2] != 8:
            yield f"{w['radar']}: interrupt is not low active"
        clk = t.ref(n, "clocks")
        if clk is None or clk.cells("clock-frequency") != [40000000]:
            yield f"{w['radar']}: clock is not 40 MHz"
        if n.cells("spi-max-frequency")[0] > 17000000:
            yield f"{w['radar']}: SPI faster than the driver allows"
    for path in found:
        yield f"{path}: no radar in spec.yaml"


def rule_i2c(t, f):
    """Devices of RK-CAR and RK-NET are on their buses."""
    for module, devs in (("I2C2", (0x20, 0x2E, 0x40, 0x41, 0x42, 0x45, 0x46,
                                   0x50, 0x58)),
                         ("I2C7", (0x50, 0x58)), ("I2C3", (0x50,))):
        bus = bus_of(t, f, module)
        if bus is None:
            continue
        have = {k.cells("reg")[0] for k in bus.kids.values() if "reg" in k.props}
        for d in devs:
            if d not in have:
                yield f"{module}: no device at {d:#x}"
        if not bus.enabled():
            yield f"{module}: bus is off"
    net = bus_of(t, f, "I2C7")
    if net and any(k.cells("reg") == [0x5F] for k in net.kids.values()):
        yield "I2C7: the switch has a node, the kernel would take it over"
    for side in "ab":
        n = t.root.get(f"/regulator-rk-cam-{side}-ffc")
        if n is None:
            yield f"no supply for flat cable {side}"
            continue
        for p in ("regulator-boot-on", "regulator-always-on",
                  "enable-active-high"):
            if p not in n.props:
                yield f"{n.path}: {p} is missing"


def rule_gpio(t, f):
    """No GPIO line has two users."""
    used = {}
    for n in t.root.walk():
        if not n.enabled() or n.path.startswith("/__"):
            continue
        for p, v in n.props.items():
            c = n.cells(p) if len(v) % 4 == 0 else []
            hits = []
            if n.props.get("gpio-hog") is not None and p == "gpios":
                hits = [(n.parent, c[0])]
            elif re.match(r"(.*-)?gpios?$", p) or p == "interrupts-extended":
                hits = [(t.by_ph.get(c[i]), c[i + 1])
                        for i in range(0, len(c) - 2, 3)]
            elif p == "interrupts" and "interrupt-parent" in n.props:
                hits = [(t.ref(n, "interrupt-parent"), c[0])]
            for ctrl, line in hits:
                if ctrl is None or "gpio-controller" not in ctrl.props:
                    continue
                key = (ctrl.path, line)
                if key in used and used[key] != n.path:
                    yield f"{n.path} and {used[key]} share {key}"
                used[key] = n.path


def rule_cameras(t, f):
    """Camera graph, addresses and virtual channels match sensors.yaml."""
    mux = [n for n in t.root.walk() if n.name == I2C4_MUX]
    if not mux:
        return
    mux = mux[0]
    if mux.parent is not bus_of(t, f, "I2C4"):
        yield "multiplexer is not on module bus I2C4"
    count = t.root.get("/tegra-capture-vi").cells("num-channels")
    if count != t.root.get(NVCSI).cells("num-channels"):
        yield "num-channels differ"
    alias = set()
    for i, cam in enumerate(f["cameras"][:count[0]]):
        chan = {"RK-CAM4-A": 0, "RK-CAM4-B": 2}[cam["deserializer"]]
        node = mux.get(f"i2c@{chan}/camera@{0x11 + i:x}")
        if node is None:
            yield f"{cam['id']}: no camera node"
            continue
        des = t.ref(node, "rk1,deserializer")
        lnk = cam["gmsl_port"] - 1
        if node.cells("rk1,link") != [lnk]:
            yield f"{cam['id']}: link is not {lnk}"
        link = des.kids[f"link@{lnk}"]
        if link.cells("rk1,camera-addr")[1] != 0x11 + i:
            yield f"{cam['id']}: address of the link and of the camera differ"
        if link.cells("rk1,virtual-channel") != [cam["virtual_channel"]]:
            yield f"{cam['id']}: virtual channel in the link"
        # CAM0 pairs reach port A of the deserializer, CAM1 pairs port B.
        if link.cells("rk1,csi-controller") != [2 if cam["csi_port_index"] == 0
                                                else 1]:
            yield f"{cam['id']}: CSI controller of the deserializer"
        for a in ("serializer", "camera", "memory"):
            v = (chan, link.cells(f"rk1,{a}-addr")[1])
            if v in alias or v[1] in (0x27, 0x28, 0x40, 0x5D, 0x1A, 0x51, 0x70):
                yield f"{cam['id']}: alias {v[1]:#x} is taken"
            alias.add(v)
        supply = t.ref(des, f"link{lnk}-supply")
        if supply is None or supply.name != f"OUT{lnk + 1}" or \
                supply.parent.parent.parent is not des.parent:
            yield f"{cam['id']}: supply is not OUT{lnk + 1} of its board"
        ep = node.get("ports/port@0/endpoint")
        csi = t.ref(ep, "remote-endpoint")
        vi = t.ref(csi.parent.parent.get("port@1/endpoint"), "remote-endpoint")
        for e in (ep, csi, vi):
            if e.cells("port-index") != [cam["csi_port_index"]] or \
                    e.cells("vc-id") != [cam["virtual_channel"]] or \
                    e.cells("bus-width") != [4]:
                yield f"{cam['id']}: port, channel or width at {e.path}"
        if csi.parent.parent.parent.cells("reg") != [i] or \
                vi.parent.cells("reg") != [i]:
            yield f"{cam['id']}: is not capture channel {i}"
        mod = t.root.get(f"/tegra-camera-platform/modules/module{i}/drivernode0")
        if mod.text("sysfs-device-tree") != \
                "/sys/firmware/devicetree/base" + node.path:
            yield f"{cam['id']}: path in tegra-camera-platform"


RULES = [rule_phandles, rule_addresses, rule_board, rule_fan, rule_usb,
         rule_can, rule_i2c, rule_gpio, rule_cameras]


def u32(*v):
    return struct.pack(f">{len(v)}I", *v)


def damage(rule, t, f):
    """Break one fact that the rule must notice."""
    get = t.root.get
    mux = next((n for n in t.root.walk() if n.name == I2C4_MUX), None)
    if rule is rule_phandles:
        get("/regulator-rk-3v3").props["vin-supply"] = u32(0xFFFF)
    elif rule is rule_addresses:
        bus = bus_of(t, f, "I2C2")
        bus.get("tpm@2e").props["reg"] = u32(0x20)
    elif rule is rule_board:
        get("/sound").props["status"] = b"okay\0"
    elif rule is rule_fan:
        get("/pwm-fan").props["cooling-levels"] = u32(77, 102, 140, 192, 255)
    elif rule is rule_usb:
        get(PADCTL + "/ports/usb3-0").props["nvidia,usb2-companion"] = u32(1)
    elif rule is rule_can:
        n = bus_of(t, f, "SPI3").get("can@3")
        n.props["interrupts-extended"] = \
            bus_of(t, f, "SPI3").get("can@0").props["interrupts-extended"]
    elif rule is rule_i2c:
        del get("/regulator-rk-cam-a-ffc").props["regulator-boot-on"]
    elif rule is rule_gpio:
        get("/pps-rk-nav").props["gpios"] = \
            bus_of(t, f, "SPI1").get("can@0").props["interrupts-extended"]
    elif rule is rule_cameras:
        mux.get("i2c@0/camera@12/ports/port@0/endpoint").props["vc-id"] = u32(0)


def load_ports(header):
    """Port numbers of each bank, from dt-bindings/gpio/tegra264-gpio.h."""
    for m in re.finditer(r"#define\s+TEGRA264_(MAIN|AON|UPHY)_GPIO_PORT_(\w+)"
                         r"\s+(\d+)", Path(header).read_text()):
        PORTS[m.group(1).lower(), m.group(2)] = int(m.group(3))


def main():
    here = Path(__file__).parent
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--spec", required=True)
    ap.add_argument("--sensors", default=here / "../../sensors.yaml")
    ap.add_argument("--pins", required=True)
    ap.add_argument("--build", required=True)
    ap.add_argument("--test-build", required=True)
    ap.add_argument("--gpio-header", default="/opt/avkit/nv/t264-public-dts/"
                    "include/kernel-t264/dt-bindings/gpio/tegra264-gpio.h")
    a = ap.parse_args()
    load_ports(a.gpio_header)
    facts = {"spec": yaml.safe_load(open(a.spec)),
             "cameras": yaml.safe_load(open(a.sensors))["cameras"]}

    def pins(path):
        return {r["module_name"]: r for r in make_pins.load(path)}

    jobs = [(p, a.pins) for p in sorted(Path(a.build).glob("rk-car-*.dtb"))]
    test = Path(a.test_build)
    jobs += [(p, test / "test-fill.csv")
             for p in sorted(test.glob("rk-car-*.dtb"))]
    if len(jobs) < 8:
        sys.exit(f"only {len(jobs)} trees found, expected 2 and 6")
    bad = 0
    for path, pin_file in jobs:
        facts["pins"] = pins(pin_file)
        tree = Tree(read_fdt(path))
        errors = [e for r in RULES for e in r(tree, facts)]
        nodes = sum(1 for _ in tree.root.walk())
        print(f"{'FAIL' if errors else 'pass'}  {path}  {nodes} nodes")
        for e in errors:
            print("      " + e)
        bad += len(errors)
    full = [p for p, _ in jobs if "rk-cam-ab" in p.name][0]
    facts["pins"] = pins(test / "test-fill.csv")
    for r in RULES:
        tree = Tree(read_fdt(full))
        damage(r, tree, facts)
        seen = list(r(tree, facts))
        print(f"{'pass' if seen else 'FAIL'}  {r.__name__} notices a fault"
              + (f": {seen[0]}" if seen else ""))
        bad += not seen
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()

#!/bin/bash
# Build RK-CAR from the upstream project and check it.
#
#   build.sh [work folder] [step ...]      steps: sch pcb drc compare fab sim doc, default all
#
# Needs: the upstream project (see config.py), KiCad 10 behind the command "k10" (a wrapper that runs a
# command with /work, /ref and /scratch mounted), python3 with numpy, shapely, matplotlib and pillow
# (set RKCAR_PY), ngspice. One full run takes about 6 minutes and never writes to the upstream project.
set -e -o pipefail
S=$(cd "$(dirname "$0")/.." && pwd)
W=${1:-${RKCAR_WORK:?work folder}}; shift || true
STEPS=${*:-sch pcb drc compare fab sim doc}
PY=${RKCAR_PY:-python3}
SCRATCH=${RKCAR_SCRATCH:?host folder that k10 mounts as /scratch}
X=/scratch/${W#"$SCRATCH"/}                                   # the work folder seen by k10
R=/work/${S##*/VisionSense/}                                  # this board folder seen by k10
UP=$(cd "$S/scripts" && python3 -B -c 'import config; print(config.UPSTREAM)')
XUP=/ref/jetson-agx-thor-baseboard/jetson-agx-thor-baseboard
mkdir -p "$W/gerb"
export RKCAR_WORK=$W

sch() {         # schematic from the upstream sheets, ERC, netlists
    (cd "$S/scripts" && python3 -B eco_sch.py)
    k10 kicad-cli sch erc --format json --severity-all -o "$X/erc.json" "$R/rk-car.kicad_sch" | tail -2
    k10 kicad-cli sch export netlist -o "$X/rk-car.net" "$R/rk-car.kicad_sch" | tail -1
    k10 kicad-cli sch export netlist -o "$X/up.net" "$XUP.kicad_sch" | tail -1
}

pcb() {         # artwork removed, engineering changes, file compaction
    cd "$S/scripts"
    [ -f "$W/stripped.kicad_pcb" ] || python3 -B shrink.py strip "$UP/jetson-agx-thor-baseboard.kicad_pcb" "$W/stripped.kicad_pcb"
    for n in stripped eco final; do cp ../rk-car.kicad_pro "$W/$n.kicad_pro"; cp ../rk-car.kicad_dru "$W/$n.kicad_dru"; done
    k10 python3 -B "$R/scripts/eco_pcb.py" "$X/stripped.kicad_pcb" "$X/rk-car.net" "$X/eco.kicad_pcb"
    python3 -B shrink.py compact "$W/eco.kicad_pcb" ../rk-car.kicad_pcb
    ls -l ../rk-car.kicad_pcb
}

drc() {         # DRC of the released board file against the released schematic
    k10 kicad-cli pcb drc --format json --severity-all --schematic-parity -o "$X/drc.json" "$R/rk-car.kicad_pcb" | tail -4
    python3 -B "$S/scripts/report.py" "$W/erc.json" "$W/drc.json" "$S/build-report.json"
}

gerb() {        # name, board: gerber and drill set for the comparison
    rm -rf "$W/gerb/$1"; mkdir -p "$W/gerb/$1"
    k10 kicad-cli pcb export gerbers --no-netlist -l F.Cu,In1.Cu,In2.Cu,In3.Cu,In4.Cu,In5.Cu,In6.Cu,In7.Cu,In8.Cu,B.Cu,F.Mask,B.Mask,F.Paste,B.Paste,F.SilkS,B.SilkS,F.CrtYd,B.CrtYd,Edge.Cuts -o "$X/gerb/$1/" "$2" | tail -1
    k10 kicad-cli pcb export drill --excellon-separate-th -o "$X/gerb/$1/" "$2" | tail -1
    n=$(basename "$2" .kicad_pcb)
    (cd "$W/gerb/$1" && for f in "$n"-*; do mv "$f" "b${f#"$n"}"; done)
}

compare() {     # copper, mask, paste, drill and netlist against the upstream board
    cp "$S/rk-car.kicad_pcb" "$W/final.kicad_pcb"
    [ -f "$W/up.pkl" ] && [ -d "$W/gerb/up" ] || { gerb up "$XUP.kicad_pcb"; k10 python3 -B "$R/scripts/dump_geometry.py" "$XUP.kicad_pcb" "$X/up.pkl"; }
    for n in stripped eco final; do gerb $n "$X/$n.kicad_pcb"; done
    for n in eco final; do k10 python3 -B "$R/scripts/dump_geometry.py" "$X/$n.kicad_pcb" "$X/$n.pkl"; done
    mkdir -p "$S/verification"
    "$PY" -B "$S/scripts/verify_copper.py" "$W" "$S/verification/copper-comparison.json" > "$W/compare.log"
    "$PY" -B "$S/scripts/lengths.py" "$W" "$S/verification/lengths.json"
    "$PY" -B "$S/scripts/check_holes.py" "$W/final.pkl" "$S/verification/holes.json"
}

fab() {         # fabrication outputs, schematic PDF, pictures
    rm -rf "$S/fab" "$W/fab"; mkdir -p "$S/fab" "$W/fab"
    k10 kicad-cli pcb export gerbers -l F.Cu,In1.Cu,In2.Cu,In3.Cu,In4.Cu,In5.Cu,In6.Cu,In7.Cu,In8.Cu,B.Cu,F.Mask,B.Mask,F.Paste,B.Paste,F.SilkS,B.SilkS,Edge.Cuts -o "$X/fab/" "$R/rk-car.kicad_pcb" | tail -1
    k10 kicad-cli pcb export drill --format excellon --excellon-separate-th --generate-map --map-format gerberx2 -o "$X/fab/" "$R/rk-car.kicad_pcb" | tail -1
    python3 -B "$S/scripts/check_order_notes.py" "$W/fab"
    cp "$S/scripts/order-notes.txt" "$W/fab/rk-car-order-notes.txt"
    cp "$S/scripts/order-notes.txt" "$S/fab/rk-car-order-notes.txt"
    (cd "$W/fab" && python3 -m zipfile -c "$S/fab/rk-car-gerbers.zip" ./*)
    cp "$W"/fab/*.drl "$S/fab/"
    k10 kicad-cli pcb export pos --format csv --units mm --side both --exclude-dnp -o "$R/fab/rk-car-placement.csv" "$R/rk-car.kicad_pcb" | tail -1
    sed -i -E '/^"(TP[0-9]+|J4|J20)"/d' "$S/fab/rk-car-placement.csv"   # test points and the pads for the Tag-Connect cable are copper, not parts
    python3 -B "$S/scripts/bom.py" "$W/rk-car.net" "$W/up.net" "$S/fab/rk-car-bom.csv"
    k10 kicad-cli sch export pdf -o "$R/rk-car-schematic.pdf" "$R/rk-car.kicad_sch" | tail -1
    for side in top bottom; do
        k10 kicad-cli pcb render --side $side -w 1800 --height 1050 --quality basic --background opaque --zoom 1.65 -o "$X/$side.png" "$R/rk-car.kicad_pcb" | tail -1
        "$PY" -c 'import sys; from PIL import Image; Image.open(sys.argv[1]).convert("RGB").save(sys.argv[2], quality=88)' "$W/$side.png" "$S/rk-car-$side.jpg"
    done
}

sim() {         # module peak load on SYS_VIN_HV, automatic start after a gap of the supply, input ripple
    "$PY" -B "$S/sim/peak_load.py" "$W/sim"
    "$PY" -B "$S/sim/start_chain.py" "$W/start"
    "$PY" -B "$S/sim/vcc_input.py"
}

doc() {         # pin and length tables of DESIGN.md
    python3 -B "$S/scripts/pin_tables.py" "$W/rk-car.net"
}

for s in $STEPS; do echo "== $s"; $s; done

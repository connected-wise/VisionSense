# Strength of the compact pod: estimate

Status: calculated with hand formulas and a beam model in [strength.py](strength.py), all values in [strength.json](strength.json). Nothing was built or tested. Run time about 15 s.

## Answer

**The shape works on the road. The rails, the lidar support and the hold-downs in the CAD do not.** The pod is small and light, so wind, braking and potholes load each hook and lever with 380 N or less. This holds for T4000 and T5000 alike: both modules have the same mass and need the same cooling changes ([cooling.md](cooling.md)). All values use 17 kg for the pod (CAD 13.4 kg).

**The shock level of the specification is not met with a safety of 3.** 500 m/s² for 6 ms is a level for small electronic units. The rails keep 1.5 against yield, and the levers would have to hold 8.6 kN each.

| Change needed | Number that forces it |
|---|---|
| Rail 40 x 40 x 3 mm tube in 6061-T6 or 6082-T6 instead of the 30 x 16 mm slotted bar. About the same mass, 13 times the bending stiffness, pod 24 mm higher (287 mm above the bars) | With the CAD rail the pod bounces at 11 to 17 Hz, the wheels at 10 to 14 Hz. Vibration safety 0.5 to 1.3, required 3 |
| Rail length 980 mm instead of 860 mm | 860 mm reaches bars up to 820 mm apart, the specification allows 940 mm |
| Four 12 mm aluminium posts from the lid to a metal lidar plate (+0.25 kg), with cut-outs in the fins | The lidar stands on a 3 mm plastic dome: shock safety 2.0 cold, 1.3 in the sun, required 3. The gap between fins is 4.4 mm, so each post cuts three of them |
| Dome edge fixed for 1,400 N, for example eight M4 screws | Suction 460 N at 160 km/h with gust and high coefficients. The CAD only lays the dome on a seam |
| Lugs on the body for hooks and levers, and four pads | In the CAD the hooks cut into the body and a 2 mm gap stands in place of pads. Only 10.5 mm of metal lies under the corner radars |
| Hooks with a 15° taper, a flat stop and side faces, lip 11 mm thick. Levers that pull down and forward | A lever that only pulls down leaves the front hooks loose. Friction does not hold the pod sideways in shock (2.7 kN per corner) |
| Fixed rear stops with 0.5 mm gap at most | Without them a hit from behind (15 g) pulls each lever with 2.9 kN |
| Hooks and lever blocks fixed to the side walls of the tube | On the 3 mm top wall alone the shock on a fixture gives 221 MPa, safety 1.1 |
| Clamp feet with two M8 T-bolts per crossing, eight in total, nuts 60 mm long | The CAD shows no clamp. Four bolts at 4 Nm slip in a crash (safety 0.6). A 30 mm nut bends the slot lip with 156 MPa, a 60 mm nut with 85 MPa (2 mm lip assumed) |
| Automatic catch at the rear and a tether | Both levers open: a pothole at 130 km/h lifts the rear by 23 mm, over the 9 mm rear stop |

## Forces at the holding points

Gust 20 m/s. Forces per corner, with a factor of 1.3 for uneven sharing. "High" means drag 1.2 and lift 0.8 instead of 0.8 and 0.4.

| Load case | Hook (N) | Lever (N) | One lever open: hook, other lever (N) |
|---|---:|---:|---:|
| Braking 0.8 g; lateral 0.5 g with side gust | 0; 42 | 0; 20 | 47, 20 at most |
| 160 km/h, head gust: drag 188 N, lift 229 N | 79 | 26 | 79, 49 |
| Same, high: drag 283 N, lift 458 N | 185 | 106 | 216, 209 |
| Pothole rebound, 3.6 g | 145 | 143 | 288, 277 |
| **Worst driving case: 0.5 g acceleration, pothole, 160 km/h, gust, high** | **380** | **281** | **586, 553** |
| Vibration of the specification, 3 sigma, 19 g | 1,014 | 1,001 | 2,014, 1,937 |
| Shock of the specification, on crossbars 22 g | 1,172 | 1,157 | 2,328, 2,238 |
| Shock of the specification, pod on a rigid fixture 84 g | 4,688 | 4,628 | not a use case |
| City crash at 30 km/h, 15 g (not in the specification) | 0, plus 1,625 forward | 197 | 0, 390 |

Without a gust, drag is 59 N at 130 km/h and 90 N at 160 km/h. Lift is 72 and 109 N, less than the weight.

## Rails, crossbars and first mode

Smallest safety of the three axes, CAD rail 6063-T6 (170 MPa), new rail 6061-T6 (240 MPa).

| Crossbar distance (mm) | First mode, CAD and new rail (Hz) | Stress in driving, CAD and new rail (MPa) | Vibration safety, CAD and new rail | Shock safety, new rail, on crossbars and on rigid bars |
|---:|---:|---:|---:|---:|
| 600 | 17, 19 | 31, 11 | 1.3, 5.3 | 2.6, 2.1 |
| 760 | 13, 18 | 51, 14 | 0.7, 4.3 | 1.8, 1.6 |
| 900 | 11, 18 (CAD rail too short) | 69, 17 | 0.5, 3.7 | 1.6, 1.5 |

- The sideways shock governs the new rail. A 50 x 50 x 3 mm tube brings 1.9 at 900 mm, still not 3.
- The CAD rail carries normal driving up to 760 mm (safety 3.3). At 12 Hz a pothole pulls the pod up with 3.6 g, at 18 Hz with 2.1 g.
- **The 25 Hz of the specification cannot be reached on a normal bar.** The pod sits in the middle of the crossbar, and the bar is the soft spring. It would take 89,000 mm⁴, a wing bar has about 40,000 mm⁴. Proposed value: 16 Hz.
- The 60 Hz on rigid bars is met only up to 692 mm. Apply it to the lidar support, not to the rails.
- **Do not run the vibration and shock levels on a car rack.** They put 145 to 170 MPa into the crossbars, with cracks after about half an hour of the 8 h (rough fatigue estimate). The new rail lasts up to 760 mm (damage 0.6), not at 900 mm (1.5). Test the pod alone on a fixture.
- Eight clamp bolts at 4 Nm hold driving loads with a slip safety of 8.5 along the car and 14 sideways. In the crash friction gives 1.2, then the bolts bear against the bar slot.

## Levers and second retention

**Lever:** 1,200 N down and 830 N forward on each side, 1.5 kN at 35° from vertical. That is twice the driving pull with one lever open.

**Holding capacity** along the lever: 2.0 kN for driving (three times the pull with one lever open), 2.9 kN with a hit from behind and no rear stop. Latches in search excerpts reach about 3.2 kN and are enough for the road. The shock test needs 5.7 kN, 8.6 kN with a margin of 1.5. Agree on a lower shock level for the whole pod, or clamp the rear with bolts in that test.

**One lever open:** the pod stays on. The other lever and the hook across from it carry up to twice the force. The calibration is lost.

**Both levers open:** the pod can leave the car. The rear rises over its stop and drag pulls the pod out of the hooks. A loose pod flies at 175 km/h, with a 20 m/s gust at 103 km/h, with high coefficients at 52 km/h. So it needs:

1. A spring catch in the middle of the rear edge that snaps in by itself and has its own release. It sees 430 N in driving. Design it for 1,300 N.
2. A tether from the pod body to a crossbar, not to a rail. A loose pod can turn its large face into the wind (690 N). A 25 mm polyester sling, 0.5 m long with 20 mm slack at most, then sees 3.5 kN and breaks at about 20 kN. A 4 mm steel rope has a safety of only 1.6, a 6 mm rope 2.5. The specification asks for steel and has to change. Protect the sling from sun and edges.
3. A sign that shows an open lever, for example a switch. The right lever hits the mated cable plug only after about 20°. An over-centre lever has let go by then, so this is no interlock. Turn the lever outward, or let the plug block it from the first degree.

## Lidar and roof load

| Lidar support | First mode (Hz) | Tilt, 160 km/h with gust and braking | Safety in shock |
|---|---:|---:|---:|
| Plastic dome at 23 °C | 52 | 0.14° | 2.0 |
| Plastic dome at about 80 °C | 37 | 0.27° | 1.3 |
| Plastic dome thinned to 2 mm by forming, 23 °C | 28 | 0.46° | 1.5 |
| Four posts | 202 | 0.004° | 3.8 |

0.27° is 0.48 m at 100 m. In a bend with side gust the CAD rails add 0.22° of roll, the new rails 0.03°. In shock the lidar sees 79 g. Its datasheet excerpt allows 100 g for 11 ms.

The kit weighs 15.4 kg in the CAD and 21 kg with the changes. With 8 kg of crossbars and 0.6 kg of cable the roof carries 30 kg. That leaves 20 kg at a 50 kg limit and 45 kg at 75 kg. At 34 kg (an old RAV4) 4 kg are left.

## Assumptions and how far off this can be

| Assumption | Basis | Possible error |
|---|---|---|
| Drag 0.8, lift 0.4, side 1.0, air 1.2 times faster over the roof, gust included | assumed, as in [structure.py](../../analysis/structure.py) | wind forces half to double |
| Crossbar 40,000 mm⁴, feet 1.0 m apart | assumed for an 80 x 30 mm wing bar | first mode 15 to 22 Hz for 25,000 to 60,000 mm⁴ |
| Pothole 60 mm deep, 600 mm long, 20 to 100 km/h, quarter car, damping 5 % | general knowledge | factor 2, more likely too high |
| Vibration 27.1 m/s² rms, shock 500 m/s² for 6 ms | specification, spectrum from a search excerpt | 30 % through the damping |
| Crash 10 g, times 1.5 for the peak, same from behind | magazine test (search excerpt), factor assumed | factor 1.5 |
| 6063-T6 170 MPa, 6061-T6 240 MPa, ASA 45 MPa, half when hot | general knowledge | 6063-T6 for the new rail lowers its safety by 30 % |
| Fatigue: 56 MPa stress range at 2 million cycles, slope 4 | general knowledge, class for members with holes | life by a factor of 5 |
| Friction 0.2, rope and sling strength, rack 8 kg, 2 kg for cooling changes | assumed | 30 % |
| Dome as a flat plate, clamped at the shoulder | hand formula, the real curve is stiffer | factor 1.5 to 2 |
| Roof limits of 34 kg (2005 RAV4), 50 kg (Seat Mii, Skoda Citigo, Opel Adam), 68 to 75 kg (Tesla), rack included | search excerpts | check each car |

The decision for the road does not hang on these errors. With twice the driving loads and one lever open the other lever still does not lift off (1,107 N against 1,200 N), and the new rail keeps a safety of 7. The CAD rail stays between 12 and 15 Hz at 760 mm in every variant.

Check of the model: sag 0.653 mm by hand, 0.654 mm in the model. Mode 19.5 Hz by hand without the rail mass, 18.6 Hz in the model. The pothole and the shock response were also recalculated with separate code and agree within 3 %. Not covered: stress in the body around the lugs, holes in the tube, lid screws, flutter of the dome, boards and sensors inside the pod, and a pod that is not centred between the bars.

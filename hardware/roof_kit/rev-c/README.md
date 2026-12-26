# Revision C: the simple version

Status: concept, 26 December 2026. A space model, a heat estimate and pictures exist. No board, drawing or order list has been made for it yet. The rest of this folder describes revision B, which works on paper but has too many costly parts to sell.

Revision C keeps the idea of one pod on the roof and removes everything that a customer does not need. Two versions come from the same housing and the same boards:

| | Base | Full |
|---|---|---|
| Computer | Jetson T4000 | Jetson T5000 |
| Cameras | 6: wide to all four sides, tele front and rear | the same |
| Radar | 3: long range front, one at each rear corner | the same |
| Lidar | none, the cover stays closed | spinning lidar with 16 or 32 lines on top |
| Position | GNSS with centimetre corrections, one antenna, motion sensor | the same |
| Size with radars | 390 x 399 mm, 151 mm above the crossbars | the same, 249 mm with lidar |
| Weight in the model | 8.2 kg, plus 2.4 kg rails | 9.2 kg, plus 2.4 kg rails |

![Base version](base.jpg)
![Full version](full.jpg)

## What changes against revision B

| Part | Revision B | Revision C | Why |
|---|---|---|---|
| Boards | six boards of five types | two: main board and power board | Fewer boards, connectors and cables between them |
| Cameras | GMSL cameras in metal housings, two receiver boards | camera modules with the same Sony ISX031 sensor and image processor, on short flat cables to the main board | All cameras sit within 200 mm of the board, so the long distance link is not needed |
| Radars | five | three with about 120 degrees each | Three cover the full circle with no overlap |
| Lidar | 128 lines, always fitted | 16 or 32 lines, only in the full version | See limits below |
| Housing | milled from one block, 6061 | box of bent sheet, standard heat sink as the lid, thin plastic cover | No large milled part |
| Mount | own rails with hooks, levers and a catch | two standard T-slot rails, four bolts with knobs, safety sling | Bought parts. Taking the pod off takes a few minutes instead of seconds |
| Car plug | MIL round connector | one sealed power plug, one signal plug, one network plug | Common car parts |

What stays: power board RK-PWR, its firmware, the time and trigger firmware of RK-NAV (its controller moves to the main board), the radar, camera and ROS 2 software structure.

## Checks so far

- `python layout.py` finds no parts that overlap, in both versions. It also counts how much of each camera view is blocked by the pod itself.
- Up to 15 degrees above the horizon, 0.3 to 3.5 percent of each wide view and 1.6 percent of the front tele view is blocked by the pod: front radar, rail clamps, plugs. The cover cuts off the sky, from about 27 degrees upward at the edges of the picture and from about 44 degrees in the middle.
- The lidar sees 98 percent of its field. The rest is the cover, downwards to the rear.
- `python heat.py`: plate at the module 67 °C for the T4000 at 90 W and 76 °C for the T5000 at 130 W, with 45 °C outside, sun, a standing car and two fans. The limits are 75 and 80 °C. The fan curve and the pressure loss are assumed, so take 5 K as the error. The T5000 has no more than that in reserve.

## Limits a customer should know

- The base version has no lidar. Distance comes from radar and cameras.
- The rear corner radars reach about 40 m. Fast traffic from behind on a motorway is seen by the rear tele camera first.
- Three radars leave no overlap at their edges. Detection is weakest at about 60 degrees left and right of the driving direction and straight behind.
- A lidar with 16 or 32 lines sees fewer points per object than one with 128. Small objects far away get few hits.
- Camera modules are bare boards behind flat windows. They need a sealed housing and a check against radio noise beside the GNSS antenna.

## Open points before the main board is drawn

1. Camera modules: lens of 30 degrees, trigger input, two data lanes, Linux driver for JetPack 7.
2. Radars: approval for the country of use, and three on one or two CAN buses with separate addresses.
3. Main board: six camera ports with two lanes each. The present board brings out only four camera clocks.
4. Lidar: size and holes from the drawing of the chosen type. The model uses 103 mm diameter and 78 mm height.
5. Heat sink: profile from stock. The model uses 300 x 300 x 40 mm with 10 mm base and 10 mm fin pitch.

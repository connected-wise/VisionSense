# Installation guide

RK1 roof kit, revision A. For technicians who fit the kit to a car, and for the test crew that uses it.

> **Draft. This kit has not been built.** The guide describes a design. No step has been tried on a real car. No strength, water,
> vibration or electrical test has been done. Do not use this guide to put a kit on a public road until the gate in
> [compliance and safety, section 10](compliance-and-safety.md#10-gate-before-the-first-kit-leaves-the-maker) is passed.

Numbers without a link come from [spec/spec.yaml](../spec/spec.yaml). Marks used in the text:

| Mark | Meaning |
|---|---|
| (E) | From a search excerpt. We did not open the linked page. Check it before you rely on it |
| (C) | Calculated from the spec or by a script in this folder |
| (choice) | Our own proposal. It may change after the first tests |
| "See mechanical design document" | The value belongs in [mechanical/DESIGN.md](../mechanical/DESIGN.md). It was not available when this draft was written. **Do not guess it. Stop and ask.** |

## 1. Read this first

- The kit records and processes sensor data. It does not drive, steer or brake the car. A trained driver must be in control at all times.
- The stop button in the cabin stops nothing on the car. It only removes a "motion permitted" signal and marks the recording.
- The kit weighs 25 to 30 kg. **Two people are the minimum to lift it.** Use a hoist or four people if you do this often.
- The kit makes the car about 0.5 m taller. Measure the height and put the label in front of the driver.
- The battery fuse goes in last and comes out first.
- Do not open the compute box, the lidar or a radar.

| Danger | What can happen | What you do |
|---|---|---|
| Kit comes loose | It can kill someone | Follow the torque table. Fit the tether. Check before each drive |
| Low roofs and barriers | Kit torn off | Measure. Fit the height label |
| Battery short circuit | Fire, burns | Fuse out while you work. No rings or watches near the battery |
| Hot metal | Burns | The outer skin can reach about 62 C, or 77 C when aged or dirty, in the sun at 50 C ambient (C, [thermal analysis](../analysis/thermal.py)). Wait 30 minutes after switch-off before you touch the rear outlet or the metal parts (choice) |
| Laser | Eye injury if the lidar is damaged | The lidar maker advises against [looking into the window at close range](https://www.manualslib.com/manual/3021020/Ouster-Os1.html) (E). Never switch on a kit with a cracked lidar window |
| Radar | Radio exposure | Keep 20 cm away from the radars while they are on, as the maker's guide for a [sister model](https://manuals.plus/smartmicro/umrr9d98-moving-platform-manual) asks (E) |
| Working at height | Fall | Two stable platforms, dry shoes, no standing on tyres or door sills |

Stop the work and ask if any check in section 4 fails.

## 2. What is in the box

This is the planned packing list. Tick each line.

| No. | Part | Qty |
|---|---|---|
| 1 | Roof unit with four feet, lidar cover and connector caps fitted | 1 |
| 2 | M8 T-bolts with washers and security nuts, for 20 mm track | 8 |
| 3 | M8 T-bolts with washers and security nuts, for 24 mm track | 8 |
| 4 | U-bolt adapter plates for square and round bars, with U-bolts | 4 |
| 5 | Steel safety tether with two locking shackles | 1 |
| 6 | Battery cable, 8 AWG, with 4-way sealed plug and fuse holder. Fuse packed separately | 1 |
| 7 | 40 A fuse, one spare | 2 |
| 8 | Control cable, M12, 8 pin, roof unit to cabin unit | 1 |
| 9 | Cabin network cable, M12 X-coded to RJ45 | 1 |
| 10 | Cabin unit with power switch and stop button | 1 |
| 11 | Ignition wire with 1 A in-line fuse | 1 |
| 12 | Cable clips, edge protection, abrasion sleeve, cable ties | 1 set |
| 13 | Key for the security nuts | 1 |
| 14 | Height label, driver warning card, paint marker | 1 set |
| 15 | Calibration record and test record for this serial number | 1 |
| 16 | This guide, user guide, security sheet with first login | 1 set |

Not in the box: crossbars, torque wrench, computer for the cabin network, network switch.

## 3. Tools

- Torque wrench for the values in section 6.4, with hex and socket bits. Calibrated within the last 12 months (choice).
- Tape measure, 5 m. Long straight edge or laser level. Digital angle gauge.
- Two stable work platforms, about 40 cm high, each rated for a person plus 15 kg.
- Multimeter. Plastic trim tools. Wire brush. Side cutters.
- Work gloves, eye protection, a soft blanket for the roof.
- Two people. A third person helps to guide the kit.

## 4. Vehicle checks before you start

Do these checks for each pair of car and kit. Write the results in the sheet in section 13. Every line must pass.

### 4.1 Roof load while driving

1. Find the roof limit **for driving** in the car's owner's manual. Do not use the higher value for a parked car. Example: one car maker's
   rack is rated for [150 lb while driving and 495 lb parked](https://shop.tesla.com/product/model-3-roof-rack) (E). Its manual prints the
   driving limit as [65 kg](https://digitalassets.tesla.com/tesla-contents/image/upload/model_3_roof_rack_owners_manual_en) (E).
2. Find the limit of the crossbars on their label. It must be at least 65 kg.
3. Take the lower of the two values.
4. Add up everything on the roof: bars and their feet, kit, tether and cables. Read the kit's real mass from its type label.
5. The sum must not be above the lower value. Nothing else may be carried on the roof.

| Example | Car A | Car B |
|---|---|---|
| Roof limit while driving | 75 kg | 34 kg |
| Crossbar limit | 100 kg | 100 kg |
| Lower value | 75 kg | 34 kg |
| Bars with feet (example value, weigh yours) | 6 kg | 6 kg |
| Kit at its mass limit | 30 kg | 30 kg |
| Tether and roof cables (example value) | 1 kg | 1 kg |
| Sum | 37 kg | 37 kg |
| Result | **Pass**, 38 kg to spare | **Fail.** Do not fit the kit |

Car B is not invented: older versions of one popular SUV are listed with limits of
[34 kg and 46 kg](https://www.autoroamer.com/posts/toyota-rav4-roof-rack-weight-capacity.html) (E).

Check also that the car with crew, luggage and kit stays below its permitted total mass and axle loads.

### 4.2 Crossbars

| Check | Requirement |
|---|---|
| Type | Aluminium bars with a T-track, 70 to 90 mm wide. Square or round steel bars only with the adapter plates (part 4) |
| Track width | 20 to 24 mm. [Both sizes are common](https://www.thule.com/en-gr/cargo-carrier/cargo-accessories/thule-t-track-adapter-696-6-_-696600) (E). Pick the matching T-bolts |
| Spread | 600 to 940 mm between the centre lines of the two bars, 760 mm is best. Stay inside the car maker's own spread rule |
| Straight and level | Both bar tops at the same height within 5 mm, and parallel within 5 mm (choice) |
| Length | The bar must reach at least 20 mm past the outer edge of each kit foot |
| Condition | No cracks, no bent feet, no missing covers. Bar feet tightened to the bar maker's torque |
| Not allowed | Inflatable racks, suction racks, magnetic racks, bars clamped to plastic trim |

### 4.3 Total vehicle height

The top of the lidar is 390 mm above the top of the crossbars.

**Total height = height of the crossbar top above the ground + 390 mm**

Worked example for the reference car (C):

| Step | Value |
|---|---|
| Roof skin above the ground | 1,680 mm |
| Crossbar top above the roof skin | + 85 mm |
| Kit above the crossbar top | + 390 mm |
| **Total** | **2,155 mm, about 7 ft 1 in** |

Many people expect a car of this size to fit any garage. It does not. US building codes based on the International Building Code ask for a
clear height of only [7 ft, 2,134 mm](https://www.portland.gov/ppd/code-policy/building-official-determinations/bod-06-01-parking-garage-headroom)
(E). This example car with the kit is 21 mm too tall for a garage of that height.

Rules:

1. Measure your own car. Do not copy the example. Measure with the car empty and the tyres at the right pressure, because the car is
   tallest then.
2. Measure again after the kit is fitted. The two results must agree within 10 mm.
3. Round up to the next 10 mm and the next full inch. Write the value on the height label in metres and in feet and inches. For the
   example the label reads 2.16 m, 7 ft 2 in.
4. Do not pass under anything that is less than 100 mm higher than the label value (choice). Ramps and speed bumps lift the car.
5. In Great Britain a vehicle with a travelling height above 3 m needs a
   [height notice in the cab](https://www.legislation.gov.uk/uksi/1986/1078/regulation/10) (E). This can apply to high-roof vans.

### 4.4 Roof, doors, glass and aerials

| Check | How | Pass |
|---|---|---|
| Space under the kit | The lowest point of the skin is 6 mm above the bar top. Measure the highest roof part between and near the bars | At least 20 mm free everywhere (choice) |
| Sunroof | Close it. If it slides or tilts above the roof, make sure that nobody can open it. Ask the car maker how to disable it | Closed and disabled. Tag on the switch |
| Shark-fin aerial | It must not be under the kit. On the reference car the kit ends 2,890 mm behind the front bumper and the roof ends at 3,550 mm (C), so an aerial at the rear edge is free | At least 50 mm from the kit on all sides (choice) |
| Phone, radio, emergency call | Try them before and after fitting | No change that you notice |
| Doors | Open every door fully. The kit is 1,120 mm wide | At least 20 mm between door edge and kit (choice) |
| Tailgate or trunk lid | Open it slowly with one hand on it. Spoilers move forward when the tailgate opens | At least 30 mm to the kit and to the cables (choice) |
| Windscreen | The kit's front edge must stay behind the top edge of the windscreen | No part above the glass |
| Third stop lamp and rear lamps | Look from 10 m behind the car with a helper on the brake pedal | Fully visible |
| Curtain airbags | Find their position in the owner's manual or the car maker's repair data. They usually sit along the roof edge above the doors | The cable route does not cross or cover one |
| Panorama glass roof | Read the owner's manual | Roof bars are allowed |

### 4.5 Electrical system

- 12 V battery with the negative pole on the body. **Never connect the kit to 24 V or 48 V, or to the high-voltage system of a hybrid or
  electric car.**
- With the engine running, the voltage at the battery is between 13 and 15 V. It must never be above 16 V.
- The kit draws up to 27 A (T4000) or 33 A (T5000) at a low battery voltage of 9.5 V, cable loss included
  (C, [power analysis](../analysis/power.py)). The alternator or DC converter must have this in
  reserve.
- Do not use a cigarette-lighter socket. They are commonly limited to [120 W](https://www.mazda.ca/en/digital-owners-manual/2024/mx-5/contents/67150100.html)
  (E). The kit needs up to 280 W.

## 5. Prepare

1. Park on level ground. Handbrake on, ignition off, key out.
2. Clean the roof, the bars and the tracks. Take out the rubber strip of each track.
3. Put the roof unit on a table near the car. Check it for damage. Leave the lidar cover and all connector caps on.
4. Read the serial number and mass from the type label. Write them in the check sheet.
5. **Check that the fuse is not in the battery cable.**
6. Lay a blanket on the roof between the bars.

## 6. Fit the roof unit

### 6.1 Set the feet

1. Measure the distance between the centre lines of the two bars. Example: 760 mm.
2. Loosen the bolts that hold the four feet to the frame. Do not remove them.
3. Slide the feet so that the front and rear feet are the same distance apart as the bars. Keep the same offset on the left and right.
4. The middle of the kit should sit midway between the two bars. Move it only if the windscreen, door or aerial checks ask for it.
5. Tighten the bolts by hand.

For T-track bars, slide four T-bolts into the track of each bar, two for each foot. For square or round bars, put an adapter plate on each
bar where a foot will sit and leave the U-bolts loose.

### 6.2 Lift the unit

Two people at least. A third person guides the feet.

A lift to roof height is a hard lift. The common [NIOSH method](https://cdc.gov/niosh/ergonomics/about/RNLE.html) starts from 23 kg per
person under ideal conditions (E). For this lift, with each person on a 40 cm platform, our screening gives only about 8 kg per person
([calculation](compliance-and-safety.md#25-lifting)) (C). Use a hoist or four people when you can.

1. Agree who gives the commands. Clear the path. Place one platform on each side of the car, next to the bars.
2. One person stands on the left side of the unit and one on the right. Hold the unit only at the marked lift points on the frame.
   **Never lift by the skin, the lidar, the mast, a camera or an antenna.**
3. Lift from the table to chest height. Walk to the car. Rest the unit on the car's bars, front feet first, if the feet reach them.
4. Step onto the platforms one at a time while the other person and the helper hold the unit.
5. Set all four feet down on the bars. The arrow on the unit points to the front of the car. The connectors point to the rear.
6. Keep one hand on the unit until step 6.3 is finished.

Do not lift in strong wind, on ice or alone.

### 6.3 Fit the safety tether

Fit the tether before you tighten the feet.

1. Pass the tether through the tether eye on the kit frame.
2. Pass it round **both** crossbars, between the left and right bar feet, so that it cannot slip off the end of a bar.
3. Close both shackles and lock them.
4. Pull it tight by hand. It must not touch the roof or a cable. Slack: less than 50 mm (choice).

The tether holds the kit if a kit fixing fails. It does not help if a crossbar comes off the car. The exact path and anchor point: see
mechanical design document.

### 6.4 Align and tighten

1. Centre the unit. The distance from the left and right side to the ends of the bars must be equal within 5 mm (choice).
2. Set it straight. Measure from the left and right front corner to the front crossbar. Both values must be equal within 3 mm (choice).
3. Tighten all bolts by hand.
4. Tighten with the torque wrench in this order: front left, rear right, front right, rear left. Go round twice: first at half the
   torque, then at the full torque.
5. Put a paint mark across each nut and its foot.
6. Push the unit forward, back and sideways with both hands, with about 20 kg of force. Nothing may move against the bars.

| Fixing | Thread | Number | Torque |
|---|---|---|---|
| Kit foot to T-track bar, T-bolt | M8 | 8 | See mechanical design document |
| Adapter plate to square or round bar, U-bolt | See mechanical design document | See mechanical design document | See mechanical design document |
| Foot to kit frame | See mechanical design document | See mechanical design document | See mechanical design document |
| Tether shackles | See mechanical design document | 2 | See mechanical design document |
| Crossbar foot to car | Set by the bar maker | Set by the bar maker | Bar maker's manual |

**Do not use a general M8 torque table.** The aluminium track fails before the steel bolt does. The bar maker's limit for the track also
counts, and the lower value wins.

### 6.5 Measure the height

Measure from the ground to the top of the lidar cover, then take off the cover and measure again. Compare with section 4.3. Fill in the
height label and stick it where the driver sees it.

## 7. Route the cables

Three cables leave the rear of the roof unit:

| Cable | Goes to | Socket on the roof unit |
|---|---|---|
| Battery cable, 8 AWG, two conductors | 12 V battery | 4-way sealed power socket |
| Control cable, 8 pin | Cabin unit | M12, A-coded |
| Network cable | Computer in the cabin | M12, X-coded, marked CABIN |

Use the tailgate or a rear door. Do not use a front door: the opening is used most and the front pillar can hold an airbag.

1. Fix the cables to the kit frame and then to the rear crossbar. Leave no loose length that can flap.
2. Make a **drip loop**: let the cables hang lower than the point where they enter the car, so that water drips off before the seal.
3. Lay the cables side by side across the door seal, never on top of each other. Choose a straight part of the seal, away from the latch and
   the hinges.
4. Put the abrasion sleeve on the part that crosses the seal and the metal edge.
5. Close the door slowly. It must close with normal force. Pull each cable gently: it must not be crushed.
6. Inside, lead the cables down along the rear side of the opening and then under the sill trim or the carpet edge.
7. **Keep away from airbags.** Do not route a cable behind the pillar trim, under the headliner, or across the area where a curtain airbag
   comes out. The layout [differs from car to car](https://support.blackboxmycar.com/en-US/installing-dash-cam-with-airbags-inside-a-pillar-220021)
   (E). If you cannot find out where the airbags are, let the car maker's workshop route the cables.
8. Keep clear of seat rails, seat-belt reels, pedals and the steering column.
9. Clip the cables every 300 mm. Do not bend a cable tighter than ten times its diameter (choice).
10. Pour water over the seal for five minutes. Check that the inside stays dry.

A cable of this thickness may keep a door seal from closing fully. If water comes in, or the door does not close with normal force, choose
another place. The final cable shape for this point is still open in the design.

Do not plug in the battery cable yet.

## 8. Connect the battery

The fuse protects the cable as well as the kit. A short circuit between the battery and the fuse has no protection. That is why the fuse
sits close to the battery.

1. Check again: ignition off, **fuse not in its holder**, battery cable not plugged into the roof unit.
2. If the car maker says so, disconnect the negative battery terminal before you work on the positive one. Read the owner's manual first.
   Some cars lose settings.
3. Mount the fuse holder so that the wire from the positive battery terminal to the fuse is **no longer than 175 mm**. This is a marine rule,
   [7 inches](https://www.bluesea.com/support/articles/Circuit_Protection/99/DC_Main_Overcurrent_Protection_Requirements) (E), that we use as
   good practice. One supplier allows [18 inches in cars and prefers less than 7](https://www.optifuse.com/blog/blt3-400-fuse-block-installation-guide/) (E).
4. Lead the cable from the cabin to the battery through an existing rubber grommet in the bulkhead. Use a sleeve. Keep 100 mm away from
   exhaust, belts and fans. Do not drill the bulkhead without the car maker's data.
5. Connect the red wire to the positive battery terminal or to the car maker's positive connection point.
6. Connect the black wire to the ground point that the car maker names. If the negative terminal carries a small battery sensor, do not
   connect to the battery side of it. Use the body ground point, or the sensor will count wrongly.
7. Use the cable as supplied. Do not make it longer and do not use thinner wire.
8. Reconnect the negative battery terminal if you took it off.
9. With the fuse still out, measure at the kit end of the cable: 0 V between the pins for plus and minus.
10. Plug the battery cable into the roof unit until it clicks.
11. **Put in the 40 A fuse last.** Never use a larger one.
12. Measure at the battery. The voltage must not drop by more than 0.1 V. A small spark when the fuse goes in is possible.

If the fuse blows, take the cable off the kit and look for the fault. Do not try a second fuse first.

If the battery is in the trunk, use the same steps with a shorter route.

## 9. Fit the cabin unit

1. Choose a place that the **operator in the passenger or rear seat** can reach. Not in the driver's direct view, not on an airbag cover, not
   in the head or knee area, not where it can fly in a crash.
2. Fix it with screws or a rated clamp. Tape or a loose place on the seat is not allowed.
3. Plug in the control cable.
4. Connect the ignition wire to a 12 V circuit that is live only when the ignition is on. Use the 1 A in-line fuse. Do not use an airbag,
   brake or steering circuit.
5. Vehicle CAN is optional. Connect it only if you have the car maker's wiring data. The kit can only listen. **Do not close the solder link
   marked "CAN TX ENABLE".** With the link open the unit cannot send on the car's network.
6. Connect the network cable to the cabin computer.
7. Hang the driver warning card where the driver sees it.

### Status lights

The cabin unit has six lights. The names and colours come from the present circuit design. The meanings below are proposed. The software
that drives the lights is not written yet.

| Light | Off | Blinking | On |
|---|---|---|---|
| POWER, green | No supply, or standby | Starting or shutting down | Kit is running |
| READY, green | Not ready | Self test running | All sensors, time sync and storage are good |
| REC, red | Not recording | Disk almost full | Recording |
| FAULT, yellow | No fault | Warning, recording goes on | Fault. Part of the kit has stopped |
| STOP, red | Stop loop closed | Loop wiring fault | Stop button pressed or loop open. "Motion permitted" is off. **The car is not stopped** |
| SYNC, blue | No time source | Waiting for satellites | Time is locked to GNSS |

The marker button puts a mark in the recording. The slide switch mutes the buzzer. It does not mute the lights.

## 10. First power-on

Do this outdoors with a clear view of the sky, with the car parked and nobody within 1 m of the roof unit.

1. Take off the lidar cover and all sensor covers. Check that all windows are clean.
2. Start the engine, or put a hybrid or electric car in its ready state.
3. Set the cabin switch to ON. POWER blinks, then stays on.
4. Wait for the sequence: supply, computer, cameras, lidar, radars, fans. The lidar starts to turn. Below 5 C at the heat sink the fans stay off.
   This is normal.
5. SYNC blinks until enough satellites are found. This can take some minutes after a long break.
6. Wait for READY. If FAULT lights up or READY does not come within 5 minutes (choice), go to section 15.
7. Log in from the cabin computer with the data on the security sheet. Set your own password.
8. Open the sensor page. Check that you see seven cameras, one lidar and five radars. Wave a hand in front of each camera and check that the
   right picture moves.
9. Press the stop button. STOP lights up, the buzzer sounds and the recording gets a mark. Release the button. STOP goes out.
10. Try the car's own systems: radio, remote key, tyre pressure display, reversing camera, parking sensors.
11. Set the cabin switch to OFF. The kit closes its files and shuts down within 60 s. POWER goes out. **Do not pull the fuse before POWER is
    off.**

### Vehicle pose

The kit is calibrated at the factory. The factory does not know how the kit sits on your car. Drive a short, straight, level road at steady
speed with a passenger as operator and run the vehicle pose step. Repeat it each time the kit has been off the car.

### First drive

Drive the first 50 km at 80 km/h or less (choice). Stop after 10 km and after 50 km. Check all fixings with the torque wrench both times.

## 11. Use

### 11.1 Limits

| Limit | Value |
|---|---|
| Top speed | 130 km/h, or the lower limit of the car or bar maker |
| Strong side wind, snow or ice on the kit | Slow down. Stop and clear ice. Do not drive in a storm warning |
| Road | Paved roads. Not for off-road use |
| Ambient | -25 to +50 C. The fans are the weak point in the cold and need a test below -10 C |
| Height | The value on your label |
| Other roof load | None |

The car behaves differently with 25 to 30 kg high on the roof. Brake earlier and take bends more slowly.

### 11.2 Checks before each drive

This takes about three minutes.

- [ ] Walk round the car. No loose, cracked or missing part.
- [ ] All paint marks on the nuts line up.
- [ ] Push the kit by hand from the side. No movement.
- [ ] Tether closed and locked.
- [ ] Cables clipped, drip loop in place, door closes normally.
- [ ] Camera and lidar windows clean. Radar faces free of ice, mud, stickers and film.
- [ ] Lidar window has no crack or deep scratch.
- [ ] Connector caps on all unused connectors.
- [ ] Sunroof closed.
- [ ] Height label visible. The driver knows the value and the route.
- [ ] READY is on and FAULT is off.
- [ ] The operator, not the driver, uses the computer.

### 11.3 Re-torque interval

| When | What |
|---|---|
| After 10 km and after 50 km | All fixings of kit and bars, with the torque wrench |
| Before each drive | Look at the paint marks, push by hand |
| Every 1,000 km or every month, whichever comes first | All fixings with the torque wrench. Write it down |
| After a hard stop, a kerb hit, a rough road or an attempted theft | All fixings, tether, bars and the car's roof points |
| Each time the kit has been off the car | Start again from the top of this table |

Similar products use the same kind of interval. One car maker's rack manual asks for a check
[every month or 1,000 km](https://www.manualslib.de/manual/1146464/Suzuki-99176-70T00.html?page=15) (E), and a roof tent maker asks for one
[before every journey and every 100 miles](https://tentbox.com/blogs/help-guides/tentbox-user-guidelines) (E). The road test T08 in
the [test plan](compliance-and-safety.md#5-test-plan) must confirm our values.

If a nut has turned more than a quarter turn between two checks, take the kit off and look for the reason.

### 11.4 Parking

- Set the cabin switch to OFF at the end of the drive and wait until POWER is out.
- A kit that is left running with the engine off can use 12 Ah, a fifth of a 60 Ah battery, in 30 to 36 minutes at full load
  ([power analysis](../analysis/power.py)) (C).
- Pull the fuse if the car stands for more than two weeks.
- Take the kit off or park indoors overnight. It is a target for thieves.

## 12. Washing and storage

**No car wash with the kit fitted.** Brushes, rails and rollers can hit the kit, and the car is too tall for most of them. The box is designed
for a high-pressure jet, but this has not been tested.

| Part | How to clean |
|---|---|
| Skin | Water, mild soap, soft cloth |
| Camera and lidar windows | Rinse first, then a clean microfibre cloth with water or lens cleaner. No scraper, no dry wiping |
| Radar faces | Water and soft cloth. No polish, paint or film |
| Connectors | Keep dry. Put the caps on before you clean |
| Car with the kit fitted | By hand with a hose at low pressure. Keep the jet away from connectors, windows and the air outlet |

Storage: dry the kit first. Put on the lidar cover and all caps. Stand it on its four feet or in its transport case, never on the lidar or on its
side. Keep it dry and between -40 and +70 C. The fuse stays out of the cable. Remove the battery cable from the car, or tape its open plug
and leave the fuse out.

## 13. Check sheet

Copy this page for each fitting.

| Item | Value | Pass |
|---|---|---|
| Date, place, technician, second person | | |
| Car: make, model, year, plate | | |
| Kit serial number and mass | kg | |
| Roof limit while driving, page in the owner's manual | kg | |
| Crossbar make, type, limit | kg | |
| Total load on the roof | kg | |
| Bar spread, centre to centre | mm | |
| Crossbar top above the ground | mm | |
| Calculated total height | mm | |
| Measured total height | mm | |
| Height label fitted | | |
| Space under the kit, doors, tailgate, aerial, sunroof | | |
| Third stop lamp visible | | |
| Airbag positions checked, source | | |
| Torque: kit feet, bar feet, tether | N m | |
| Torque wrench number and calibration date | | |
| Battery voltage, engine off and running | V | |
| Fuse 40 A, distance to the battery | mm | |
| All 13 sensors seen | | |
| Stop button test | | |
| Car systems work: radio, key, tyres, camera, emergency call | | |
| Torque check after 10 km | | |
| Torque check after 50 km | | |
| Signature | | |

## 14. Remove the kit

1. Set the cabin switch to OFF. Wait until POWER is out. Engine off.
2. **Take out the fuse at the battery first.**
3. Wait 30 minutes if the kit was running in the heat.
4. Put on the lidar cover.
5. Unplug the three cables at the roof unit. Put the caps on both sides at once.
6. Place the platforms. Two people hold the unit from here on.
7. Loosen the four feet in the reverse order. Take out the bolts or the U-bolts.
8. Open the tether last, while both people hold the unit.
9. Lift the unit straight up and carry it to the table. Use only the lift points.
10. Take the cables out of the door seal. Check the seal.
11. **Remove the height label** or cover it.
12. If the battery cable stays in the car, insulate its open plug, tie it down and keep the fuse out.
13. Check the T-bolts, tether and feet for wear. Replace a T-bolt that is bent or has a damaged thread.

## 15. Faults

Before you unplug anything, set the switch to OFF, wait until POWER is out and take out the fuse.

| What you see | Likely cause | What to do |
|---|---|---|
| All lights off with the switch ON | Fuse out or blown, battery cable not plugged in, control cable loose | Check the fuse, both plugs and the battery voltage. If the fuse is blown, find the short circuit first |
| Kit does not start, battery is weak | Battery below 10.5 V. The kit refuses to start | Start the engine or charge the battery |
| Kit stops as soon as the engine starts | Voltage drops while the engine is cranked | Switch the kit on after the engine runs. If it goes on, test the battery and the ground point |
| Kit stops a while after the engine is off | Ignition sense or low-battery shutdown | Normal. Check the set time in the settings |
| Kit does not stop with the ignition | Ignition wire on a circuit that is always live | Move the wire to a switched circuit |
| Fuse blows at once | Crushed or chafed cable, plus and minus swapped | Unplug the kit. Measure the cable. Look at the door seal and the bulkhead |
| Battery flat after some days | Cabin switch left on, or standby current too high | Set the switch to OFF. Measure the current with the kit in standby: it should be below 5 mA. If it is higher, pull the fuse and call support |
| FAULT on, computer hot | Air outlet blocked, fan failed, sun and heat | Clear the outlet, park in the shade, let it cool. If it comes back, call support |
| Fans do not turn in the cold | Heat sink below 5 C | Normal. They start later |
| SYNC does not come on | No view of the sky, antenna dirty, metal above the kit | Drive outdoors. Clean the antenna covers. Wait 10 minutes |
| One camera missing | Cable or plug of that camera, blocked window | Restart once. Note the camera number. Call support. Do not open the box |
| Picture fogged | Moisture on or behind the window | Wait 15 minutes with the kit on. If fog is behind the glass, water has got in: stop using the kit |
| Lidar missing or turning unevenly | Supply or network of the lidar, damage | Do not look into the window. Switch off. Look for damage. Call support |
| One radar missing or sees nothing | Mud, ice, sticker, cable | Clean the face. Restart once. Call support |
| Sensor data do not match each other | Kit has moved on the bars, wrong pose | Check fixings and paint marks. Repeat the vehicle pose step |
| STOP stays on | Button still pressed, plug loose, loop broken | Release the button. Check the control cable |
| No connection to the cabin computer | Wrong socket, wrong network settings | Use the socket marked CABIN. See the security sheet |
| Slow data to the computer | Link has dropped from 10 to 1 Gbit/s | Check the cable and the computer's network card |
| Water inside the car | Cable at the wrong part of the seal, no drip loop | Move the cable, make the drip loop, repeat the water check |
| Wind noise or whistling | Track strips missing, loose cable | Put the strips back between the feet, clip the cable. Check the fixings |
| Car shows a warning light, radio or key fails | Ignition wire or ground on the wrong circuit, interference | Take out the fuse. If the warning goes away, do not drive with the kit. Call support |
| Kit moves by hand, or a paint mark is broken | Loose fixing | **Do not drive.** Take the load off, find the reason, fit again with the torque wrench |
| Kit was hit, or the car was in a crash | Hidden damage | Do not use the kit again. Send it for inspection. Replace the tether and all T-bolts |

Report each loose fixing, burnt smell, blown fuse and crash to the maker with the serial number. The maker needs this to find safety defects.

## 16. Open points in this guide

- All torque values, the U-bolt sizes, the tether path, the lift points and the security nut type.
- The cable shape at the door seal, and whether the 8 AWG cable fits the 4-way plug without a splice.
- The housing and the clamp of the cabin unit.
- The software behind the lights, the login page and the vehicle pose step.
- A trial by two technicians who have never seen the kit, on at least two different cars.

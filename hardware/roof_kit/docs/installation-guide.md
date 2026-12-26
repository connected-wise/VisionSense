# Installation guide for the roof pod

**Draft for prototypes. Nobody has built a pod or tried these steps.** For a trained technician. Until the tests in the [hardware audit](hardware-audit.md) under "What stays open" have passed, no kit goes into a car and the computer module stays at 100 W or less.

Marks: (C) calculated, not measured. (E) from a search excerpt or a cited page. (P) proposal of this guide without a source. (F) read in the firmware, not tried on hardware. (K) general practice from memory, without a source: the manual of the car counts.

Two rails with hooks and levers stay on the crossbars. The daily job is: **pod on, two levers, sling, one cable.** Each lift also needs the carrying grips and one check with a meter. Preparing a car is a workshop job, done once.

| When | Steps | Who |
|---|---|---|
| **Workshop,** once for each car and after work on rails, sling, cable or battery | Rails, gap at the rear stops, force of the levers, length of the sling, cable, fuse, polarity (section 4). First start and self-test (sections 6 and 7) | Technician |
| **Each lift** of the pod | Grips on, pod on, two levers, sling, housing to car with a meter, cable, grips off (section 5). A short drive to compare the heading (section 8) | Two persons and a hoist, or three persons |
| **Every day while the pod stays on the car** | Look at levers, sling, plug and lenses (section 11, first row). No tool, no meter | Driver |

## 1. Rules

- **Two persons and a hoist, or three persons, lift the pod,** until a trial has shown that two are enough.
- **Hold the pod only at the two carrying grips.** They go on before each lift and come off before the drive.
- **Two checks with a meter.** Polarity at the plug: before the first plug on each car and after work on cable or battery. Housing to car: at each lift, before you plug in.
- **Never unplug a running kit.** The contacts are not made to break 20 to 30 A. Section 10 says how to switch it off and how to check that it is off.
- **The pod starts as soon as it is plugged in,** also with the ignition off (F). The large load follows about 10 s later, so lock the plug at once.
- **A kit needs its ignition wire or an off switch** (P). Without both nobody can switch it off at the car, see section 6.
- **The housing of the pod is battery minus.** It must not touch the metal of the car.
- The lead for a stop switch is not a safety function. The kit has no safety rating.
- Do not look into the lidar window [at close range](https://www.manualslib.com/manual/3021020/Ouster-Os1.html) (E). Do not switch on a kit with a cracked lidar.
- Keep 20 cm away from working radars, as the maker asks for a [sister model](https://manuals.plus/smartmicro/umrr9d98-moving-platform-manual) (E).
- After a crash or a drop, pod, rails and sling go to the workshop.

## 2. Does the car fit?

| Point | Needed |
|---|---|
| Crossbars | Aluminium with T-slot on top, 70 to 90 mm wide, rated for 65 kg or more |
| T-slot | 20 to 24 mm, [both sizes are common](https://www.thule.com/en-gr/cargo-carrier/cargo-accessories/thule-t-track-adapter-696-6-_-696600) (E). The CAD assumes 22 mm. Order M8 T-bolts with a 60 mm long nut that fit the bar |
| Distance between the bars | **600 to 940 mm** from middle to middle. The clamps slide on the rails, nothing is drilled. At 940 mm they end flush with the ends of the rails (C) |
| Bars above the roof | 85 mm on the reference car. Lower bars cost [view near the car](../analysis/README.md) |
| 12 V battery | The cable from plug to battery is **6.0 m long at most**. That fits a battery in or below the trunk or below the rear seats. The way to the engine bay is 6 to 7.6 m on the reference car (estimate) |
| Tailgate | The seal must close over a flat cable of 45 x 7 mm |
| Battery | 12 V, minus on the body. No kit on a 24 V or 48 V supply |

**Roof load.** The pod weighs about 17.35 kg: 17.10 kg in the CAD and about 0.25 kg that is not drawn. The rails weigh 5.11 kg (C). The strength was calculated with 18 kg for the pod. That gives **23.3 kg** on the crossbars, and **31.9 kg** with a rack of 8 kg (assumed) and the cable on the roof. The lowest driving limit of car, bars and feet counts. 2 kg are left at a limit of 34 kg, 18 kg at 50 kg, 43 kg at 75 kg. One rack allows [65 kg](https://digitalassets.tesla.com/tesla-contents/image/upload/model_3_roof_rack_owners_manual_en), one SUV [34 or 46 kg](https://www.autoroamer.com/posts/toyota-rav4-roof-rack-weight-capacity.html), depending on the version (E).

**Height.** Total height = top of the crossbars above ground + 296 mm. The reference car comes to 2.06 m. Measure your car, add 10 mm (P) and put the number on a label in view of the driver. Some garages have only [2.13 m](https://www.portland.gov/ppd/code-policy/building-official-determinations/bod-06-01-parking-garage-headroom) (E). Great Britain asks for a [height notice](https://www.legislation.gov.uk/uksi/1986/1078/regulation/10) above 3 m, which a high van can reach (E).

## 3. Tools

Parts of the kit that do not stay on the car: setting gauge RK1-224, two carrying grips RK1-226 with bow handles and four screws M8 x 20, shims RK1-228 for the rear stops, shims RK1-149 for the levers. The four plug screws RK1-337 close the threads of the grips during the drive.

For the workshop:

- Torque wrenches 0.5 to 10 Nm, hexagon keys 2 to 5 mm, key for the M8 nuts, steel rule, calliper, feeler gauges
- Load cell of 5 kN with a block that stands in for the rear toe of the pod, spring scale
- Multimeter with thin probes that do not widen the sockets of the plug
- Insulated tools for the battery, cable clips, paper strips, water hose
- Computer with Ethernet, USB isolator for the service console

For each lift:

- Hoist with four shackles and long slings or a spreader, or a third person
- Stable platforms of about 40 cm, foam cradle, the multimeter
- Torque wrench for 5 and 10 Nm, with hexagon bits of 4 mm (plug screws) and 5 mm (screws of the grips)

## 4. Prepare the car once

### Rails

1. Clean the bars and measure their distance from middle to middle. Slide the two clamps of each rail and their T-bolts to this distance, equally far from the middle of the rail. Screw the rear tie between the rails: screws on the rails 6 Nm, end plates 8 Nm.
2. Lay the rails on the bars, hooks to the front, in the middle of the car and parallel to its long axis. Tighten the eight nuts by hand only.
3. Lay the setting gauge RK1-224 into both front hooks, against their stops. It sets the inner sides of the rails to **200 ±0.3 mm** and brings both hooks to the same place along the car. At the rear the tie does this. From front to rear the rails may be twisted against each other by 0.5 mm at most.
4. Tighten the eight nuts crosswise to **4 Nm**. Take the gauge out. It must come out by hand. If it jams, loosen the nuts and repeat.
5. Put the pod on **without the cable**, as in section 5, and close both levers. Measure the gap behind both rear lugs with a feeler gauge. Set it to **0.5 ±0.1 mm** with the shims RK1-228 of 0.1, 0.2 and 0.5 mm behind the liners of the rear stops.
6. Look at the plastic parts at hooks, rear stops, levers and tie. They insulate the pod. None may be missing or cracked.
7. Mark every nut with paint. Pull each rail by hand in all directions. Nothing may move.

The clamps stand **metal on metal**. Plastic below them creeps, and the bolts get loose. In a crash of 15 g the clamps hold by friction, with a safety of only 1.1 at 4 Nm (C). 6 Nm give 1.7, but then the clamps keep only 1.2 against yield and the lip of the slot carries 128 instead of 85 MPa. Use 6 Nm only if the maker of the bar allows it.

### Force of the levers

Each lever must press the pod down with **1,200 N** (C). Measure it once for each lever:

1. Pod off. Stand the load cell with its block in the place of the rear toe and close the lever.
2. Read the load cell. At the same time pull the end of the arm with the spring scale and note the pull when it passes its highest point.
3. Put the pod on and compare this pull. Correct it with the shims RK1-149 below the laminate of the lever shoe. 0.05 mm changes the force by about 250 N (C, from an assumed stiffness).

Write the pull of both levers into the record of the car. Section 11 says when to check it again.

### Sling

The sling stays on the car, in a loop round the rear crossbar. Its snap hook goes into the lug at the rear of the pod, 50 mm right of the middle. A slide buckle beside the bar sets the length. Set it once on the car, with the pod on and both levers closed. **Pull the buckle tight.** 20 mm of slack is the hard limit: pinch the webbing, a fold of 10 mm is 20 mm of slack.

| Distance of the bars | Free length from the hook to the bar (C) | Pull if the pod comes loose, 10 mm of slack (C) | 20 mm of slack (C) |
|---:|---:|---:|---:|
| 600 mm | 51 mm | 5.0 kN | 6.8 kN |
| 760 mm | 129 mm | 4.0 kN | 5.3 kN |
| 940 mm | 219 mm | 3.4 kN | 4.5 kN |

The sling is rated for 20 kN. The lug on the pod is the weak point: at 6.8 kN its safety against yield is 1.6, at 5.0 kN it is 2.1 (C).

### Cable

1. Bolt clamps A and B to the outer side of the right rail (3.5 Nm), into the two rivet nuts that the clamp of the rear crossbar leaves free. See the table below. Clamp A takes all pull. Leave 40 mm of slack between plug and clamp A.
2. Lead the cable over the roof with three flat clips, 250 mm apart, to the lower corner of the tailgate opening.
3. Lay the flat part over the edge of the roof, the battery wires side by side in the order **plus, minus, plus, minus**. Make a drip loop inside.
4. Bend radius: 90 mm fixed, 180 mm where the cable moves. Put a wear sleeve on the cable at the edge of the roof and in the tailgate (P).
5. Keep away from airbags. Their place [differs from car to car](https://support.blackboxmycar.com/en-US/installing-dash-cam-with-airbags-inside-a-pillar-220021) (E).
6. Close the tailgate on paper strips. If one pulls out easily beside the cable, choose another place. Then spray the seal with a hose. No water may get in.

| Distance of the bars | Clamp A, behind the middle of the rail | Clamp B |
|---:|---:|---:|
| 600 mm | 390 mm | 458 mm |
| 760 mm | 322 mm | 458 mm |
| 940 mm | 322 mm | 390 mm |

At some distances between these all three rivet nuts are free. Then take the two at the rear.

Inside the car the four battery wires stay **one tight bundle, tied every 100 mm, up to the battery posts**, with no other cable between plus and minus. With a wide loop the input of the pod can swing (simulated). See the [cable design](../mechanical/cable/README.md).

The cable parts inside the car into these branches:

| Branch | Goes to | If you do not use it |
|---|---|---|
| Battery plus and minus | Fuse and battery, next section | |
| Ignition wire (S6) | 12 V with the ignition on, 1 A fuse at the tap | Insulate the end. Then the off switch is needed |
| Off switch (S7, S8) | Switch that connects both wires. Closed means off | Insulate both ends one by one. If they touch, the pod does not start |
| Network, RJ45 | Computer in the car | Cap |
| CAN FD, 9 way plug | Service tool, 120 ohm at its end | Cap |
| Stop switch (S4, S5) | Contact that opens on "stop". **Not a safety function** | Cap. The kit runs, the contact "motion permitted" stays open |
| Motion permitted (S10, S11) | Input of the test car, at most 60 V, 0.1 A | Cap |
| Console, USB-A | Computer with a USB isolator | Cap |

Jumper JP5 on RK-PWR closes the stop loop inside the pod. **With JP5 closed a stop switch does nothing.** It is open as delivered. Ask the workshop before you fit a stop switch to a kit that ran without one.

### Battery and fuse

Read the manual of the car first. Steps with (K) are general practice.

1. Ignition off, key away from the car. Check with a meter: 12 V, and minus on the body.
2. In hybrid and electric cars stay away from **orange cables**. They carry high voltage (K).
3. Take the minus clamp of the battery off first and put it back last. Use insulated tools, no rings, no metal on the battery (K). Ask the maker of the car what has to be set again after that.
4. Leave the fuse of the kit out.
5. Mount the fuse holder within 0.2 m of the plus post, in a dry place. A maker of marine parts asks for [7 inches](https://www.bluesea.com/support/articles/Circuit_Protection/99/DC_Main_Overcurrent_Protection_Requirements) (E). Connect both plus wires.
6. Connect both minus wires to the minus **post** of the battery, not to the body. Many cars measure the battery current with a sensor on this post. Then the car does not see the current of the kit, and its charging or its start-stop system can go wrong (K). Ask the maker of the car where a second load may be connected. The wires must stay one tight bundle up to that point too.
7. Fuse: **40 A for the T4000 kit, 50 A for the T5000 kit**, type MIDI, 4.5 Nm (E).
8. Connect the ignition wire through its 1 A fuse to a point that has 12 V only with ignition on.

### Checks before the first plug

Do these once on each car, and again after every work on the cable or the battery. If you do not know who worked on the car, measure too. The pod is not needed. The contact names belong to this project. The label on the cable must give the matching cavities.

| Check | How | Pass |
|---|---|---|
| Short circuit | Fuse out, minus off the battery, plug free. One probe on L1, the other on L3, L4 and the body in turn. Then the same with L2 | No connection at any of the six |
| **Polarity** | Battery connected, fuse in. Red probe on L1, black on L3. Then red on L2, black on L4 | Battery voltage, **positive**. With a minus sign take the fuse out and correct the wires |
| Ignition | Volts from S6 to L3, ignition on and off | 12 V, then 0 V |

## 5. Put the pod on

**Weight and reach.** The pod weighs about 17.35 kg. With the grips on, the hands are 1.88 m above ground on the reference car and 0.70 m inside the side of the car (C). The [lifting method of NIOSH](https://cdc.gov/niosh/ergonomics/about/RNLE.html) ends at a height of 1.75 m, so nobody lifts from the ground. From a 40 cm platform, with the longest reach of the method (63 cm), it gives about 6 kg per person (C). Two persons would carry 8.7 kg each, and the real reach is longer than 63 cm. **So two persons alone are over the value of the method.** Use two persons and a hoist, or three persons, until a trial has shown that two are enough.

**Grips.** One grip RK1-226 with a bow handle on each side, on two screws M8 x 20 at 10 Nm. Never take longer screws, the threads end blind in the wall. The grips keep a safety of 3.4 with twice the weight and uneven hands (C). A hoist takes the four upper holes with shackles. Its slings must keep off the dome. Never hold the pod at lidar, dome, connector or grille.

**Who does what** (P). Person A stands at the right side of the car, where the cable is. Person B stands at the left side. Each has a platform and closes the lever on his side. Person A also does the sling and the plug. A third person helps at the rear edge. The lug of the sling and the release tab lie there, 0.90 to 0.95 m inside the side of the car (C). On the reference car nobody gets closer from behind, because the car goes on for about 2 m behind it. **Nobody has tried to reach them.** Try it first with a dummy of the same weight and size.

1. **Grips on.** Pod in its cradle. Take the four plug screws RK1-337 out of the side walls and screw on both grips.
2. Park on level ground, out of the wind, parking brake on. Levers open. An open lever stands up and shows its orange side. The plug hangs in its clip on the rail. Hooks and lugs must be clean and free of ice.
3. **Pod.** Lift it out of the cradle, the rear about 6 degrees higher than the front. Put the front lugs into the hooks and push forward. The left hook guides the pod, the right one has more play.
4. Take the fingers off the rails. Lower the rear until the catch in the middle **snaps**. Pull up at the rear: it must hold. Only then unhook the hoist.
5. **Two levers.** Each on his side: close the lever until its catch **snaps**. No orange side may be visible.
6. **Sling.** Person A: hook it into the lug and pull the slide buckle tight. **20 mm of slack at most.** With more slack the pull in a failure is higher than the lug is made for (C).
7. **Stop: measure housing to car.** The cable is still unplugged. Ohms from the shell of the pod connector to bare metal of the body and to a crossbar. Pass: no connection, 1 MΩ or more when dry (P). If the value is low, do not plug in. Look for metal dirt, a missing plastic part or conductive rubber. The first time on a car, also measure the polarity at the plug, section 4.
8. **Cable.** Person A: take the caps off, look for water and bent contacts, plug in and turn until it locks, without a pause. The pod starts now.
9. **Grips off.** Close the four threads with the plug screws RK1-337, 5 Nm (our choice, not calculated).
10. Switch the ignition on once. Only from then on does the pod follow the ignition (F).

Steps 1, 7 and 9 belong to **each lift**. While the pod stays on the car and plugged in, nobody repeats them. Step 7 is needed because dirt on the rails can bridge the insulation. With the cable plugged in the meter always shows a connection, because housing and body are both battery minus. The [supply board](../electronics/rk-pwr/DESIGN.md), section 3.1, gives the reason for both checks: with swapped wires the housing is battery plus, and a second way from the housing to the car is then a short circuit. How often to measure is a proposal, the owner decides.

If a lever closes without clear force or does not reach its catch, do not drive. The workshop measures its force again, see section 4.

## 6. Start and stop

**The pod has no lamp on the outside.** All messages come over the network. The lamps on the boards are visible only with the lid off.

| Event | What happens (F) |
|---|---|
| Plugged in | The pod starts by itself, with the ignition on or off. The computer gets its supply after 10 s |
| Ignition on | The pod starts. From the first time on it follows the ignition, until it is unplugged or the battery is taken off |
| Ignition off | After 60 s the computer shuts down. Wait **3 minutes** before you unplug |
| Ignition on, engine off | **The pod runs on and empties the battery.** At 11.5 V it only reports `BATTERY_LOW`. It stops when the voltage falls to about 7.9 V, and the car will not start any more. Do not leave the car like this |
| Ignition never on since plugging in, or no ignition wire | Runs while the battery is good. Stops below 11.5 V for 60 s, starts again above 12.8 V |
| Off switch closed (S7 to S8) | The pod shuts down in order and stays off |

**Kit without ignition wire and without off switch.** It runs day and night until the battery is at 11.5 V, so this guide does not allow it (P). If you meet such a kit: log in, `sudo poweroff`. It then stays off until the battery is connected again (F). Wait 3 minutes, take the fuse out, then unplug.

**Network.** The pod asks for an address by DHCP and also has the fixed address 192.168.61.1. It gives no address to your computer. Set your computer by hand to 192.168.61.2, mask 255.255.255.0, then:

```bash
ping 192.168.61.1
ssh <user>@192.168.61.1
```

The start of the ROS 2 nodes is in the [software guide](../software/README.md). Do not use the launch script of the main repository.

## 7. Self-test and first checks

Run this on the pod after the first fitting and after each repair. `<workspace>` is the folder from the [software guide](../software/README.md). Each shell needs the `source` line:

```bash
source <workspace>/install/setup.bash
sudo systemctl stop rk1-ros
ros2 launch rk1_bringup hw.launch.py     # stays open
# second shell:
sudo rk1-selftest
# stop hw.launch.py with Ctrl-C, then
sudo rk1-selftest power_board nav_board
sudo systemctl start rk1-ros
```

Each line says PASS, FAIL or SKIP and names the likely cause. No FAIL may remain. Then look at the data under open sky:

| Data | Look for |
|---|---|
| `/rk1/health`, `/rk1/faults` | No error. WARN "not calibrated" is normal before the calibration |
| Cameras, 30 Hz | Six sharp pictures, each on its right side, no dirt, no fog |
| Lidar, 10 Hz | Full circle, a person beside the car stands in the right place |
| Radars, about 18 Hz (not confirmed) | Walk around the car. The radar on your side sees you |
| IMU, 200 Hz | About 9.8 m/s² upward |
| GNSS, 20 Hz | Position. The heading points to the front of the car |
| `/rk1/time/status` | Locked. Without satellites the start waits up to 120 s, then the clock runs free |

As delivered the cameras do not follow the common trigger. Register values of the maker are missing.

## 8. Calibration check

The sensors keep their places to each other when the pod comes off. The pod itself can sit up to 0.2 degrees differently on the car (assumed play, C).

**After each fitting,** a few minutes: drive straight at about 50 km/h and compare the heading of the pod with the direction of travel. Note the difference. If it changed by more than 0.5 degrees, look at hooks, levers and T-bolts (P). The heading from the two antennas has an error of 0.64 degrees rms (scaled from another set-up), so take the mean of a straight way of a minute or more.

**Every month, after a repair, a hard knock or an opened lid:**

1. Let the pod run for an hour, its time constant (C). A warm housing bends a little.
2. Lay the lidar points over each picture. Compare edges of poles and walls at 10 m and more.

A calibrated warm pod should be right within 1.3 pixels in the wide cameras C0, C2, C3, C4 and 5 pixels in the long range cameras C1, C5 (C, one sigma). Calibrate again with targets if the error is three times larger (P).

## 9. Driving limits

| Point | Limit |
|---|---|
| Speed | 130 km/h, less if car or bars ask for it |
| Where people can step on the road | 65 km/h, with a safety driver (C) |
| Wind | The strength was calculated with gusts of 72 km/h. No driving in stronger gusts (P) |
| Levers | Both closed. With both open the pod starts to lift at 198 km/h without wind, at 126 km/h with a gust of 72 km/h, in the worst estimate at 68 km/h (C). Then only catch and sling hold it |
| Before driving off | Grips off, their threads closed. **A person looks around the car.** The pod does not see the road within 2.7 m in front, 4.7 m behind and 2.9 m beside the reference car (C) |
| Car wash, jet cleaner | Never with the pod on. No water test was done |
| Temperature | Full power from -20 to +45 °C (C). With less power up to +55 °C (target, not checked). Storage -40 to +85 °C (target) |

## 10. Switch it off, take it off, carry it

1. Switch the kit off: ignition on once, if it was not on since plugging in. Then ignition off, or close the off switch. **Wait 3 minutes.**
2. Check that it is off: the pod no longer answers to `ping 192.168.61.1`. Turning rear fans mean that it is still on. Standing fans prove nothing, they also stand in a cold pod that runs. If it still answers, log in, `sudo poweroff` and wait another minute. The pod has no lamp for this, see the open points.
3. Take the four plug screws out and screw on the grips, as in section 5. Hook in the hoist, if you use one.
4. Person A: unplug. Put the caps on both halves. Hang the plug into its clip on the rail. Unhook the sling.
5. Each on his side: open the lever and hold the pod.
6. Push the orange tab in the middle of the rear edge **down** and keep it down (C, from the CAD). Lift the rear about 6 degrees, pull the pod 22 mm back and lift it off. One hand is at the tab at this moment, so this step needs the hoist or the third person.
7. Put it straight into the **foam cradle**. The cradle carries the body. The lugs reach 39 mm below the floor and hang free. The rear toes bend after a fall of about 40 mm on the bare lugs (C).

Transport the pod only in the cradle, upright, strapped down, lidar covered. When the grips come off, close their threads with the plug screws, 5 Nm. The rails may stay on the car. Change the height label.

## 11. Care

Intervals are proposals unless a source is given.

| When | What |
|---|---|
| Before each drive | **Both** levers and catches closed, sling tight, plug locked, grips off. Lidar, windows and radars clean |
| After the first 50 km, then every month or 1,000 km | T-bolts at 4 Nm, paint marks. A rack maker asks for [every month or 1,000 km](https://www.manualslib.de/manual/1146464/Suzuki-99176-70T00.html?page=15), a maker of roof tents for [every 100 miles](https://tentbox.com/blogs/help-guides/tentbox-user-guidelines) (E) |
| After the first day, after 1,000 km, then every three months | Pull at the end of each lever, compared with the record of the car. The plastic parts creep, nobody has measured how much. If the pull has fallen by a fifth, add a shim of 0.05 mm |
| Every week in use | Wash by hand with water, mild soap and a soft cloth. Free the ten drains in the floor and the six slots in the side walls. Look at the grille and at the cable in the tailgate |
| Every month, more often with dust | Intake mesh: 8 caps and dome screws (0.5 Nm), dome up over the lidar, 2 screws (0.6 Nm), wash, dry |
| Each lift | Housing to car, section 5, step 7 |
| Every year | Sling without cuts or stiff webbing. Plastic at hooks and levers, their screws (8 Nm), contacts of the plug. Resistance of the minus wires. Rails with the gauge RK1-224, gap behind the rear lugs 0.5 ±0.1 mm. Self-test and calibration |
| Lid opened | Workshop job: new cord seal, new gel, leak test, see [manufacturing and test](manufacturing-and-test.md) |

## 12. Faults

| Message or sign | Likely cause | What to do |
|---|---|---|
| No answer, fans still | Fuse, ignition wire, off switch closed, weak battery, plug not locked. Or only the network | Look at the address of your computer first. Then switch off as in section 10, wait 3 minutes, unplug and measure at the plug as in section 4 |
| Fuse blown | Short circuit or wrong polarity | Find the cause. Never fit a larger fuse |
| Starts although the ignition is off | Normal after plugging in or after the battery was off | Ignition on once, then off |
| Runs on after ignition off | It has not seen the ignition since plugging in, or the ignition wire is open | Ignition on once, then off. If it still runs, measure S6 |
| Stops with the engine off | Normal after ignition off. Without an ignition wire also below 11.5 V | Charge the battery |
| `BATTERY_LOW`, `BATTERY_HIGH` | Battery, alternator, loose lug, ignition on with the engine off | Start the engine or switch the ignition off. Then measure at the battery under load |
| `HOST_SILENT` | The computer sends no message to RK-PWR. If it never spoke within 3 minutes after a start, the board restarts it, three times at most. If it falls silent later, the board only reports it (F). RK-NAV reports the same when the ROS node `rk_nav` does not run | Wait 10 minutes. Then log in and look at `rk1-powerd`, for RK-NAV at `rk1-ros` |
| `CARRIER_LOCKED` | The restarts failed. The computer stays off until the ignition or the off switch was off and on again (F) | Ignition off for 3 minutes, start again. If it comes back: workshop |
| `FAN_0`, `FAN_1` | A rear fan stands. Power drops to 86 W (T4000) or 100 W (T5000) | Clean the grille, replace the fan. With both fans lost the pod shuts down when the car stands |
| Rear fans stand in the cold, no fault | Normal. They start when the module passes 5 °C and stop below 0 °C. While they stand, the module gets 90 W at most (F) | None |
| `HOT`, `TOO_HOT` | Sun, dirty mesh | Shade, clean the mesh |
| `CHANNEL_TRIP` | An output for lidar, radar, camera or fan took too much current | Ignition off and on once. Then workshop |
| Self-test: lidar, a radar or a camera fails | Supply, plug, cable | Follow the text of the self-test. Dome off, look at the plug |
| `GNSS_SILENT`, `ANTENNA_MAIN`, `ANTENNA_HEADING`, `PPS_MISSING` | No open sky, antenna cable | Open sky first, then workshop |
| `PPS_NOISE` | Many extra pulses on the wire of the GNSS time pulse: loose plug or interference. The board stops listening for up to a second | Workshop: check the cable and the plug |
| Heading wrong by 180 degrees | Antenna plugs swapped | Workshop |
| Rear catch does not snap | Lugs not fully in the hooks, ice, dirt, no gap at the rear stops | Pod off, clean, try again. Then measure the gap, section 4 |
| Some water below the dome | Normal after rain. Up to 15 ml can stay there (C) | Free the drains |
| Water or fog behind a window | Leak | Workshop, leak test |
| Hum from the front edge of the dome | Loose screw, edge flutters | Slow down, check the dome screws |

All fault names are in the [protocol](../firmware/protocol/PROTOCOL.md). `/rk1/events` keeps them with their times.

## 13. Open points

For the owner:

- **Lifting.** Two persons alone are over the value of the NIOSH method. Choose the hoist, or show in a trial that two or three persons can do it.
- **T-bolts with 4 or 6 Nm.** The bar decides, see section 4. At 4 Nm the safety against sliding in a crash is only 1.1 (C).
- **Battery with the ignition on and the engine off.** Should the pod also stop at low battery then?
- **Ignition wire or off switch** as a must for each kit.
- **How often to measure.** This guide says: housing to car at each lift, polarity at the first plug on a car and after work on cable or battery.

For the design:

- The guide needs a trial with technicians on two cars, first with a dummy of the weight and size of the pod. Main question: does somebody reach the sling lug and the release tab? A longer release cord to the side would help.
- The force of the levers, the creep of the liners and the pull at the arm were not measured on samples.
- The limit of 1 MΩ from housing to car is a choice. Wet and dirty pods were not measured.
- T-bolts, sling with buckle, bow handles, clip for the free plug and off switch are not chosen. The cradle is not designed. The plug has no cavity numbers yet.
- Nothing on the outside shows that the pod is on. Nothing warns the driver of an open lever.

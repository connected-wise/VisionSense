# Installation guide for the roof pod

**Draft for prototypes. Nobody has built a pod or tried these steps.** For a trained technician. Until the tests in the [hardware audit](hardware-audit.md) under "What stays open" have passed, no kit goes into a car and the computer module stays at 100 W or less.

Marks: (C) calculated, not measured. (E) from a search excerpt or a cited page. (P) proposal of this guide without a source. (F) read in the firmware, not tried on hardware. (K) general practice from memory, without a source: the manual of the car counts.

Two rails with hooks and levers stay on the crossbars. The daily job is: pod on, two levers, sling, one cable. Preparing a car is a workshop job, done once.

## 1. Rules

- **Two persons lift the pod,** one on each side.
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
| T-slot | 20 to 24 mm, [both sizes are common](https://www.thule.com/en-gr/cargo-carrier/cargo-accessories/thule-t-track-adapter-696-6-_-696600) (E). Order T-bolts that fit the bar |
| Distance between the bars | **760 mm** from middle to middle. The play of the bolts takes about 4 mm more or less (C, from the CAD). The feet have fixed holes in the rails, so other distances do not fit today. See the open points |
| Bars above the roof | 85 mm on the reference car. Lower bars cost [view near the car](../analysis/README.md) |
| 12 V battery | The cable from plug to battery is **6.0 m long at most**. That fits a battery in or below the trunk or below the rear seats. The way to the engine bay is 6 to 7.6 m on the reference car (estimate) |
| Tailgate | The seal must close over a flat cable of 45 x 7 mm |
| Battery | 12 V, minus on the body. No kit on a 24 V or 48 V supply |

**Roof load.** Pod 16.7 kg, rails 5.2 kg, cable on the roof 0.6 kg: 22.5 kg (C). With crossbars of 8 kg (assumed) the sum is about 31 kg. The lowest driving limit of car, bars and feet counts. One rack allows [65 kg](https://digitalassets.tesla.com/tesla-contents/image/upload/model_3_roof_rack_owners_manual_en), one SUV [34 or 46 kg](https://www.autoroamer.com/posts/toyota-rav4-roof-rack-weight-capacity.html), depending on the version (E). At 34 kg only 3 kg are left.

**Height.** Total height = top of the crossbars above ground + 296 mm. The reference car comes to 2.06 m. Measure your car, add 10 mm (P) and put the number on a label in view of the driver. Some garages have only [2.13 m](https://www.portland.gov/ppd/code-policy/building-official-determinations/bod-06-01-parking-garage-headroom) (E). Great Britain asks for a [height notice](https://www.legislation.gov.uk/uksi/1986/1078/regulation/10) above 3 m, which a high van can reach (E).

## 3. Tools

- Torque wrenches 0.5 to 10 Nm, hexagon keys 2 to 5 mm, key for the M8 nuts, steel rule, calliper
- Gauge bar for the rails, 200.0 mm long, flat ends (P, no drawing yet)
- Multimeter with thin probes that do not widen the sockets of the plug
- Insulated tools for the battery
- Two stable platforms of about 40 cm, foam cradle, cable clips, paper strips, water hose
- Computer with Ethernet, USB isolator for the service console

## 4. Prepare the car once

### Rails

1. Clean the bars. Lay the rails on them, hooks to the front, the front bar and the rear bar equally far from the middle of the rails. Fit the rear tie loosely.
2. Set the inner sides of the rails to **200 ±0.3 mm**, in front with the gauge bar just ahead of the hooks, at the rear with the tie. The front has no tie, so the gauge bar stays in until step 5. Tighten the tie: screws on the rails 6 Nm, end plates 8 Nm.
3. Put the rails in the middle of the car, parallel to its long axis. One rail 1 mm ahead of the other turns the pod by 0.24 degrees (C). The tops of both rails must be level with each other.
4. The clamp feet stand metal on metal. Plastic below them creeps and the bolts get loose.
5. Tighten the eight M8 T-bolts by hand, two at each crossing. Set the pod on **without the cable**, as in section 5, and close both levers, so that the pod itself lines up the rails. Then tighten the bolts crosswise to **4 Nm**. More torque can bend the slot of a soft bar (C). Take the gauge bar out.
6. Take the pod off and set it on again. It must go in without force, and both levers must close with the same force. If not, loosen the bolts and repeat. This trial fit is a proposal (P), nobody has tried it.
7. Look at the plastic parts at hooks, rear stops, levers and tie. They insulate the pod. None may be missing or cracked.
8. Mark every bolt with paint. Pull each rail by hand in all directions. Nothing may move.

### Sling

The sling stays on the car, in a loop round the rear crossbar. Its hook goes into the lug at the rear of the pod. The way from the lug to the bar is only about 15 cm (C, from the CAD), so a sling of fixed length is far too long. Take one with a length lock, or have one made for the car, with the same strength of 20 kN. Set the length once: with the hook in the lug, pinch the webbing into a fold. The fold may be 10 mm high at most, which is 20 mm of slack.

### Cable

1. Bolt clamp A to the outer side of the right rail (3.5 Nm). It takes all pull. Leave 40 mm of slack between plug and clamp. Clamp B sits further back on the same rail.
2. Lead the cable over the roof with three flat clips, 250 mm apart, to the lower corner of the tailgate opening.
3. Lay the flat part over the edge of the roof, the battery wires side by side in the order **plus, minus, plus, minus**. Make a drip loop inside.
4. Bend radius: 90 mm fixed, 180 mm where the cable moves. Put a wear sleeve on the cable at the edge of the roof and in the tailgate (P).
5. Keep away from airbags. Their place [differs from car to car](https://support.blackboxmycar.com/en-US/installing-dash-cam-with-airbags-inside-a-pillar-220021) (E).
6. Close the tailgate on paper strips. If one pulls out easily beside the cable, choose another place. Then spray the seal with a hose. No water may get in.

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

Do these once on each car and after every work on the cable. The pod is not needed. The contact names belong to this project. The label on the cable must give the matching cavities.

| Check | How | Pass |
|---|---|---|
| Short circuit | Fuse out, minus off the battery, plug free. One probe on L1, the other on L3, L4 and the body in turn. Then the same with L2 | No connection at any of the six |
| **Polarity** | Battery connected, fuse in. Red probe on L1, black on L3. Then red on L2, black on L4 | Battery voltage, **positive**. With a minus sign take the fuse out and correct the wires |
| Ignition | Volts from S6 to L3, ignition on and off | 12 V, then 0 V |

## 5. Put the pod on

**Lift.** The pod weighs 16.7 kg. On the reference car the hands end 1.8 to 1.9 m above ground, and the pod lies 0.75 m inside the side of the car (C). The [lifting method of NIOSH](https://cdc.gov/niosh/ergonomics/about/RNLE.html) ends at a height of 1.75 m, so nobody lifts from the ground. From a 40 cm platform, with the longest reach of the method (63 cm), it gives about 6 kg per person (C). Two persons carry 8.4 kg each, and the real reach is longer than 63 cm. **So lifting by hand is over the value of the method, also with two persons.** It is meant only for the rare fitting of a prototype, with a third person who helps. For regular fitting use a hoist. This is an open decision of the owner.

The pod has no handles. Hold it below the lower edge of the left and right side, never at lidar, dome, connector or grille.

**Who does what** (P). Person A stands at the right side of the car, where the cable is. Person B stands at the left side. Each has a platform and closes the lever on his side. Person A also does the sling and the plug. The lug of the sling and the release tab lie in the middle of the rear edge, 0.90 to 0.95 m inside the side of the car (C). On the reference car nobody gets closer from behind, because the car goes on for about 2 m behind it. **Nobody has tried to reach them.** Try it first with a dummy of the same weight and size.

1. Park on level ground, out of the wind, parking brake on. Levers open. An open lever stands up and shows its orange side. The plug hangs in its clip on the rail.
2. Hooks and lugs must be clean and free of ice.
3. Together: lift the pod out of its cradle, the rear about 6 degrees higher than the front. Put the front lugs into the hooks and push forward.
4. Take the fingers off the rails. Lower the rear until the catch in the middle **snaps**. Pull up at the rear: it must hold.
5. Each on his side: close the lever until its catch **snaps**. No orange side may be visible.
6. Person A: hook the sling into the lug at the rear of the pod. Pinch the webbing: a fold of 10 mm at most, which is **20 mm of slack**. With more slack the pull in a failure is higher than the lug can take (C).
7. **Stop: measure housing to car.** The cable is still unplugged. Ohms from the shell of the pod connector to bare metal of the body and to a crossbar. Pass: no connection, 1 MΩ or more when dry (P). If the value is low, do not plug in. Look for metal dirt, a missing plastic part or conductive rubber.
8. Person A: take the caps off, look for water and bent contacts, plug in and turn until it locks, without a pause. The pod starts now.
9. Switch the ignition on once. Only from then on does the pod follow the ignition (F).

Step 7 belongs to **each** fitting of the pod, because dirt on the rails can bridge the insulation. With the cable plugged in the meter always shows a connection, because housing and body are both battery minus. The rule is a proposal, the owner decides.

If a lever closes without clear force or does not reach its catch, do not drive. The shims below its contact need work.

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
| Levers | Both closed. With both open the pod starts to lift at 117 km/h in a gust, in the worst estimate at 62 km/h (C). Then only catch and sling hold it |
| Before driving off | **A person looks around the car.** The pod does not see the road within 2.7 m in front, 4.7 m behind and 2.9 m beside the reference car (C) |
| Car wash, jet cleaner | Never with the pod on. No water test was done |
| Temperature | Full power from -20 to +45 °C, reduced up to +55 °C (C). Storage -40 to +85 °C (target) |

## 10. Switch it off, take it off, carry it

1. Switch the kit off: ignition on once, if it was not on since plugging in. Then ignition off, or close the off switch. **Wait 3 minutes.**
2. Check that it is off: the pod no longer answers to `ping 192.168.61.1`. Turning rear fans mean that it is still on. Standing fans prove nothing, they also stand in a cold pod that runs. If it still answers, log in, `sudo poweroff` and wait another minute. The pod has no lamp for this, see the open points.
3. Person A: unplug. Put the caps on both halves. Hang the plug into its clip on the rail. Unhook the sling.
4. Each on his side: open the lever and hold the pod.
5. Push the orange tab in the middle of the rear edge **down** and keep it down (C, from the CAD). Lift the rear about 6 degrees, pull the pod 22 mm back and lift it off. One hand is at the tab at this moment, so a third person helps here until a trial has shown a better way.
6. Put it straight into the **foam cradle**. The cradle carries the body. The lugs reach 39 mm below the floor and hang free. They bend after a fall of about 30 mm (C).

Transport the pod only in the cradle, upright, strapped down, lidar covered. The rails may stay on the car. Change the height label.

## 11. Care

Intervals are proposals unless a source is given.

| When | What |
|---|---|
| Before each drive | **Both** levers and catches closed, slack of the sling, plug locked. Lidar, windows and radars clean |
| After the first 50 km, then every month or 1,000 km | T-bolts at 4 Nm, paint marks. A rack maker asks for [every month or 1,000 km](https://www.manualslib.de/manual/1146464/Suzuki-99176-70T00.html?page=15), a maker of roof tents for [every 100 miles](https://tentbox.com/blogs/help-guides/tentbox-user-guidelines) (E) |
| Every week in use | Wash by hand with water, mild soap and a soft cloth. Free the drains in the floor. Look at the grille and at the cable in the tailgate |
| Every month, more often with dust | Intake mesh: 8 caps and dome screws (0.5 Nm), dome up over the lidar, 2 screws (0.6 Nm), wash, dry |
| Each fitting of the pod | Housing to car as in section 5, step 7 |
| Every year | Sling without cuts or stiff webbing. Plastic at hooks and levers, their screws (8 Nm), contacts of the plug. Distance and height of the rails with the gauge bar. Self-test and calibration |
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
| `HOST_SILENT` | The computer sends no message to RK-PWR. If it never spoke within 3 minutes after a start, the board restarts it, three times at most. If it falls silent later, the board only reports it (F) | Wait 10 minutes. Then log in and look at `rk1-powerd` |
| `CARRIER_LOCKED` | The restarts failed. The computer stays off until the ignition or the off switch was off and on again (F) | Ignition off for 3 minutes, start again. If it comes back: workshop |
| `FAN_0`, `FAN_1` | A rear fan stands. Power drops to 86 W (T4000) or 100 W (T5000) | Clean the grille, replace the fan. With both fans lost the pod shuts down when the car stands |
| Rear fans stand in the cold, no fault | Normal. Today the firmware starts them above 5 °C at the module and stops them below 0 °C. The [cooling design](../mechanical/pod/cooling.md) asks for another rule, see the open points | None |
| `HOT`, `TOO_HOT` | Sun, dirty mesh | Shade, clean the mesh |
| `CHANNEL_TRIP` | An output for lidar, radar, camera or fan took too much current | Ignition off and on once. Then workshop |
| Self-test: lidar, a radar or a camera fails | Supply, plug, cable | Follow the text of the self-test. Dome off, look at the plug |
| `GNSS_SILENT`, `ANTENNA_MAIN`, `ANTENNA_HEADING`, `PPS_MISSING` | No open sky, antenna cable | Open sky first, then workshop |
| `PPS_NOISE` | Many extra pulses on the wire of the GNSS time pulse: loose plug or interference. The board stops listening for up to a second | Workshop: check the cable and the plug |
| Heading wrong by 180 degrees | Antenna plugs swapped | Workshop |
| Rear catch does not snap | Lugs not fully in the hooks, ice, dirt | Pod off, clean, try again |
| Water or fog behind a window | Leak | Workshop, leak test |
| Hum from the front edge of the dome | Loose screw, edge flutters | Slow down, check the dome screws |

All fault names are in the [protocol](../firmware/protocol/PROTOCOL.md). `/rk1/events` keeps them with their times.

## 13. Open points

For the owner:

- **Rails for other bar distances.** They fit 760 mm only. The first plan was 600 to 940 mm. This needs more holes for the feet, a new place for the cable clamps and a check of the rail ends.
- **Lifting.** Two persons are over the value of the NIOSH method. Choose a hoist, handles, a loading aid or a lighter pod.
- **Battery with the ignition on and the engine off.** Should the pod also stop at low battery then?
- **Ignition wire or off switch** as a must for each kit.
- **How often to measure housing to car.** This guide says at each fitting.

For the design:

- The guide needs a trial with two technicians on two cars, first with a dummy of the weight and size of the pod. Main question: does somebody reach the sling lug and the release tab? A longer release cord to the side and handles would help.
- No tolerance is given for the distance and the height of the rails at the pod. The gauge bar has no drawing.
- The limit of 1 MΩ from housing to car is a choice. Wet and dirty pods were not measured.
- Sling with length lock, T-bolts, clip for the free plug, cradle and off switch are not chosen. The plug has no cavity numbers yet.
- Nothing on the outside shows that the pod is on. Nothing warns the driver of an open lever.
- Start of the rear fans in the cold: firmware and cooling design have different rules.

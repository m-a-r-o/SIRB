# swarmctl

Ground control for swarms of ArduPilot quadcopters. It's a standalone replacement for Mission Planner's swarm screen, built so you can add your own mission types.

It's a Python core engine with a browser UI. It connects to many drones over SiK radios, Wi-Fi bridges (such as the ESP32 DroneBridge) or the simulator, and shows them on one map. You plan work by area: swarmctl splits an area between the drones, or you plan a single drone by hand. It then uploads and verifies each drone's mission, launches them in sequence, and supervises them with Pause/Resume, RTL, Land and Kill.

> **Status: prototype.** Tested against fake drones and real ArduCopter 4.6.3 firmware in SITL. Not yet flown on hardware. Fly it in SITL first, keep an RC transmitter in hand for every drone, and follow your local rules for multi-drone operations.

## Running it

**Executable:** run `swarmctl` (`swarmctl.exe` on Windows). It opens in its own window (Edge or Chrome app mode, or your default browser) at http://127.0.0.1:8080. Settings, plans and simulator files are kept in the `swarmctl` folder in your home directory (change it with `--data`).

**From source:**
```bash
pip install -e .
swarmctl
```

## Simulating from inside the program

Open the **Simulate** tab. Nothing needs to be started by hand.

| Setting | What it does |
|---|---|
| Engine: **Fast** | Built-in simulated drones. Starts instantly and handles 100+ drones. Flight is simplified (no wind or GPS noise). |
| Engine: **ArduPilot SITL** | Starts one real ArduCopter autopilot per drone (up to 30). Slower to start (about 15–60 s), but it's the real firmware. |
| Drones | How many to start. |
| Swarms | Splits them into that many groups ("Swarm 1", "Swarm 2", …). Each group can be paused, planned and commanded on its own using *Command target*. |
| Sim speed | How fast simulated time runs (0.5–10×). You can change it while running. |
| Two links | Puts each drone on two links, like SiK + Wi-Fi. |
| Launch spots | **Row** or **Grid** with a spacing and direction, or **Click each spot** to put every drone where it will stand in the field. **Place on map** sets them by clicking; numbered markers show where each drone will appear before you start, and can be dragged. The simulated drones start exactly there. |

**Stop** ends the run and removes its drones; plans you made stay and need writing again. **Reset** clears everything simulated: drones, including any left from an earlier run, with their plans, groups and formations. Real drones and their plans stay. Every ArduPilot SITL start begins with blank autopilot memory, so parameters, missions and fences from an earlier run never carry over. Plans made before version 0.3.1 aren't marked as simulated: delete those in **Plans**. If SIRB was closed without **Quit**, the next launch ends the autopilots it left running.

**Mission flying speed** is not a simulator setting. It belongs to each plan (**New plan → Flight → Speed**, m/s) and is sent to the drones as part of their mission, both in simulation and for real.

**Where SITL comes from:** swarmctl looks for an ArduCopter SITL binary in the path you give in the Simulate tab, in `~/swarmctl/sitl_bin`, in `~/ardupilot/build/sitl/bin/arducopter`, and in the SITL folder that Mission Planner downloads on Windows (`Documents/Mission Planner/sitl`). On Linux the tab also offers a one-click download from firmware.ardupilot.org. To build it yourself on Linux, macOS or WSL2:
```bash
git clone --recursive https://github.com/ArduPilot/ardupilot
cd ardupilot && Tools/environment_install/install-prereqs-ubuntu.sh -y && . ~/.profile
./waf configure --board sitl && ./waf copter
```

Command-line shortcut for the fast simulator: `swarmctl --sim 5 --sim-dual --sim-groups 2 --sim-speedup 3`. If another program holds UDP 14550, the simulator switches to a free port by itself.

## Planning and flying

**New plan** opens on four buttons. Pick one and only its own steps appear. **Back** returns to the buttons and keeps your work.

| | |
|---|---|
| **Divided grid** | One area, split between the drones. |
| **Cross grid** | The same area flown twice, at right angles. Two or more drones fly both directions at the same time. |
| **Waypoints** | The leader flies a route and the swarm follows in formation. |
| **Single drone** | One drone photographs its own area. |

Mission types from your own plugins are under **More**.

**Drawing.** Click **Draw area**, then click the corners. Close the shape by clicking the first corner, pressing **Finish** or pressing Enter. Drag a corner to move it, drag the small round handle on an edge to add one, and double-click a corner to delete it. **Add no-fly zone** works the same way. A half-drawn shape is kept, and the whole draft survives a restart.

**Drones.** Tick drones in the list, or press **Use checked** to take the ones ticked in the Fleet list. Ticking drones in the Fleet list on its own never changes the plan.

### Grids

* **Camera.** Choose a preset or **Custom** (sensor size, image size, focal length, fastest photo interval), mounted landscape or portrait. Height and ground detail (cm/px) follow each other. Front overlap starts at 80% and side overlap at 70%.
* **Flight.** Speed, grid angle, and photos by distance or time. *Advanced* has the margin, gimbal angle, line spacing by hand, and battery flight time.
* The bar at the bottom shows line spacing, photo spacing, photo count, area, flight time and batteries. If the speed is too high for the camera it says so and offers the highest speed that works. It never lowers the overlap by itself.
* Photos start at the beginning of each survey line and stop at its end, so there are none on turns or on the way home.

With the camera pointing down, mounted landscape: width covered = height × sensor width ÷ focal length, length covered = height × sensor height ÷ focal length, line spacing = width × (1 − side overlap), photo spacing = length × (1 − front overlap), top speed = photo spacing ÷ fastest photo interval. Portrait swaps width and length.

### Cross grid, both directions at once

With two or more drones, **Flight → Directions** starts on **Together, timed**. Drones work in pairs over the same ground: one flies the lines, the other the crossing lines. With an odd number, the last drone flies both directions of a smaller part. **One after the other** makes every drone fly both directions of its own strip instead.

* **Planned in time.** SIRB works out where every drone is at each moment and chooses the corners to start from and a speed for each line, so two drones reach a crossing at different moments. The speeds are part of the uploaded mission and are never above the speed you set. **Closest pass** shows how near any two drones are planned to come at the same height (about 18 m at 5 m/s and 25 m at 8 m/s in most areas).
* **Started together.** Each drone waits above its first line until all are there. If the start never comes, it flies home by itself after 15 minutes.
* **Kept in step.** Wind and turns push real flights off the plan. If the drone that goes first at a crossing is late, SIRB slows the other one early, and stops it 8 m short if it must wait. It stays in AUTO and photos keep their spacing. The plan card says who gives way to whom.
* **When something goes wrong.** A paused drone, or one the pilot has taken over, is waited for or kept clear of. If a drone's link is lost, SIRB assumes it carries on as planned and keeps the others clear of that. If the laptop itself stops, only the timing in the missions is left, and nothing corrects for wind.
* A speed command, a repeat or an extra place to fly to would upset the timing. With one of those SIRB says so and each drone flies both directions.

Tested in ArduPilot SITL (ArduCopter 4.6.3), not on real drones. Many drones on a small area can take longer this way, because all of them wait for the last one to arrive.

### Waypoints

Click the map to add points; drag to move, drag a mid-point to insert. Each point has a height, speed, wait time and actions. Then choose the leader, the followers and the shape.

The swarm takes off, forms up, and the leader flies the route in AUTO while the followers hold formation in GUIDED. At the end the leader holds, and everyone lands one at a time at their own launch spot. If the leader is lost or a pilot takes it over, the followers hold where they are and **Land the swarm** brings home the drones still under SIRB's control.

**Photos: Leader only or Whole swarm.** Followers don't run the leader's mission, so SIRB sends them each camera and gimbal command as the leader reaches it. *Look at a point*, servos and relays act on the leader only. If the laptop closes in mid-route, the leader finishes and holds, and the followers hover.

### Commands

Common commands are buttons: photo, photos by distance or time, stop photos, video, gimbal, turn, look at a point, wait, speed, servo and relay. **More…** searches the other mission commands ArduCopter supports, and has a custom command with raw values. Numbers and parameters come from ArduPilot's documentation for Copter 4.6.

After writing, SIRB reads each mission back and compares every value and frame. Before launch it checks that each drone's camera is set up in ArduPilot (`CAM1_TYPE`, a servo or relay output, a mount for gimbal commands) and says what is missing.

### Take-off, landing and launch

* Take-off: **Wait until clear** (default: each drone takes off once the one before is a set distance from its launch spot), **Fixed gap** (one every N seconds) or **Waves** (N together, then a pause).
* Landing: **One at a time** (default: drones hold at their transit height and land in arrival order), **Lowest battery first** (same queue, emptiest first) or **As they finish**. A drone held in the queue lands on its own after a timeout if the laptop link is lost.

The map preview redraws as you edit: solid lines are survey lanes with arrows, **S** marks where each drone starts surveying, dashed lines are the flights to and from the area. Use **Save draft** for a local copy under **Plans** even without connected drones. After assigning drones with a home or current position, use **Save plan** for server planning and separation checks. Choose **Write mission** and confirm the recipients. Each drone's row on the plan card shows its own step (sending mission 34/80, checking, ✓ verified, or ✗ failed with the reason). A failed drone gets **Retry**, which re-sends only that drone; **Leave out failed** takes failed drones out of the plan so the rest can launch (their cells are not flown). Launch stays disabled until every drone is verified. Plans are grouped as *Running*, *Ready to launch*, *Saved* and *Completed*. On the map, a dotted line from each drone points to the waypoint it is flying to now.

Before saving, the separation check flies every planned path in time, using the take-off and landing order, and flags any two drones that come within 10 m sideways and 4 m vertically. It takes about 2 ms for 5 drones, 13 ms for 24 and 160 ms for 100.

**Pause** (or the spacebar) puts every drone in scope into LOITER. **Resume…** shows which drones are ready and returns them to their previous mode.

Survey speed defaults to 5 m/s; 2–5 m/s holds the lanes best. Tested with real ArduCopter 4.6.3 (SITL) at 5 m/s, drones stayed within 0.2 m of the lane and within 1 m of the planned path everywhere, corners included.

### Moving one drone (drag on the map)

Select a drone in the fleet list or on the map. If it is flying and holding (LOITER, GUIDED, BRAKE or POSHOLD), it glows and can be **dragged on the map**. Drop it and a box asks you to confirm, with the distance and an altitude you can change. On **Move**, the drone flies there in GUIDED, then goes back to the mode it was in (LOITER stays LOITER). Cancel puts the marker back. **Move…** in the drone panel does the same thing by clicking the map, which works on touch screens.

**Geofences are the drone's own.** swarmctl doesn't write a geofence or change any `FENCE_*` parameter: set the fence you want on each drone in Mission Planner. The plan area does not fence a drone in, so a paused drone can be dragged outside it. The failsafe check in each drone's panel shows its fence settings. **If a drone hits its own fence** (as on real ArduCopter, checked in SITL 4.6.3): it takes its `FENCE_ACTION` (usually RTL) once and leaves its plan. You can take it over at once. Pick a mode in its panel, or drag it, including straight out of RTL. ArduPilot then starts a "manual recovery" and obeys you, even while the drone is still outside. The fence only acts again on a new breach. ArduPilot ignores guided targets outside its fence, so drop a drag target inside it.

A drone flying a mission has to be paused first. Followers in a formation can't be dragged (move the leader). Moves are limited to 2 km, and switching modes on the RC cancels the move.

*One drone* mode plans a single drone with its own area, mission type and settings. Plans are layers: they stay on the map side by side, so different drones can do different jobs. Areas more than 10 km from a drone's home are refused.

## Big fleets

Once there are more than 6 drones, the Fleet list gets a search box (name, ID or group; Enter selects the first match), filters (*Problems*, *Flying*, *Paused*, *On ground*, a group) and a one-line summary: drones, linked, flying, paused, problems, average and lowest battery. With 13 or more drones, drones that overlap on the map when zoomed out merge into a numbered bubble, ringed red if one has a problem; click it to zoom in. Zoomed in close, they never merge.

## Tips

Hover over a control for a short explanation. Untick **Tips** at the bottom right to turn them off (remembered).

## Light and dark theme

The **Light/Dark** button in the top bar switches themes (the first start follows your system setting). The light theme uses three interface colours (grey ink, white panels, one blue accent) plus red for danger only, in the style of ArcGIS and Pix4D. Drones and their cells keep their own colours in both themes.

## Installing (Windows, macOS, Linux)

Download the zip for your system from the repository's **Releases** page, unzip it, and run `swarmctl.exe` (Windows) or `swarmctl` inside the `swarmctl` folder. Keep the `_internal` folder next to it. The version is shown next to the name in the top bar and by `swarmctl --version`.

**Microsoft Defender or SmartScreen.** The program isn't code-signed yet, so Windows may warn about it or quarantine it. That is a false alarm common to packaged Python programs. SmartScreen: **More info → Run anyway**. Defender: **Windows Security → Virus & threat protection → Protection history**, pick the entry, **Allow on device**. To avoid it for good, unzip into a folder you've added under **Manage settings → Exclusions**.

## Releasing a version

Work on `main` as usual: every push runs the tests and builds all three systems, and a work-in-progress build can be downloaded from that run's Artifacts (kept 14 days). When a version is ready:

1. Set `version` in `pyproject.toml`, for example `0.2.0`, and commit.
2. Tag and push the tag:
   ```bash
   git tag v0.2.0
   ```
   ```bash
   git push origin v0.2.0
   ```
   Or, on GitHub: **Releases → Draft a new release → Choose a tag**, type `v0.2.0`, pick **Create new tag on publish**, target `main`, and **Publish release**.
3. GitHub builds and tests Windows, macOS and Linux, then publishes **Release v0.2.0** with one zip per system and notes listing the changes since the last release. The build refuses a tag that doesn't match `pyproject.toml`.

## Building the executable yourself

```bash
pip install pyinstaller
```
```bash
pyinstaller packaging/swarmctl.spec
```
The result is the folder `dist/swarmctl/` (about 110 MB, with `swarmctl.exe` on Windows). It is a folder rather than a single self-unpacking file because it starts faster and antivirus programs flag it far less often. PyInstaller only builds for the system it runs on.

## Connecting real drones

Click **Connections…** in the top bar (or the link health strip under it). Connections are saved and reopened every time swarmctl starts.

* **Connect all.** swarmctl listens on every USB serial port for a few seconds (57600, then 115200 baud), finds which drone answers on each, and connects them all, lowest system ID first. You never need to know which COM port is which drone. **Scan ports** shows what is behind each port without connecting; tick ports and **Connect checked** to pick some.
* **Radios connect themselves when plugged in** (on by default). Only ports that look like a telemetry radio (FTDI, CP210x, …) or a flight controller are touched; opening another USB serial device could reset it.
* **Wi-Fi bridges find themselves** (on by default). Every 3 s swarmctl broadcasts one small GCS heartbeat on UDP 14550. A DroneBridge ESP32 in Wi-Fi client mode adds whoever sends it a packet on port 14550 as a receiver, so every bridge on the same network starts sending its drone's telemetry here with no per-bridge setup. **Add by IP** is for a bridge the broadcast can't reach (another subnet, or a router that blocks broadcasts).
* A drone heard on more than one link shows a chip for each. Commands go out on the healthiest link (lowest loss over the last 10 s); emergency commands (Pause, RTL, Land, Kill) go out on all of them.
* Only one program can listen on UDP 14550. **Close Mission Planner or QGroundControl first.** On Windows, allow swarmctl through the firewall when asked, or Wi-Fi drones won't get through.
* **Add a connection by hand** (at the bottom of the page) still offers a single serial port, a UDP port, or TCP to a bridge's server (DroneBridge: port 5760).

Command line, for a session only: `swarmctl --serial COM5 --serial COM6:57600 --tcp 192.168.2.1:5760 --udp 14551`.

### Link health

The strip under the top bar shows every link: drones on it, packets a second, packets lost in the last 10 s, and the radio's own signal report (RADIO_STATUS). SiK radios report signal and noise, so swarmctl shows the **fade margin** (signal above noise): under 10 dB is amber, under 5 dB red. A DroneBridge reports Wi-Fi signal in dBm: under −75 dBm amber, under −85 dBm red. Over 5 % loss is amber, over 20 % red. Each drone's link chips in the Fleet list show the same for that drone.

### How a DroneBridge fits in

```
flight controller ──UART (MAVLink 2)──> ESP32-C5 DroneBridge ──Wi-Fi──> router ──> laptop: swarmctl, UDP 14550
                                         (client mode)                            one port for every bridge
```

Set each bridge to **Wi-Fi client mode** on your field router, its serial protocol to **MAVLink**, and the flight controller's port to `SERIALx_PROTOCOL = 2` at the bridge's baud rate. swarmctl does the rest. The bridges also send a RADIO_STATUS with their Wi-Fi signal, which the health strip shows. Standard Wi-Fi reaches about 150 m; for range, DroneBridge's ESP-NOW long-range mode with one ground ESP32 plugged into the laptop by USB shows up as one serial port carrying many drones.

### Drone setup checklist

| Where | Setting |
|---|---|
| Each flight controller | `SYSID_THISMAV` unique: 1, 2, 3… |
| SiK port on the FC | `SERIALx_PROTOCOL = 2`, `SERIALx_BAUD = 57` |
| ESP32 port on the FC | `SERIALy_PROTOCOL = 2`, baud matching the bridge |
| Each SiK pair | a unique `NETID` for each pair, matching on both ends; `AIR_SPEED = 64`; `MAVLINK = 1` |
| Each DroneBridge | client mode, same router as the laptop, UDP to the laptop on 14550 |

On connect, swarmctl asks each drone for exactly the telemetry it needs (position 4 Hz, status, GPS, speed, mission progress) and turns off chatty streams. This keeps each drone at about 1 KB/s, well inside a SiK radio's budget.

**Parameters swarmctl changes when you upload a plan:** only `RTL_ALT`, set to the drone's own transit altitude, so drones return at separate heights. Fence and failsafe parameters are never changed; swarmctl reads them and flags risky ones (drone panel → Failsafe settings).

## Flying a swarm by hand (Swarm tab)

The **Swarm** tab is a list of seven steps in the order you fly them: connect drones, choose who flies, choose the shape, take off, check and start, fly together, land. One step is open at a time. A tick marks a finished step, and each closed step shows what was chosen. Hover over a step that can't be opened yet to see which step comes first.

The first visit shows a short introduction. **Getting started**, under **More**, reopens it. **Try 3 simulated drones** opens a separate, fixed square exercise with no flight links. The exercise supports a V and a line. The **Simulate** tab creates an editable simulated fleet in the main workspace.

**Fleet > Command station** shares its recipient list with **Command target** in the top bar. Click a row or marker to control one drone. Tick boxes to target checked drones or choose a saved group or the whole fleet. Check the names before confirming. Swarm keeps its own member list. [See the operator guide and simulation checks](docs/COMMAND-STATION.md).

* **Take off** requests GUIDED, arm and climb after confirmation. Attempts start one second apart. Watch each altitude. A reported climb does not mean the requested height has been reached.
* **Move** lets you pick a destination. **More commands** contains Fly here, Set mode, Resume and ground Disarm.
* **Pause**, **RTL** and **Land** use the same recipients as the top bar. **Kill Motors** is a separate emergency force-disarm action.

### Formations (leader-follower)

**Fast simulator waypoint routes** — Start three Fast drones in Simulate. In step 3 of Swarm, under **Leader's route**, choose **Add square** for a 30 m square or **Draw route** to click points in order. Drag markers to adjust, undo the last point or clear the route. **Close loop** adds one return leg to point 1. Finish with **Done drawing** or Esc. Choose a formation and review the route. The distance counts the drawn path, excluding travel to point 1.

Take off, check and start in steps 4 and 5. The Fast leader starts when the followers have formed up. Step 6 highlights the current point. After the last leg the group holds formation until you stop it. Routes use the ground-driven behavior with north-fixed offsets and the leader's current altitude. Use 2–100 points within 2 km of the simulated leader, at least 3 for a loop. Drafts last until reload or simulator shutdown. There is no SITL or hardware upload for this feature.

1. **Connect drones** or **Open simulator**. The connected drones are listed below the buttons. A formation needs two or more.
2. **Choose who flies** picks up the current command target. Choose participants and a leader. Changing leaders keeps the same members.
3. **Choose the shape** previews a preset or a custom layout. Drag the followers in the top view to adjust it. **Vertical separation** stacks the followers one above the other, and the side view shows each one's height above or below the leader. Behavior settings are under **Advanced settings**.
4. **Take off** shows which members are airborne and takes off those still on the ground, after you confirm their names. It uses the formation's members, not the command target. **Open Fleet commands** is there for taking off only some of them.
5. **Check and start** lists the exact roles. **Check formation** checks links, position, availability and planned spacing. Followers must already be airborne. Check sends no movement commands and does not verify routes. **Review and start** asks once more before anything moves.
6. **Fly together** shows follower status and distance from the planned position. **Fly leader here…** targets just the current leader. The shape buttons change a ground-driven formation in flight (see [Changing shape](#changing-shape-in-flight)). **Stop formation** ends coordination without landing the drones.
7. **Land** returns the formation's airborne members to launch or lands them where they are, after you confirm. Stop the formation first. The top bar's Pause, RTL and Land work at any time. **End simulation** removes the simulated fleet.

| | Formation (ground-driven) | Follow (onboard FOLLOW mode) |
|---|---|---|
| Who steers the followers | swarmctl, 10 times a second (Mission Planner's method) | each follower's autopilot (ArduCopter FOLLOW mode) |
| Follower mode | GUIDED | FOLLOW, with `FOLL_*` parameters written by swarmctl |
| Needs | the laptop and links up | the laptop relaying the leader's position (with one radio per drone, followers can't hear the leader directly) |
| Tested in SITL | holds within 2 m at 5 m/s cruise | within 2 m at cruise, settles within 1 m |

#### Flying into position

After **Start formation**, a **Formation (ground-driven)** does not send the followers straight to their places, because they may be lined up in another order than on the screen.

* Everyone holds until steady. Then each path is planned from where the drone really is, and all of them fly slowly and arrive together. Each drone goes to the place you gave it.
* The plan keeps every pair 2 m or more apart, including the leader and other drones nearby. If paths cross, drones separate by height, cross, then go to their final heights. If there is no safe plan, the formation does not start and the drones in conflict are named.
* **Check and start** draws the paths on the map and shows the closest pass.
* A pair heading below 2 m stops everyone, as in a shape change below. So does a stale position, a lost link, Pause or a pilot taking over. **Continue** plans again from where the drones are. A resumed drone rejoins the same way.
* Take off at least 6 m apart. Closer than about 3 m, GPS error alone can stop the move several times.

**Formation (onboard FOLLOW)** has none of this: ArduPilot flies each drone straight to its place.

#### Changing shape in flight

A running **Formation (ground-driven)** shows a button for each shape: V, line, staggered line, column, echelon right and left, diamond, grid and circle. Hover to see each drone's path on the map. One click starts the change; the leader keeps flying.

* Followers get the slots with the lowest total squared distance, then move together in straight lines relative to the leader. Each drone keeps its own height offset. Final slots stay at least 3 m apart.
* Every pair is checked first, from actual positions, including the leader and other drones nearby. The plan keeps 2 m or more. If flat paths can't, drones separate by height, reshape, then return to their heights. If nothing works, the change is refused and the drones in conflict are named.
* In flight, distances are predicted 2 s ahead on every tick. A pair heading below 2 m freezes the change: followers keep their places around the leader and back away from anything too close. So does a stale position, a lost link, Pause or a pilot taking over. Pick a shape again to continue. No setting goes below 1 m.
* **Don't change shape near a sharp leader turn.** The freeze can come too late: see [Not done yet](#not-done-yet).
* Right after a sharp turn the followers settle first. While changing, the group turns no faster than its outermost drone can follow.

What swarmctl adds over Mission Planner's formation:
* **Speed caps.** Formations hold together best at 2–5 m/s. The leader is capped at 5 m/s by default (`LOIT_SPEED` and `WPNAV_SPEED`). Followers' `WPNAV_SPEED` is set a few m/s higher, so they can always catch up. The original values are saved to disk and restored when the formation stops, or when the drone next connects if swarmctl was closed mid-flight.
* **Slot correction.** ArduCopter on its own trails a moving GUIDED target by about 1.5 s (15 m at 10 m/s in SITL). swarmctl adds a velocity correction for each follower's slot error, which brings steady-state error under 1 m.
* **Timing.** The leader's position is predicted forward by its age, so radio delay doesn't stretch the formation. Yaw goes in the same packet as the position, instead of a separate yaw command 10 times a second.
* **Turning.** Slots can turn with the leader's heading (Mission Planner), its direction of travel, or stay fixed to north, so a leader yawing on the spot no longer swings the whole formation round.
* **Checks and limits.** Slots closer than 3 m are refused, and followers never go below a minimum altitude.
* **Losing the leader.** If the leader's position is lost, followers hold; after 10 s the formation stops and they go to LOITER. If the leader lands, the formation stops and followers hold.
* **Pilot takeover.** If a pilot takes a follower over with its RC mode switch, that drone is dropped and the rest carry on.

### First real flight checklist

1. Try the exact formation in the **Simulate** tab with ArduPilot SITL first.
2. Every drone has a unique `SYSID_THISMAV`, a working RC transmitter and a pilot, and `FLTMODE` switches that include LOITER. A mode switch on the RC always wins and takes that drone out of the swarm.
3. Start with 2 drones, 10 m spacing, 1–2 m vertical separation between followers, and the leader at 2–3 m/s.
4. Check every drone shows a live link chip and "sats" ≥ 10 before take-off.
5. Know where Pause (spacebar), RTL and Land are before arming.

## Safety model

* **Pause** stops plans from advancing and puts drones in LOITER (or BRAKE without a good GPS fix). It remembers each drone's mode. Drones that haven't taken off yet are held on the ground.
* **Resume** first checks each drone: link, GPS, battery ≥ 30 %, still holding. It resumes only the drones that pass and puts them back in their previous mode. ArduCopter continues the same mission item.
* **Pilot or failsafe wins.** If a drone's mode changes and swarmctl didn't command it (RC switch, battery or fence failsafe), the drone is *excluded* from its plan. swarmctl never commands it again on its own.
* **No-fly zones are kept out of the planned paths.** They are not written to the drones as fences: each drone's own fence settings apply.
* Every mode change is confirmed from the drone's heartbeat, not only from the command acknowledgement.
* Pause, Resume, RTL and Land work on one drone, a group, the selected drones or the whole fleet (the *Command target* menu).

## Layout

```
swarmctl/
  core.py        links + vehicle state store + MAVLink commands and mission protocol
  links.py       UDP and serial link drivers (one link may carry many drones)
  vehicle.py     per-drone state
  safety.py      Pause/Resume, RTL, Land, Kill, pilot-override detection
  flight.py      take off, set mode, disarm, fly here for any group
  behaviors/     live swarm control: formation.py (ground-driven), follow.py (onboard FOLLOW), shapes.py (slots)
  separation.py  collision checks for forming up and changing shape: plain geometry, no MAVLink or UI
  connections.py saved SiK / UDP / TCP connections, serial port listing
  planner.py     area splitting, lawnmower lanes, no-fly routing, fences, separation check
  camera.py      camera presets and overlap maths
  commands.py    every ArduCopter mission command: fields, limits, how it is stored
  survey.py      photo survey lines, extra commands, photo counts
  photos.py      records photos, stops and restarts them on Pause/Resume, camera set-up check
  route.py       waypoint flights: form up, lead, follow, land
  tasks.py       plan layers, upload + read-back, staggered launch, progress tracking
  missions/      mission-type plugins (photo_grid.py, waypoints.py, grid_survey.py)
  server.py      web server + WebSocket API (the UI uses only this API)
  simulator.py   lightweight fake ArduCopter fleet (runs 100+ drones)
  sim_manager.py starts/stops the fast sim or ArduPilot SITL from the UI
  sim_process.py ends autopilots left running by a SIRB that was closed abruptly
  sitl/          default SITL copter parameters (from ArduPilot, GPLv3)
  web/           the UI (Leaflet is bundled, so it works without internet)
packaging/        PyInstaller build file
tools/
  sitl_fleet.py  start N real ArduCopter SITL instances
  scale_test.py  100-drone load test
tests/           planner, end-to-end (fake fleet) and SITL tests
```

## Writing a mission type

Drop a file in `swarmctl/missions/` (or in a folder you pass with `--plugins`):

```python
from swarmctl.missions import MissionType, Param, items as mi

class Perimeter(MissionType):
    name = "Perimeter patrol"
    altitude = Param(float, 30.0, unit="m")
    speed = Param(float, 6.0, unit="m/s")

    def plan(self, cell, drone, ctx):
        # cell: this drone's share of the area; drone: sysid, home, transit_alt, profile
        # ctx: lawnmower(), route() around no-fly zones, coordinate helpers
        yield mi.takeoff(drone.transit_alt)
        yield mi.speed(self.speed)
        ...
        yield mi.land(drone.home)
```

The UI builds the settings form from the `Param`s. The framework handles splitting, routing, fences, upload, verification, progress and Pause/Resume. Your mission type appears in **New plan** under **More**. Set `hidden = True` to keep it out of that list, or write `plan_layer()` instead of `plan()` to lay out the whole swarm yourself.

## Writing a behavior

Behaviors are live, closed-loop swarm control, the counterpart of mission types. Put a `.py` file in `~/swarmctl/plugins/` and restart. It appears in the Swarm tab with a form built from its `Param`s:

```python
from swarmctl.behaviors import Behavior, Param

class Orbit(Behavior):
    name = "Orbit the leader"
    radius = Param(float, 15, unit="m", min=5)
    period = Param(float, 60, unit="s", min=10)
    uses_offsets = False                   # no formation editor for this one

    def tick(self, swarm, dt):             # called 10 times a second
        L = swarm.leader_now()             # leader position, predicted to now
        for i, f in enumerate(swarm.followers):
            ang = 360 * (swarm.time / self.period + i / len(swarm.followers))
            lat, lon = swarm.offset(L.lat, L.lon, bearing=ang, distance=self.radius)
            swarm.goto(f, lat, lon, L.alt)
```

The engine handles readiness checks, switching followers to GUIDED, Pause/Resume (paused followers drop out of `swarm.followers` and `swarm.time` stops), dropping a drone the pilot takes over, holding when the leader is lost, stopping when it lands, and speed caps. A behavior can also override `setup`, `teardown`, `on_pause`, `on_resume` and `on_follower_dropped`. `swarm.slot()`, `swarm.distance()`, `swarm.bearing()`, `swarm.hold()` and `swarm.log()` are there to help. Leaving the leader out (`uses_leader = False`) is how drone-show style behaviors will work later.

## Tests

```bash
pip install -e ".[dev]"
pytest                                       # planner + end-to-end with the fake fleet
ARDUPILOT_DIR=~/ardupilot pytest tests/test_sitl.py tests/test_sitl_photos.py -s     # against real ArduCopter SITL
python tools/scale_test.py --count 100       # load test
```

Building SITL once: `git clone --recursive https://github.com/ArduPilot/ardupilot && cd ardupilot && ./waf configure --board sitl && ./waf copter`. Run it on Linux or WSL.

SITL drones can also be started outside the program: `python tools/sitl_fleet.py --ardupilot ~/ardupilot --count 3`, then `swarmctl`.

## Not done yet

* Formations haven't flown on real hardware yet (SITL and the fake fleet only). **Sharp leader turns are not safe yet.** In SITL, with the leader at 5 m/s, 8 m spacing and everyone level, followers passed as close as 0.4 m to the leader just after 90° corners. It happened during shape changes, where the freeze came too late to prevent it, and drones also came within 1.3 m in normal flight, where distances aren't checked. Until this is fixed, use vertical separation of at least 2 m, turn gently and slowly, and change shape only while the leader flies straight or hovers.
* The Windows exe is built and smoke-tested by CI (it starts and finds simulated drones), but nobody has clicked through it on a Windows PC yet. The SITL download link is unverified.
* Offline map tile cache. The map needs internet; drones and plans still show without it.
* At large drone counts, transit altitudes repeat every 8 drones. The separation checker flags the resulting conflicts but doesn't fix them yet; time-based deconfliction is the next planner step.
* Battery sorties, handing a dropped drone's lanes to another drone, and a gradual speed ramp on Resume.
* Camera commands have been flown in SITL with a servo-triggered camera. Video, zoom and lens commands are written and read back, but SITL's servo camera can't run them. Nothing has been checked with a real camera yet.
* SiK radios and ESP32 bridges haven't been tested on real hardware yet. The dual-link logic has been exercised with the simulator.
* Nothing in the Connections page has been tried with real SiK radios or DroneBridge bridges yet. Port probing is tested with a pseudo-terminal standing in for a radio, and the Wi-Fi broadcast with a stand-in bridge.

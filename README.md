# Webslinger — PDE4430 Mobile Robotics coursework

A Spider-Man themed ("black suit") mobile robot for ROS 2 Jazzy + Gazebo Harmonic that finds the three objects
in the `assessment_bay` world (large sphere, small sphere, upright cylinder) and delivers them through the opening
into the loading bay. It can be driven by hand from a keyboard console, or run fully autonomously.

![Webslinger: stowed inside the 0.5 m start pad (left), caging the large sphere (right)](images/webslinger_v8.png)

**Video:** _add your video link here_

---

## Contents
1. [Quick start](#1-quick-start)
2. [Approach: why a "web cage"](#2-approach-why-a-web-cage)
3. [The robot (URDF)](#3-the-robot-urdf)
4. [Software architecture](#4-software-architecture)
5. [How the autonomy works](#5-how-the-autonomy-works)
6. [Safety checks](#6-safety-checks)
7. [Using it](#7-using-it)
8. [Testing and tools](#8-testing-and-tools)
9. [Coursework rules: how they are met](#9-coursework-rules-how-they-are-met)
10. [Known limitations](#10-known-limitations)
11. [Design history](#11-design-history)
12. [Use of AI tools](#12-use-of-ai-tools)

---

## 1. Quick start

Tested on Ubuntu 24.04 (WSL2) with ROS 2 Jazzy and Gazebo Harmonic.

```bash
# workspace with this package and the assessment world
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/aksran31/PDE4430-Pushbot-for-Mobile-Robotics.git
git clone <assessment world repo>            # provides the package assessment_bay

cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash

# terminal 1: Gazebo world + robot + controllers + perception + autopilot + SLAM + RViz
ros2 launch bay_pusher simulation.launch.py

# terminal 2: the keyboard console (drive, cage, autopilot)
ros2 run bay_pusher spidey_console
```

Useful launch options:

| Option | Default | What it does |
|---|---|---|
| `layout:=random` | `fixed` | objects at random positions (the world's own spawner) |
| `slam:=false` | `true` | no SLAM; the autopilot uses wheel odometry |
| `rviz:=false` | `true` | no RViz window |
| `render_engine:=ogre2` | `ogre` | nicer rendering on native Ubuntu with a GPU (`ogre` is safer under WSL) |
| `gui:=false` | `true` | no Gazebo window (RViz still shows everything): the simulation runs faster under WSL |
| `spawn_objects:=false` | `true` | empty arena (e.g. for a clean SLAM map) |

---

## 2. Approach: why a "web cage"

The three objects need different handling:

| Object | Size | Problem |
|---|---|---|
| Large sphere | Ø 0.6 m, 1 kg | wider than the robot; rolls away from anything that only pushes it |
| Small sphere | Ø 0.2 m | rolls easily; too low for the LiDAR to see |
| Cylinder | Ø 0.2 × 0.4 m, upright | can topple if pushed high or low |

Pushing alone (a bulldozer blade or open V) works on a straight line, but every turn lets a sphere roll off.
Grippers and folding "wings" are common and struggle with a 0.6 m sphere on a 0.5 m robot. So Webslinger
**cages** the object instead of gripping it: it encloses the object loosely, so it can't escape, and moves it
by physical contact only.

* A **V-shaped cradle** at the front centres any round object in front of the robot.
* A **two-stage telescopic boom** on top of the mast carries a **V-shaped "web net"** that drops down in front of
  the object.
* **Pull-in cage:** the net goes out ~15 cm *beyond* the object, drops onto clear floor, then the boom pulls back
  until the net closes round the object and draws it snugly into the V. The net can therefore never land on top
  of the object, and a half-seated object is pulled in.
* **Side "web wings"** (big sphere only): two flat flaps hinged at the cradle lips swing forward round the
  sphere's sides. Its widest point is half-way between the cradle and the net, where nothing else touches it.
  With the wings closed every gap is ~0.24 m or less, much smaller than the 0.6 m sphere.
* For the small sphere and cylinder the net drops lower (centre 0.16 m) and the wings stay folded.

All the cage poses are **computed** from the object sizes (`bay_pusher/cage_geometry.py`): the net sits ~1.2 cm
from each object and the wings 8 mm from the big sphere. A cage, not a clamp: the object is held, not squeezed.

---

## 3. The robot (URDF)

Files: `urdf/webslinger.urdf.xacro` (links/joints), `urdf/webslinger.gazebo.xacro` (ros2_control, sensors,
friction), `urdf/inertial_macros.xacro`.

| Part | Details |
|---|---|
| Base | 4 kg chassis (low centre of mass), differential drive: wheels r 0.05 m at y ±0.20 m; three frictionless casters at (0.15, ±0.17) and (−0.17, 0) |
| Cradle | V plates, apex x 0.13 m, lips (0.22, ±0.21) m, 0.04–0.34 m high; cheek plates close the gap to the wheels |
| Mast + boom | mast at x −0.16 m; boom at 0.86 m height, two prismatic stages (`boom_1_joint`, `boom_2_joint`, 0–0.36 m each) |
| Web net | V-shaped drop gate on a prismatic joint (`gate_joint`, 0–0.64 m down), 0.16 m tall |
| Web wings | two revolute joints (`wing_left_joint`, `wing_right_joint`), folded = 0 rad, closed ≈ ∓2.66 rad, 0.18–0.34 m high |
| LiDAR | `gpu_lidar`, 720 samples, 0.12–10 m, scan plane 0.37 m: above the cradle and wings, so it sees the walls, pillars, the large sphere and the cylinder |
| Camera | 640×480, 80° FOV, 10 Hz, at x −0.13 m, z 0.52 m, pitched 0.40 rad down |
| IMU | on the chassis (tilt guard) |

**Footprint:** with every joint at 0 the robot measures 0.429 × 0.464 m and fits the 0.5 m start pad
(`tools/check_footprint.py`).

**Stability:** `tools/check_stability.py` computes the centre of mass from the URDF and compares it with the
wheel/caster support polygon. With the boom out round the big sphere the margin is 12.5 cm (≈27 N sideways push
at sphere height to tip it).

**Theme:** black suit with white web lines. Red and blue are only used where the camera can't see them, because
the small sphere is red and the large sphere is blue.

---

## 4. Software architecture

### Nodes

| Node | Package | Written by me? | Job |
|---|---|---|---|
| `spidey_console` | bay_pusher | yes | keyboard teleop: drive, cage, autopilot and test keys; live status |
| `web_cage` | bay_pusher | yes | runs the cage safely: step sequence, stall/timeout checks, wings |
| `object_detector` | bay_pusher | yes | camera → object positions, yellow strip, cargo check |
| `auto_pilot` | bay_pusher | yes | autonomous fetch / deliver / go-to behaviours, cargo check, tilt guard, RViz clicks |
| `scan_filter` | bay_pusher | yes | removes the robot's own cage and cargo from the scan before SLAM |
| `robot_state_publisher` | ROS 2 | no | URDF → TF for every link |
| `controller_manager` + controllers | ros2_control / gz_ros2_control | no | `diff_drive_controller`, `cage_controller`, `wing_controller`, `joint_state_broadcaster` |
| `parameter_bridge` | ros_gz_bridge | no | clock, LiDAR, camera, IMU from Gazebo to ROS |
| `slam_toolbox` (online async) | slam_toolbox | no | map + drift-corrected pose (`map → odom`) |
| `rviz2` | rviz2 | no | visualisation, click goals |

**Why these existing nodes:**
* **ros2_control:** the standard way to drive joints in Gazebo and on real hardware. The same controllers would
  run on a real robot with a different hardware plugin.
* **slam_toolbox:** gives a drift-corrected pose from the LiDAR. Wheel odometry alone drifts after a few turns,
  and the bay must be hit to within a few centimetres.
* **ros_gz_bridge:** the official link between Gazebo topics and ROS topics.
* **RViz:** its standard click tools give a "click to send the robot there" interface for free.

### Topics and messages (created by this package)

| Topic | Type | From → to | Content |
|---|---|---|---|
| `/cmd_vel` | geometry_msgs/TwistStamped | console or auto_pilot → diff_drive_controller | drive command |
| `/web_cage/command` | std_msgs/String | console, auto_pilot → web_cage | `cage_small` / `cage_large` / `release` / `stow` |
| `/web_cage/state` | std_msgs/String (latched) | web_cage → console, auto_pilot | e.g. `CAGED_LARGE \| done, side wings closed` |
| `/cage_controller/commands` | std_msgs/Float64MultiArray | web_cage → cage_controller | [boom_1, boom_2, gate] targets (m) |
| `/wing_controller/commands` | std_msgs/Float64MultiArray | web_cage → wing_controller | [wing_left, wing_right] angles (rad) |
| `/autopilot/command` | std_msgs/String | console → auto_pilot | `deliver_small/large/cylinder/all`, `go_bay`, `go_home`, `cancel`, `forget`, `gear_slow/normal/fast` |
| `/autopilot/state` | std_msgs/String (latched) | auto_pilot → console | e.g. `RUNNING deliver large_sphere: ENTER \| ...` |
| `/webslinger/large_sphere`, `/small_sphere`, `/cylinder` | geometry_msgs/PointStamped | object_detector → auto_pilot | object centre (robot frame) |
| `/webslinger/bay_strip` | geometry_msgs/PoseStamped | object_detector → auto_pilot | yellow strip centre + direction |
| `/webslinger/cargo_visible` | std_msgs/String | object_detector → auto_pilot | objects seen where a caged one would be |
| `/webslinger/cargo` | std_msgs/String (latched) | auto_pilot → console | `OK large_sphere` / `NOT SEEN …` / `EMPTY` |
| `/webslinger/markers`, `/autopilot/known_objects` | visualization_msgs/MarkerArray | → RViz | detections; where each object was last seen |
| `/autopilot/bay_estimate` | visualization_msgs/MarkerArray | auto_pilot → RViz | where the robot thinks the bay is |
| `/webslinger/debug_image` | sensor_msgs/Image | object_detector → RViz | camera image with boxes and distances |
| `/scan_filtered` | sensor_msgs/LaserScan | scan_filter → slam_toolbox | scan without the robot's own cage |
| `/goal_pose`, `/clicked_point` | PoseStamped / PointStamped | RViz → auto_pilot | click goals |

Inputs from Gazebo (via the bridge): `/scan`, `/camera/image`, `/camera/camera_info`, `/imu`, `/clock`.
From ros2_control: `/odom`, `/joint_states`.

### Information flow

```mermaid
flowchart LR
  subgraph Gazebo
    CAM[camera] & LID[LiDAR] & IMU[IMU]
    J[wheels / boom / net / wings]
  end
  CAM -->|/camera/image| OD[object_detector]
  LID -->|/scan| AP[auto_pilot]
  LID -->|/scan| SF[scan_filter] -->|/scan_filtered| SLAM[slam_toolbox]
  SLAM -->|TF map→odom| AP
  IMU -->|/imu| AP
  OD -->|/webslinger/* objects, strip, cargo| AP
  CON[spidey_console] -->|/autopilot/command| AP
  CON -->|/web_cage/command| WC[web_cage]
  CON -->|/cmd_vel| DD[diff_drive_controller]
  AP -->|/cmd_vel| DD
  AP -->|/web_cage/command| WC
  WC -->|/cage_controller, /wing_controller commands| CC[cage + wing controllers]
  DD & CC --> J
  J -->|/joint_states| WC
  WC -->|/web_cage/state| AP & CON
  AP -->|/autopilot/state, /webslinger/cargo| CON
  RV[RViz] -->|/goal_pose, /clicked_point| AP
```

To see the live graph: `rqt_graph` (Plugins → Introspection → Node Graph) while the simulation runs.
_(Add a screenshot here: `images/rqt_graph.png`.)_

### Code structure

The ROS nodes are thin; the logic lives in plain Python modules, so it can be unit-tested without ROS or Gazebo.

| Module | Contents |
|---|---|
| `cage_geometry.py` | object sizes → cage joint targets, net/wing clearances, wing angles |
| `cage_sequencer.py` | `CageSequencer` (step order, stall/timeout rules) and `WebCage` (adds the wings) |
| `vision.py` | HSV colour segmentation, pinhole camera model, object range from edge rays, strip detection |
| `autopilot.py` | `FetchController`, `DeliverController`, `Mission`, `GoTo`, `Detour`, `Bay` (wall matching), helpers |
| `console_keys.py` | key → command logic for the console (hold-to-drive, gears, carry turn limit) |
| `*_node.py`, `spidey_console.py`, `object_detector.py`, `scan_filter.py` | ROS wrappers |

---

## 5. How the autonomy works

### Finding things
* **Objects** are found only with the **camera** (`vision.py`). Each colour is segmented in HSV. The distance
  comes from the angle between the rays to the object's left and right edges (`distance = r / sin(half-angle)`),
  and implausible blobs are rejected (shape, implied height). Objects cut off by the image border are not
  reported, because their size, and so their distance, would be wrong. A sighting is converted to the map frame
  using the robot's SLAM pose.
* **The bay** comes from three sources:
  1. its fixed position in the static map (`config/params.yaml`, from the world README), like a prebuilt map;
  2. the **yellow strip**, seen whole by the camera, nudges the estimate (capped at 0.25 m);
  3. the **LiDAR** matches the bay's three-wall shape in the scan and moves the estimate onto it (capped at 0.4 m
     and 3.4° from the map). This also works when a caged sphere blocks the camera.

  4. **If the bay is not where it should be**, the robot's own position has gone wrong (e.g. SLAM lost track). It
     then searches the whole scan (any position within 3.5 m, any direction) for the bay's unique shape (two
     parallel walls 1.1 m apart joined by a back wall) and works from where it *sees* the bay. It checks this at
     the staging point with the small sphere, and at the release point for every object. (A caged big sphere or
     cylinder blocks the LiDAR's view straight ahead, so from the staging point the bay is hidden behind it.)

  RViz draws the current estimate (orange walls, yellow opening, arrow from the "bay entrance"). If it doesn't sit
  on the SLAM map's bay, the robot's idea of the bay, or of its own position, is off.

### Behaviours (state machines in `autopilot.py`)
* **Fetch:**
  * `SEARCH` (turn on the spot) → `ROAM` (drive to look-out points) → `TURN` → `APPROACH` (steer at the object,
    LiDAR obstacle avoidance with committed detours) → `COMMIT` (last 0.35 m slowly, LiDAR checks the
    object is seated) → `CAGE` → `VERIFY`.
  * **Big sphere:** the robot first lines up 1 m behind it, facing a point on the bay's centre line that it can reach
    in a straight line (chosen with the LiDAR to avoid pillars). After caging it drives off straight instead of
    swinging the sphere round. The line-up point is fixed when planned. If the sphere was bumped meanwhile it
    re-plans (at most twice), and after 30 s it gives up and comes in directly.
  * **Object against a wall:** the net needs clear floor behind the object, so the robot comes in *along* the wall,
    and the V pushes the object off it. In a corner it reports that it can't, rather than ramming it.
  * **Off-centre object:** the camera takes a last look before the net drops. If the object is more than 8 cm
    off-centre, the robot backs off and re-aims instead.
* **Deliver:**
  1. `STAGE`: drive to 1.3 m in front of the opening, in this object's parking lane.
  2. `ENTER`: drive straight in.
  3. Big sphere (0.6 m wide, 1.0 m opening): just before it reaches the opening it must be within 6 cm of the lane
     centre, else the robot backs out and lines up again instead of scraping it on a wall end. Before releasing,
     the LiDAR must show bay walls on **both** sides, or it backs out and lines up again.
  4. `RELEASE`: the net first moves 8 cm off the object, then lifts.
  5. `EXIT`: back out.
  6. `CHECK`: the camera must see the object **inside** the bay; if it rolled out, go back for it.
  7. `TUCK`.
* **Parking:** the big sphere goes first, to the back centre; the small objects go to the front corners, so
  nothing blocks anything else.
* **Mission (`4`):** all three in turn; an object that can't be found is skipped, and one that is lost is
  fetched again (at most twice).
* **Go-to:** home, bay entrance, or any clicked point, with obstacle avoidance and a stall watchdog.

---

## 6. Safety checks

| Check | Where | What it does |
|---|---|---|
| Stall / timeout on every cage step | web_cage | net blocked while dropping → lift it (never press down on an object); boom stalled → hold position |
| Net never dropped on an off-centre object | auto_pilot | re-aims instead |
| Only positive evidence makes the robot let go | auto_pilot | a check that merely *can't see* the object never releases it; the LiDAR overrules a misjudged camera reading for the big sphere/cylinder |
| Slip detection | auto_pilot | big sphere / cylinder: the LiDAR saw it in the cage and then not for 2 s → it fell out → go back for it |
| Centred at the bay opening | auto_pilot | big sphere more than 6 cm off-centre as it reaches the opening → back out and line up again |
| Bay where expected | auto_pilot | small sphere: all three bay walls must be in the scan at the staging point; else find the bay by its shape, or stop |
| Real walls before release | auto_pilot | each side wall a line ≥ 0.4 m long, the two 1.0 m apart (not the outside of one wall plus a pillar) |
| Bay walls on both sides before release | auto_pilot | never releases outside the bay |
| Turning with cargo | auto_pilot | only turns when the cage's swing is clear; otherwise the other way, back up or creep forward |
| Stall watchdog | auto_pilot | told to move but not moving for 3 s → wiggle free |
| Tilt guard | auto_pilot | IMU: leaning > 15° for 0.5 s → stop |
| Console takes priority | console | any drive key cancels the autopilot; the console stays silent on `/cmd_vel` while the autopilot drives |
| Velocity timeout | diff_drive_controller | wheels stop if commands stop (0.5 s) |

---

## 7. Using it

### Keyboard console (`ros2 run bay_pusher spidey_console`)

| Keys | Action |
|---|---|
| `W A S D` / arrows (hold) | drive; let go to stop. `Q`/`E` curve, `space` stop |
| `+` / `-` | speed gear: slow / normal / fast. By hand: top speed 0.10 / 0.22 / 0.35 m/s. Autopilot: ×0.6 / 1 / 1.4 while the cage is empty (searching, driving to an object, home/bay, backing out); the last 0.35 m to an object and carrying stay slow in every gear |
| `C` | cage small sphere / cylinder |
| `B` | cage big sphere (+ side web wings) |
| `R` / `T` | release (net off the object, then up) / tuck the boom in |
| `1` `2` `3` | autopilot: deliver small sphere / big sphere / cylinder |
| `4` | autopilot: deliver all three |
| `5` / `0` | drive to the bay entrance / back home |
| `X` | test: shuffle the objects to a random layout (world's spawner) |
| `Z` | test: restart — objects back to start, cage in, drive home (does not reset SLAM: relaunch for a clean run) |

The bottom lines show the gear, the robot's **actual** speed from odometry (whoever is driving, you or the
autopilot), the cage state with the cargo check, and the autopilot state.

### RViz clicks
* **2D Goal Pose:** click on the floor and drag. The robot drives there and faces the arrow.
* **Publish Point** on an object marker (appears once the camera has seen the object): the robot collects that
  object and delivers it to the bay.

### By hand with ROS commands
```bash
ros2 topic pub --once /web_cage/command std_msgs/msg/String "{data: cage_large}"
ros2 topic pub --once /autopilot/command std_msgs/msg/String "{data: deliver_all}"
ros2 topic echo /autopilot/state
```

---

## 8. Testing and tools

```bash
cd ~/ros2_ws/src/PDE4430-Pushbot-for-Mobile-Robotics
python3 -m pytest test -q          # 96 tests, no ROS / Gazebo needed
```

* `test_cage.py`: cage geometry and clearances, the cage step sequence (pull-in, stalls, walls, release), wings,
  console keys.
* `test_vision.py`: detection on synthetic camera images.
* `test_autopilot.py`: the behaviours in a simulated copy of the arena. It uses the real pillar, wall and bay
  positions, a fake camera and LiDAR, and simple contact physics (the V pushes objects, the robot body shoves
  loose ones aside). It checks:
  * all three objects reach the bay in any order, without hitting anything;
  * lost objects are fetched again;
  * objects against walls and in corners are handled;
  * the bay is found even when the map is 30 cm off;
  * the robot never releases outside the bay.
* Random layouts with the world's own placement rules: all three objects delivered in 26 of 30 layouts in the
  simulated arena, in normal and in fast gear (fast: ~19 % quicker). The arena's LiDAR is realistic: one return
  per 0.5°, the nearest thing in that direction, so objects hide what is behind them.

Tools:
```bash
xacro urdf/webslinger.urdf.xacro > /tmp/webslinger.urdf    # (from the package folder, after building)
python3 tools/check_footprint.py /tmp/webslinger.urdf --draw images/footprint.png
python3 tools/check_stability.py /tmp/webslinger.urdf
```
* `check_footprint.py`: forward kinematics on the URDF. Checks the robot fits the 0.5 m pad when stowed, and that
  the net and wings sit round each object without touching it. Draws the top and side views.
* `check_stability.py`: centre of mass vs the support polygon; prints the tipping margin.

---

## 9. Coursework rules: how they are met

| Rule | How |
|---|---|
| Fits 0.5 × 0.5 m at spawn | all joints spawn at 0 (stowed): 0.429 × 0.464 m, checked by `check_footprint.py` |
| Objects moved only by physical contact | the cage only touches and encloses; no attach, teleport or set-pose plugins, services or joints |
| No Gazebo ground-truth item topics | objects only from the robot's camera; the bay from the static map + camera strip + LiDAR walls. The `X`/`Z` test keys use the world's own spawner, like moving the objects by hand; the robot still has to find them |
| Responds to ROS messages | `/cmd_vel`, `/web_cage/command`, `/autopilot/command`, RViz goals |
| Works with more than one object | pull-in cage computed per object; wings for the big sphere; parking lanes |
| Teleop tools + sensor visualisation | `spidey_console`; RViz with LiDAR, camera detections, markers and SLAM map |
| Autonomy | finds objects and the bay, fetches and delivers autonomously |

---

## 10. Known limitations

* **Gazebo speed under WSL:** the simulation runs at roughly 15–25 % of real time (software rendering of the
  camera and LiDAR), so runs take a while.
* **Physics:** a ball on flat floor has almost no rolling resistance in Gazebo, so the smallest nudge sends it
  rolling. Very occasionally the big sphere still escapes the cage.
* **No global path planner:** the robot heads for its goal and dodges obstacles. If the big sphere is picked up
  hemmed in by pillars, it can struggle to carry it out (3 of the 30 random layouts).
* **Localisation after long sessions:** lots of bumping can make SLAM lose track of where the robot is. With the
  small sphere the bay shape search recovers. With the big sphere it can't (the sphere hides the bay from the
  LiDAR): the robot then refuses to release rather than dropping it in the wrong place. Relaunch between runs
  (`Z` drives home but does not reset SLAM).
* **Objects jammed in a corner** can't be caged in place (the net needs floor behind them); the robot reports it.
* **Small sphere cargo check:** the camera can't see the small sphere behind the cradle, so the robot can't tell
  while carrying it whether it is still there. It is checked after delivery instead.

Next steps would be an A\* planner on the SLAM map, and tuning the contact parameters of the cage.

---

## 11. Design history

The design went through several versions, each driven by a failure seen in Gazebo (`docs/step_by_step.md` has
the details and the build/run steps for each stage).

| Version | Design | What went wrong / what changed |
|---|---|---|
| v1 | tall robot, flat drop gate | big sphere escaped round the flat gate; robot tipped when the gate pressed on objects |
| v2 Lite | low boom, big sphere pushed in the V | pushing loses the sphere on turns |
| v3 | tall boom + V-shaped web net | caged all three; bay sometimes missed |
| v4 | SLAM pose, cargo check, look-out search, home/bay commands | still tipped once; bay still sometimes missed |
| v5 | pull-in cage, LiDAR bay detection, tilt guard | net could no longer land on an object |
| v6 | delivery check, along-the-wall approach | objects that rolled out of the bay are fetched again |
| v7 | corner-freeze fix, stall watchdog, safe cargo check, RViz clicks | robot no longer drops objects on false alarms |
| v8 | side web wings, wider casters, big sphere picked up facing the bay, net eased off before release, test keys | big sphere held at the sides; tip-over margin 6.6 → 12.5 cm |

Older versions are kept as git tags (`git tag`, then e.g. `git checkout v5`).

---

## 12. Use of AI tools

_Write this section yourself, honestly, following the module's / university's policy, e.g. which tools you used,
for what (design ideas, code, debugging, documentation), and what you did yourself (testing in Gazebo, design
decisions, …)._

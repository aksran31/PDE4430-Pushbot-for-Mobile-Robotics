# Halo — a caging delivery robot

**PDE4430 Mobile Robotics coursework · Middlesex University Dubai · ROS 2 Jazzy + Gazebo Harmonic**

Halo is a small differential-drive robot that finds the three objects in the `assessment_bay` world (a large
sphere, a small sphere and an upright cylinder) and delivers each one through the opening into the loading bay.
Instead of pushing or gripping, she **cages** each object: a net drops in front of it and pulls it into a V
cradle, and for the large sphere two hinged wings close round it to form a ring. You can drive her from a
keyboard console, send her to points by clicking in RViz, or let her run the whole task on her own.

![Halo carrying the large sphere, ringed by her net, wings and wing tips](images/halo_carrying_large_sphere.png)

**Video demonstration:** [watch on Google Drive](https://drive.google.com/file/d/1FXN6pZ9wKB_rZUhKPCvvwrOR4NbUjGM-/view?usp=sharing) · **Repository:** [github.com/aksran31/PDE4430-Pushbot-for-Mobile-Robotics](https://github.com/aksran31/PDE4430-Pushbot-for-Mobile-Robotics)

---

## Contents

1. [Quick start](#1-quick-start)
2. [Video demonstration](#2-video-demonstration)
3. [How the brief is met](#3-how-the-brief-is-met)
4. [Design approach](#4-design-approach)
5. [The robot model](#5-the-robot-model)
6. [Software architecture](#6-software-architecture)
7. [Autonomy](#7-autonomy)
8. [Safety checks](#8-safety-checks)
9. [Using Halo](#9-using-halo)
10. [Testing and tools](#10-testing-and-tools)
11. [Simulation speed](#11-simulation-speed)
12. [Known limitations](#12-known-limitations)
13. [Development history](#13-development-history)
14. [Git repository and workflow](#14-git-repository-and-workflow)
15. [Use of AI tools](#15-use-of-ai-tools)
16. [References](#16-references)

---

## 1. Quick start

Tested on Ubuntu 24.04 under WSL2, with ROS 2 Jazzy and Gazebo Harmonic.

```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/aksran31/PDE4430-Pushbot-for-Mobile-Robotics.git
git clone https://github.com/sameerkishore/ros2_assessment_world.git   # the assessment world (assessment_bay package)

cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

```bash
# Terminal 1 — world, robot, controllers, perception, autopilot, SLAM and RViz
ros2 launch bay_pusher simulation.launch.py

# Terminal 2 — keyboard console
ros2 run bay_pusher spidey_console
```

| Launch option | Default | Effect |
|---|---|---|
| `layout:=random` | `fixed` | objects placed at random by the world's own spawner |
| `slam:=false` | `true` | no SLAM; the autopilot uses wheel odometry |
| `rviz:=false` | `true` | no RViz window |
| `headless:=true` | `false` | Gazebo without its own window (watch in RViz) |
| `spawn_objects:=false` | `true` | empty arena, e.g. for a clean SLAM map |
| `render_engine:=ogre2` | `ogre` | better rendering on native Ubuntu with a GPU (`ogre` is safer under WSL) |
| `camera_lite:=true` | `false` | 320×240 camera at 5 Hz; faster, but see [limitations](#12-known-limitations) |

> The code keeps the project's original working name in a few identifiers (`webslinger`, `spidey_console`,
> `/webslinger/...` topics). They refer to Halo.

---

## 2. Video demonstration

**▶ [Watch the 5-minute demonstration with voice-over on Google Drive](https://drive.google.com/file/d/1FXN6pZ9wKB_rZUhKPCvvwrOR4NbUjGM-/view?usp=sharing)**

| Time | What it shows |
|---|---|
| 0:00 | Title and introduction |
| 0:05 | Teleoperation from the keyboard console; every cage movement (boom, net, wing tips, wings) |
| 1:05 | Autonomous delivery of the large sphere: wall line-up, caging, carrying, release in the bay |
| 2:10 | The small sphere, with obstacle avoidance round a pillar |
| 2:50 | RViz click-to-fetch: the cylinder collected and delivered; driving home |
| 3:35 | Objects shuffled to a new random layout (`X`), then a fresh autonomous delivery |

---

## 3. How the brief is met

| Requirement | How Halo meets it |
|---|---|
| Fits 0.5 × 0.5 m at spawn | 0.429 × 0.478 m with everything folded, checked by `tools/check_footprint.py` |
| URDF loads and moves in Gazebo | `urdf/webslinger.urdf.xacro` + ros2_control (diff drive, cage and wing controllers) |
| Design suited to the large sphere | V cradle + pull-in net + ring of wings: the sphere is enclosed, not pushed |
| Responds to ROS messages | `/cmd_vel`, `/web_cage/command`, `/autopilot/command` (see [§6](#6-software-architecture)) |
| Objects respond to contact | every moving part has collision shapes; objects are moved only by contact |
| Works with all three shapes | the cage poses are computed from each object's size; wings only for the large sphere |
| Teleoperation tools, sensor visualisation | keyboard console with live status; RViz with LiDAR, camera detections, SLAM map, object markers |
| Autonomous strategies | camera object detection, bay detection (camera strip + LiDAR walls), full autonomous delivery |
| No ground-truth topics, no attaching or teleporting | perception uses only the robot's own camera, LiDAR and IMU; no attach plugins, joints or pose services |
| Regular, logical commits | one commit per logical change; versions tagged (`v6`, `v7`) |

---

## 4. Design approach

| Object | Size | Challenge |
|---|---|---|
| Large sphere | Ø 0.6 m, 1 kg | wider than the robot; rolls off anything that only pushes it |
| Small sphere | Ø 0.2 m | rolls easily; too low for the LiDAR to see |
| Cylinder | Ø 0.2 × 0.4 m, upright | can topple if pushed too high or too low |

A pushing blade works on straight lines, but every turn lets a sphere roll away, and a gripper big enough for a
0.6 m sphere doesn't fit a 0.5 m robot. Halo **cages** instead: she encloses the object loosely so it can't
escape, and moves it purely by contact.

- **V cradle.** Two angled plates at the front centre any round object.
- **Telescopic boom and net.** A two-stage boom at 0.86 m carries a V-shaped net on a drop joint.
- **Pull-in caging.** The net reaches about 15 cm *beyond* the object, drops onto clear floor, then the boom pulls
  back until the net draws the object snugly into the cradle. The net can never land on top of the object, and a
  half-seated object gets pulled in.
- **Wings and wing tips (large sphere only).** Two wings hinged at the cradle's edges swing round the sphere's
  sides, and a 0.20 m tip on each wing wraps round the front. Together with the net and cradle they form a closed
  ring with about 8 mm of clearance.
- **Computed, not hand-tuned.** Every cage pose comes from the object sizes (`cage_geometry.py`), so the net sits
  about 1.2 cm from each object and the wings 8 mm from the sphere: held, not squeezed.
- **Robust collisions.** The plates *look* 1.2 cm thin but collide as 3 cm plates, thickened away from the object
  so clearances don't change. The wings' and tips' collision reaches 0.50 m high so the sphere can't ride over
  them. The sensors only see the visual parts, so none of this affects them.

| Caging the cylinder | The large sphere delivered |
|---|---|
| ![Halo lowering her net to cage the cylinder](images/halo_caging_cylinder.png) | ![The large sphere parked in the bay as Halo backs out](images/halo_large_sphere_delivered.png) |

---

## 5. The robot model

Files: `urdf/webslinger.urdf.xacro` (links and joints), `urdf/webslinger.gazebo.xacro` (ros2_control,
sensors, friction), `urdf/inertial_macros.xacro`.

| Part | Details |
|---|---|
| Base | 4 kg chassis, differential drive (wheel radius 0.05 m at y = ±0.20 m), three casters |
| Cradle | V plates, apex at x 0.13 m, lips at (0.22, ±0.21) m, 0.04–0.34 m high |
| Boom | two prismatic stages (`boom_1_joint`, `boom_2_joint`, 0–0.36 m each), 30 N |
| Net | V-shaped drop gate (`gate_joint`, 0–0.64 m), 0.16 m tall |
| Wings | `wing_left_joint`, `wing_right_joint`: revolute, 8 N·m, closed ≈ ∓2.66 rad |
| Wing tips | `wing_tip_left_joint`, `wing_tip_right_joint`: revolute, 6 N·m, open ≈ ±2.01 rad |
| LiDAR | 720 samples, 0.12–10 m, scan plane 0.37 m (above the cage; sees walls, pillars, large sphere, cylinder) |
| Camera | 640×480, 80° field of view, 10 Hz, pitched 0.40 rad down |
| IMU | on the chassis, for the tilt guard |

- **Footprint:** 0.429 × 0.478 m folded (`tools/check_footprint.py`, which also checks every cage clearance).
- **Stability:** total mass 6.6 kg; the centre of mass sits 11.5 cm inside the support polygon with the large
  sphere caged, so it takes about a 25 N sideways push at sphere height to tip her (`tools/check_stability.py`).
- **Colours:** black with white lines. Red and blue are kept where the camera can't see them, because the small
  sphere is red and the large sphere is blue.

---

## 6. Software architecture

### Nodes

| Node | Source | Role |
|---|---|---|
| `spidey_console` | this package | keyboard teleop: drive, cage, autopilot and test keys, live status line |
| `web_cage` | this package | runs every cage action as safe, ordered steps with stall and timeout checks |
| `object_detector` | this package | camera → object positions, bay strip, "what's in the cage" |
| `auto_pilot` | this package | autonomous fetch, deliver and go-to behaviours, cargo check, tilt guard, RViz clicks |
| `scan_filter` | this package | removes the robot's own cage and cargo from the scan before SLAM |
| `robot_state_publisher` | ROS 2 | URDF → TF |
| `controller_manager` + controllers | ros2_control | `diff_drive_controller`, `cage_controller`, `wing_controller`, `joint_state_broadcaster` |
| `parameter_bridge` | ros_gz_bridge | clock, LiDAR, camera and IMU from Gazebo to ROS |
| `slam_toolbox` (online async) | slam_toolbox | map and drift-corrected pose (`map → odom`) |
| `rviz2` | rviz2 | visualisation and click goals |

**Why these existing nodes?** **ros2_control** is the standard way to drive joints, in simulation and on real
hardware. **slam_toolbox** corrects wheel-odometry drift with the LiDAR, which matters because the bay has to be
hit within a few centimetres. **ros_gz_bridge** is the official Gazebo–ROS link. **RViz** gives click-to-goal
for free.

### Topics created by this package

| Topic | Type | From → to | Content |
|---|---|---|---|
| `/cmd_vel` | geometry_msgs/TwistStamped | console, auto_pilot → diff_drive_controller | drive command |
| `/web_cage/command` | std_msgs/String | console, auto_pilot → web_cage | `cage_small`, `cage_large`, `release`, `stow` |
| `/web_cage/state` | std_msgs/String (latched) | web_cage → console, auto_pilot | e.g. `CAGED_LARGE \| done, side wings closed` |
| `/cage_controller/commands` | std_msgs/Float64MultiArray | web_cage → cage_controller | boom and net targets (m) |
| `/wing_controller/commands` | std_msgs/Float64MultiArray | web_cage → wing_controller | wing and tip angles (rad) |
| `/autopilot/command` | std_msgs/String | console → auto_pilot | `deliver_small/large/cylinder/all`, `go_bay`, `go_home`, `cancel`, `forget` |
| `/autopilot/state` | std_msgs/String (latched) | auto_pilot → console | e.g. `RUNNING deliver large_sphere: ENTER \| …` |
| `/webslinger/large_sphere`, `/small_sphere`, `/cylinder` | geometry_msgs/PointStamped | object_detector → auto_pilot | object centre in the robot frame |
| `/webslinger/bay_strip` | geometry_msgs/PoseStamped | object_detector → auto_pilot | yellow strip centre and direction |
| `/webslinger/cargo_visible` | std_msgs/String | object_detector → auto_pilot | objects the camera sees in the cage |
| `/webslinger/cargo` | std_msgs/String (latched) | auto_pilot → console | `OK`, `OK (camera)`, `NOT SEEN` or `EMPTY` |
| `/webslinger/markers`, `/autopilot/known_objects` | visualization_msgs/MarkerArray | → RViz | live detections; last known object positions |
| `/webslinger/debug_image` | sensor_msgs/Image | object_detector → RViz | camera image with detection boxes and distances |
| `/scan_filtered` | sensor_msgs/LaserScan | scan_filter → slam_toolbox | scan without the robot's own parts |
| `/goal_pose`, `/clicked_point` | PoseStamped / PointStamped | RViz → auto_pilot | click goals |

Inputs from Gazebo: `/scan`, `/camera/image`, `/camera/camera_info`, `/imu`, `/clock`.
From ros2_control: `/odom`, `/joint_states`.

### Information flow

```mermaid
flowchart LR
  subgraph Gazebo
    CAM[camera] & LID[LiDAR] & IMU[IMU]
    J[wheels · boom · net · wings]
  end
  CAM -->|/camera/image| OD[object_detector]
  LID -->|/scan| AP[auto_pilot]
  LID -->|/scan| SF[scan_filter] -->|/scan_filtered| SLAM[slam_toolbox]
  SLAM -->|TF map→odom| AP
  IMU -->|/imu| AP
  OD -->|objects · strip · cargo| AP
  CON[spidey_console] -->|/autopilot/command| AP
  CON -->|/web_cage/command| WC[web_cage]
  CON -->|/cmd_vel| DD[diff_drive_controller]
  AP -->|/cmd_vel| DD
  AP -->|/web_cage/command| WC
  WC -->|joint targets| CC[cage + wing controllers]
  DD & CC --> J
  J -->|/joint_states| WC
  WC -->|/web_cage/state| AP & CON
  AP -->|/autopilot/state · /webslinger/cargo| CON
  RV[RViz] -->|/goal_pose · /clicked_point| AP
```

### RQT graph

The live node graph, captured with `rqt_graph` while the simulation was running:

![RQT graph of Halo's nodes and topics](images/rqt_graph.png)

To regenerate it: start the simulation and the console, then run `rqt_graph`, choose **Nodes/Topics (all)** and
press refresh.

### Code structure

The ROS nodes are thin wrappers. The logic lives in plain Python modules, so it can be tested without ROS or
Gazebo.

| Module | Contents |
|---|---|
| `cage_geometry.py` | object sizes → cage joint targets, clearances, wing and tip angles |
| `cage_sequencer.py` | `CageSequencer` (step order, stall and timeout rules) and `WebCage` (adds the wings) |
| `vision.py` | HSV colour segmentation, pinhole camera model, range from edge rays, strip and cage detection |
| `autopilot.py` | `FetchController`, `DeliverController`, `Mission`, `GoTo`, `Detour`, `Bay`, cargo checks |
| `console_keys.py` | key handling for the console: hold-to-drive, gears, carry turn limit |
| `*_node.py`, `spidey_console.py`, `object_detector.py`, `scan_filter.py` | ROS wrappers |

---

## 7. Autonomy

### Perception

- **Objects** come only from the **camera**. Each colour is segmented in HSV, and distance comes from the angle
  between the rays to the object's left and right edges (`distance = r / sin(half-angle)`). Implausible blobs,
  and objects cut off by the image edge, are rejected. Sightings are placed on the map using the SLAM pose.
- **The bay** combines three sources:
  1. its position in the static map (`config/params.yaml`), like a prebuilt map;
  2. the **yellow strip** seen by the camera, which nudges the estimate (by at most 0.25 m);
  3. the **LiDAR**, which matches the bay's three-wall shape (shift at most 0.4 m, turn at most 3.4°). This
     still works when a caged sphere blocks the camera.

| What the camera sees | RViz: SLAM map and LiDAR |
|---|---|
| ![Camera view with detection boxes and distances for the large and small spheres](images/halo_camera_detections.png) | ![RViz showing the SLAM map, the LiDAR scan in yellow and the robot](images/halo_rviz_slam_map.png) |

### Behaviours (state machines in `autopilot.py`)

**Fetch:** `SEARCH` (turn on the spot) → `ROAM` (look-out points) → `TURN` → `APPROACH` (LiDAR obstacle
avoidance with committed detours) → `COMMIT` (last 0.35 m, slowly) → `CAGE` → `VERIFY`.

- **Large sphere:** Halo first lines up 0.8 m behind it, facing a point on the bay's centre line she can reach in a
  straight line. After caging she drives off straight instead of swinging it round.
- **Object against a wall:** she comes in *along* the wall so the cradle eases the object off it; in a corner she
  reports that she can't rather than ramming it.
- **Off-centre object:** the camera takes a last look before the net drops; more than 8 cm off-centre and she
  backs off to re-aim.

**Deliver:** `STAGE` (1.3 m in front of the opening, in this object's parking lane) → `ENTER` (straight in) →
walls on **both** sides confirmed by the LiDAR → `RELEASE` (net eases 8 cm off, then lifts) → `EXIT` (back out) →
`CHECK` (camera confirms the object is inside) → `TUCK`.

**Shuffled layouts (`X`):** the world's own spawner moves the objects to a new random layout and Halo forgets where
they were, so each delivery after a shuffle starts from nothing but her sensors.

![A shuffled layout: the objects in new random positions](images/halo_shuffled_layout.png)

**Mission (`4`):** all three in turn, large sphere first. An object that can't be found is skipped; one that falls
out on the way is fetched again (up to twice).

**Parking:** the large sphere goes to the back centre and the small objects to the front corners, so nothing
blocks anything else.

**Driving with cargo:** with the large sphere caged, turns are capped at 0.25 rad/s and eased in and out, since
sudden turns are what throw it. Straight-line carrying stays at 0.30 m/s, and empty-handed travel runs at the
controller's 0.5 m/s limit.

---

## 8. Safety checks

| Check | Node | Behaviour |
|---|---|---|
| Stall / timeout on every cage step | web_cage | net blocked while dropping → lift it; boom stalled → hold |
| Blocked wing | web_cage | stopped near closed (the sphere) → keep pushing to centre it; stopped far out (a wall) → hold, so it can't lean on the robot and tip it |
| Net never dropped off-centre | auto_pilot | re-aims instead |
| Cargo lost only on agreement | auto_pilot | the cage is opened as "lost" only when the LiDAR **and** the camera both lose the object |
| Release only inside the bay | auto_pilot | needs bay walls on both sides; otherwise backs out and lines up again |
| Delivery confirmed | auto_pilot | the large sphere counts as delivered only if seen in the bay; asking for an object again overrides a wrong record |
| Turning with cargo | auto_pilot | only turns when the cage's swing is clear |
| Stall watchdog | auto_pilot | told to move but not moving for 3 s → frees itself (only by reversing when carrying) |
| Tilt guard | auto_pilot | IMU tilt > 15° for 0.5 s → stop |
| Driver takes priority | console | any drive key cancels the autopilot |
| Command timeout | diff_drive_controller | wheels stop if commands stop for 0.5 s |

---

## 9. Using Halo

### Keyboard console — `ros2 run bay_pusher spidey_console`

| Keys | Action |
|---|---|
| `W A S D` / arrows (hold) | drive; let go to stop. `Q`/`E` curve, `space` stop, `+`/`-` gear |
| `C` | cage the small sphere or cylinder |
| `B` | cage the large sphere (with wings and tips) |
| `R` / `T` | release / tuck the boom in |
| `1` `2` `3` | autopilot: deliver the small sphere / large sphere / cylinder |
| `4` | autopilot: deliver all three |
| `5` / `0` | drive to the bay entrance / back home |
| `X` | test: shuffle the objects (the world's spawner) |
| `Z` | test: restart — objects back, cage in, drive home |

The status line shows the gear, what is **ACTIVE** (the held drive key, the autopilot job, the caging creep or
`stopped`), the robot's real speed from `/odom`, the last key pressed, the cage state with the cargo check, and
the autopilot state.

### RViz

- **2D Goal Pose:** click and drag on the floor; Halo drives there and faces the arrow.
- **Publish Point** on an object marker: Halo collects that object and delivers it.
- Displays: robot model, LiDAR, SLAM map, camera with detection boxes, detected and remembered objects
  (including the one in the cage).

### From the command line

```bash
ros2 topic pub --once /web_cage/command std_msgs/msg/String "{data: cage_large}"
ros2 topic pub --once /autopilot/command std_msgs/msg/String "{data: deliver_all}"
ros2 topic echo /autopilot/state
```

---

## 10. Testing and tools

```bash
cd ~/ros2_ws/src/PDE4430-Pushbot-for-Mobile-Robotics
python3 -m pytest test -q          # 108 tests, no ROS or Gazebo needed
```

- `test_cage.py`: cage geometry and clearances, cage step order (pull-in, stalls, walls, release), wings and tips,
  blocked wings, console keys.
- `test_vision.py`: detection on synthetic camera images, including the light camera.
- `test_autopilot.py`: every behaviour in a simulated copy of the arena, with the real wall, pillar and bay
  positions, a fake camera, a LiDAR with occlusion, rolling spheres and contact pushing. Covers random layouts,
  cargo loss, false alarms, refused releases, interrupted deliveries and the bay estimate.
- `tools/check_footprint.py <urdf>`: folded footprint and every cage clearance, with a top-view drawing.
- `tools/check_stability.py <urdf>`: centre of mass against the support polygon.

---

## 11. Simulation speed

On the development laptop Gazebo ran at **20–40 % real-time factor**. Diagnosis:

- `glxinfo -B` reported **`llvmpipe`**: under WSL2 the graphics were drawn by the CPU, not the GPU.
- `htop` showed all 12 cores busy, with the Gazebo window and RViz each running a dozen software-rendering
  threads, while Gazebo's physics used about half a core.

So the limit was rendering on the CPU, not the robot's physics (all collision shapes are simple boxes, cylinders
and spheres) or the code. Physics runs at a fixed 1 ms step whatever the real-time factor, so results are the
same; runs just take longer. Minimising the Gazebo window, `headless:=true` and closing other programs help; on a
machine with working GPU acceleration the same code runs much faster.

---

## 12. Known limitations

- **Shuffling mid-run (`X`):** SLAM keeps the large sphere and cylinder on its map at their old positions, so the
  pose and bay estimate can drift after a shuffle. Halo then refuses to release outside the bay. A fresh launch
  (`layout:=random` for a new layout) is the reliable way to test other layouts.
- **Boxed-in layouts:** some random layouts trap the large sphere between pillars; a global path planner would be
  needed for those.
- **`camera_lite:=true`:** faster, but its coarser estimates can make the net land on the large sphere, so the
  normal camera is used for all runs.
- **LiDAR cargo dropouts:** the LiDAR occasionally loses a caged sphere while turning; the camera now covers this
  (`OK (camera)`), but the cause isn't fully understood.
- **Large sphere escapes ("phasing"):** in Gazebo the large sphere could appear to pass straight through the cage.
  Frame-by-frame study of recordings found real causes behind it rather than true tunnelling: the sphere pushing a
  weak wing open while the robot turned on the spot (wings strengthened from 4 to 8 N·m, tips from 2 to 6 N·m),
  the robot opening its own cage after a LiDAR false alarm (now needs the camera to agree), and a wing stopping
  short against an off-centre sphere (now keeps pushing). Thicker and taller collision plates were added as well.
  Escapes are now rare, but can still happen, usually during sharp turns.
- **Simulation speed under WSL2:** Gazebo ran at only 20–40 % real-time factor and rarely higher, however the
  settings were tuned. WSL2 drew all graphics on the CPU (`llvmpipe`), and the full system runs many processes at
  once: Gazebo's physics server and its 3D window, RViz, SLAM Toolbox, the ros_gz bridge, the controllers and
  five Python nodes. `htop` showed all 12 cores at 65–70 % with a load average of 14–18, more work than the
  cores could keep up with. Closing RViz, minimising Gazebo or a lighter camera only helped a little; a machine
  with GPU acceleration in WSL, or native Ubuntu, would be needed for real-time speed (see §11).
- **Decorative web line:** the thin rod on top of the net and the sleeve under the boom tip are decoration. When the
  net is fully lowered a gap shows between them; the net itself hangs from a sliding joint, so this has no effect.

---

## 13. Development history

| Stage | What changed | Why |
|---|---|---|
| Early designs | tall robot with a flat gate, then a lighter "Lite" design | the sphere escaped round a flat gate; the tall robot tipped |
| SLAM and autopilot | SLAM pose, camera detection, cargo check, look-out search, home/bay commands | autonomy |
| Pull-in cage | net drops beyond the object and pulls it in | the net used to land on objects |
| Side wings | wings close round the large sphere | it rolled out of the sides |
| Line-up and parking | approach from behind the sphere, parking lanes in the bay | fewer corrections, nothing blocking |
| Console tools | shuffle/restart keys, real speed, active-key display | testing and monitoring |
| Wing tips | ring round the front of the sphere | a 60° gap was left on each side |
| Collision robustness | 3 cm collision plates, 0.50 m collision height | the sphere could pop through or over thin plates |
| Delivery records | recorded once confirmed; large sphere only if seen; re-requests allowed | wrong "already delivered" states |
| Gentle carrying | turns capped and eased with the large sphere | sudden turns threw it |
| Cargo check | lost only when LiDAR **and** camera agree | a LiDAR false alarm made the robot open the cage |
| Stronger wings | 8 N·m wings, 6 N·m tips; blocked wings tell sphere from wall | the sphere pushed a wing open while turning |

The full step-by-step record is in `docs/step_by_step.md`.

---

## 14. Git repository and workflow

**Repository:** <https://github.com/aksran31/PDE4430-Pushbot-for-Mobile-Robotics>

- **One commit per logical change.** Each file or feature is committed separately with a message saying what
  changed and why (for example, the URDF change, the controller change and its tests are separate commits), so
  the history reads as the project's development log.
- **Tagged milestones.** Working versions are tagged (`v6`, `v7`) so any of them can be checked out and run again.
- **Recovering a working version.** When a change made things worse, the last good commit was restored and the
  useful fixes re-applied on top of it (for example, returning to commit `e28eb97` and re-adding the software
  fixes made after it).
- **Tests with each version.** The test suite (`python3 -m pytest test -q`) was run when installing each new
  version, so broken changes were caught before testing them in Gazebo.

```bash
git log --oneline            # the development history
git tag                      # tagged milestones
git checkout v7              # run an earlier version
```

---

## 15. Use of AI tools

This project was developed with substantial help from **Claude** (Anthropic), an AI assistant, used throughout
in an iterative loop.

**What Claude did**

- Proposed the caging design (pull-in net, wings, wing tips) and wrote most of the code: the URDF, the ROS nodes,
  the autopilot state machines, the vision pipeline, the console and the test suite.
- Diagnosed problems from my screenshots, logs and screen recordings of Gazebo runs, for example finding that the
  robot was opening its own cage after a LiDAR false alarm, and that the sphere could push a wing open while the
  robot turned.
- Wrote and checked the supporting tools (footprint and stability checks) and drafted this README.

**What I did**

- Set the requirements and design direction, chose between the options proposed, and decided which changes to
  keep or roll back (for example, returning to commit `e28eb97` when later changes made the large sphere less
  reliable).
- Ran and tested every version in Gazebo, recorded the runs and reported what went wrong, which drove each fix.
- Diagnosed the simulation-speed problem on my machine with `glxinfo` and `htop`.
- Managed the repository: reviewing changes, committing them as separate logical parts and tagging milestones.

**How the results were checked**

Every change was tested in the Gazebo simulation, and the code is covered by 108 automated tests that run
without ROS. I have reviewed the code and can explain how each part works.

<!-- Edit this section so it matches exactly what you did and your university's AI-use policy. -->

---

## 16. References

- **PDE4430 Pushbot course repository** — <https://github.com/sameerkishore/pde4430-pushbot>. The Gazebo-block
  course material for PDE4430 (ROS 2 Jazzy, Gazebo Harmonic): a differential-drive robot description, the
  Gazebo bridge setup and SLAM configuration. Referred to while setting up the robot description, the Gazebo
  bridge and SLAM.
- **Assessment world** — <https://github.com/sameerkishore/ros2_assessment_world>. Provides the `assessment_bay`
  package: the arena, loading bay, obstacles, the three objects and their spawner. Halo launches into this world
  unchanged; its object spawner is what the `X` shuffle and `Z` restart keys call. Its ground-truth
  `bay_checker` is not used by Halo.
- ROS 2 Jazzy, Gazebo Harmonic, ros2_control, ros_gz_bridge, slam_toolbox and RViz documentation.


# Building Webslinger step by step (Windows + WSL)

Each step ends with something you can **see working** and **one git commit**. That gives you the
"regular commits, separated into logical parts" the brief marks.

| Step | What you build | You can see |
|---|---|---|
| 0 | One working copy inside WSL, opened from VS Code | `code .` opens the repo, `git push` works |
| **1** | **Robot model (URDF): body, V cradle, boom, drop gate, sensors** | **Robot in RViz, sliders move the boom and gate, footprint check PASS** |
| 2 | Gazebo + ros2_control: driving + cage joints, LiDAR, camera | Robot on the start pad, drives with the keyboard |
| 3 | Cage node (`cage_small / cage_large / release / stow`) + keyboard console | Cage the big sphere by hand and carry it into the bay (**minimum pass**) |
| 4 | Camera perception + **autopilot** (keys 1 / 2 / 3 / 4) | Robot finds, cages and delivers objects by itself (**excellent**) |
| 5 | SLAM map of the arena (slam_toolbox, as in Session 2) | `maps/assessment_bay.pgm` |
| 6 | Save every version in git (tags) | `git checkout v2-lite` etc. |
| 6 | README, architecture, rqt_graph, video | Submission |

---

## Design history: v1 → Lite → v3 (what testing taught us)

Put this in your report and video: design changes driven by tests are evidence for the *Approach* marks.

| Version | Idea | What testing in Gazebo showed |
|---|---|---|
| **v1** (branch `backup/tall-webslinger`) | V cradle + 2-stage boom at 0.86 m + **flat** drop gate; cages all three | Tipped over: a 0.2 m object wedged between the V and a wheel, both casters were on the centre line, and the 60 N gate could lever the robot up when it landed on a sphere. The big sphere (0.60 m) rolled out **round the edge** of the 0.36 m flat gate on turns |
| **Lite** (git history) | Low single boom; big sphere only pushed | Stable, but the big sphere couldn't be caged, and pushing it meant lining up perfectly |
| **v3** (tag `v3-web-net`) | v1's tall boom, plus every stability fix, plus a **V-shaped "web net"** gate; autopilot fetch + deliver | The cage held, but: the bay estimate could creep away (objects left between pillars), the autopilot pushed the cylinder instead of caging it, fast turns flung the big sphere out, and there was no way to notice an empty cage |
| **v4** (tag `v4`) | v3, plus SLAM pose, anchored bay, LiDAR seat check, cargo check with re-fetch, look-out search, home / bay commands, faster | Still tipped once (net pressing on a cylinder); the bay was still sometimes missed |
| **v5** (tag `v5`) | **pull-in cage**, **LiDAR bay detection** + never release without walls on both sides, **IMU tilt guard** | Spheres sometimes rolled back out after release and were counted as delivered; a small sphere against a wall could not be caged |
| **v6** (tag `v6`) | **check after every delivery** (camera must see it inside the bay, else go back for it), **wall approach** (object against a wall: come in along the wall), corners reported | - |
| **v7** (tag `v7`) | **click in RViz** (drive there / deliver that object); faster where it is safe (searching, driving empty, backing out); **turning with cargo** only checks where the cage swings + **stall watchdog** (v6 froze in a corner) | The big sphere could still slide out sideways while being carried |
| **v8** (now) | **side web wings**: two hinged flaps close round the big sphere's sides after `B`; never drops the net on an off-centre object; wider front casters (tip-over margin 6.6 → 12.5 cm); big sphere picked up facing the bay, let go only in the bay; net eased off before it lifts; the LiDAR overrules a misjudged camera 'fell out' | see Step 4 |

Stability fixes kept from the testing: cheek plates close the V/wheel pocket; front casters sit at the corners; a 4 kg
chassis keeps the centre of mass low; the gate is limited to 10 N (it can't lift the robot); the robot creeps forward
while caging, so a rolling sphere stays in the V.

---

## Step 0 - one copy of the code, inside WSL

**Why you keep switching now:** the repo lives on Windows (`C:\...`), but ROS runs in Ubuntu.
Fix: keep the repo **inside Ubuntu** and let VS Code open it there. VS Code's *WSL* extension runs a
small server inside Ubuntu, so the editor window is on Windows but every file, terminal and git command is in Linux.

### Getting the repo into Ubuntu

**Important:** `git clone` only copies what has been **committed**. Your GitHub repo has one commit, with
empty placeholder files. Any code that sits in the Windows folder without being committed will **not** come along
with either method below. That is fine here, because Step 1 starts the robot from scratch.

**Option A (simplest): clone straight from GitHub inside Ubuntu**

```bash
# --- in the Ubuntu (WSL) terminal ---
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/aksran31/PDE4430-Pushbot-for-Mobile-Robotics.git
```

**Option B: clone the folder you already cloned on Windows** (works with no internet). Git accepts a folder path
as well as a URL, and Ubuntu sees your C: drive at `/mnt/c/`:

```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone /mnt/c/Users/<you>/Documents/PDE4430-Pushbot-for-Mobile-Robotics
#   "detected dubious ownership"?  Windows files look like they belong to another user. Allow that one
#   folder, then run the clone again:
git config --global --add safe.directory /mnt/c/Users/<you>/Documents/PDE4430-Pushbot-for-Mobile-Robotics

# the copy's "origin" now points at the Windows folder; point it at GitHub instead
cd PDE4430-Pushbot-for-Mobile-Robotics
git remote set-url origin https://github.com/aksran31/PDE4430-Pushbot-for-Mobile-Robotics.git
```

**Then, either way:**

```bash
cd ~/ros2_ws/src/PDE4430-Pushbot-for-Mobile-Robotics
git remote -v                       # check: both lines show github.com

# 3. let Linux git use the Windows login you already have (Git Credential Manager)
git config --global credential.helper "/mnt/c/Program\ Files/Git/mingw64/bin/git-credential-manager.exe"
git config --global user.name  "Your Name"
git config --global user.email "you@example.com"
git config --global core.autocrlf input      # never write Windows CRLF line endings
git pull                                     # first contact with GitHub: a login window may pop up

# 4. the coursework world, next to your package (the same trick works if you cloned it on Windows)
cd ~/ros2_ws/src
git clone https://github.com/sameerkishore/ros2_assessment_world.git

# 5. open the repo in VS Code from Ubuntu
cd ~/ros2_ws/src/PDE4430-Pushbot-for-Mobile-Robotics
code .
```

`code .` installs the VS Code server the first time (needs the **WSL** extension on Windows). The window
title then says `[WSL: Ubuntu]`. From now on, edit, build, run and commit all happen here. Stop using the Windows copy
(or delete it once a push from WSL has worked), so you never have two copies that disagree.

> Do not build inside `/mnt/c/...`: it is slow and Linux file permissions break there. `~/ros2_ws` is a real Linux folder.

---

## Step 1 - the robot model

### The idea

A **URDF** describes a robot as **links** (rigid parts with a shape, a mass and inertia) joined by **joints**
(fixed, continuous = wheels, prismatic = slides, revolute = hinges). **xacro** is a macro language on top of it.
Properties like `wheel_r` and macros like `wheel side="left"` get expanded into plain URDF, so one number change
updates the whole robot.

```
base_footprint (on the floor)
└── base_link (on the wheel axle, 0.05 m up)
    ├── chassis_link            fixed       blue/red body
    ├── left/right_wheel_link   continuous  drive wheels
    ├── front/rear_caster_link  fixed       frictionless balls
    ├── cradle_link             fixed       black V "web" pocket, plates 0.04 - 0.34 m high
    ├── mast_link               fixed       red mast + top rail
    ├── lidar_link              fixed       scan plane 0.37 m (above cradle and gate tops)
    ├── camera_link             fixed       the "eyes", pitched 0.4 rad down
    └── boom_1_link             PRISMATIC x  0 .. 0.32 m   (boom stage 1)
        └── boom_2_link         PRISMATIC x  0 .. 0.32 m   (boom stage 2)
            └── gate_link       PRISMATIC -z 0 .. 0.64 m   (V-shaped "web net" on the web line)
```

**Why this shape works for all three objects**

* The V arms meet at 134 deg. A round object pushed into a V slides to the middle: the small sphere and the cylinder sit
  at x = 0.25 m, and the large sphere rests on both arms at x = 0.47 m (its centre stays on the robot's centre line).
* Plates from 0.04 to 0.34 m touch the small sphere at its equator (0.10 m), the large one at its equator (0.30 m),
  and the cylinder along a line whose middle is about 0.19 m high, which is under its 0.20 m centre of mass, so it slides and does not tip.
* The boom (0.86 m up, above the 0.60 m sphere) slides the **V-shaped net** out over the object, and the net
  drops in front of it: to the big sphere's equator (0.30 m), or low (0.10 m) for the small sphere and the cylinder.
  The object is then trapped between the cradle V and the net V (a **caging grasp**). Nothing squeezes and nothing attaches.

**Size (the 0.5 m rule).** With every joint at 0 (= how Gazebo spawns it) the robot is 0.43 m long and 0.46 m wide,
and it sits inside the pad with at least 2 cm to spare on every side. The boom and gate only extend after spawning,
which the world README allows ("Parts may fold out after spawning").

### Files in this step

| File | What it is |
|---|---|
| `urdf/webslinger.urdf.xacro` | the robot. All sizes are properties at the top |
| `urdf/inertial_macros.xacro` | mass/inertia formulas for box, cylinder and sphere (Gazebo needs them in step 2) |
| `launch/display.launch.py` | robot_state_publisher + joint slider GUI + RViz |
| `config/display.rviz` | RViz layout: grid of 0.5 m cells (= the start pad), robot, TF |
| `tools/check_footprint.py` | measures the robot from the URDF and checks the 0.5 m pad and the cage poses |
| `package.xml` | new dependencies `joint_state_publisher(_gui)` and `rviz2`; removed `gazebo_ros` (that is Gazebo *Classic*, which does not exist on Jazzy) |
| `.gitattributes` | forces Linux (LF) line endings, so a file saved on Windows still runs in WSL |

The empty `urdf/bay_pusher.urdf.xacro` is deleted (`git rm`). The other empty placeholders get filled in later steps.
`setup.py` needs no change: it already installs `launch/*.launch.py`, `urdf/*` and `config/*`.

### Commands (WSL)

```bash
sudo apt install ros-jazzy-joint-state-publisher-gui ros-jazzy-xacro    # once

cd ~/ros2_ws
colcon build --symlink-install --packages-select bay_pusher
source install/setup.bash
ros2 launch bay_pusher display.launch.py
```

What happens, line by line:

* `colcon build` copies (with `--symlink-install`: links) your launch, urdf and config files into
  `~/ros2_ws/install/bay_pusher/share/bay_pusher/`. That is where `get_package_share_directory` and
  `$(find bay_pusher)` look. **New or renamed files only show up after a build.**
* `source install/setup.bash` tells this terminal where your package is. Do it in **every new terminal**
  (or add `source ~/ros2_ws/install/setup.bash` to `~/.bashrc`).
* `ros2 launch` starts three programs:
  1. **robot_state_publisher** gets the URDF (the launch file runs `xacro` on it first) and publishes
     `/robot_description` plus the transform of every link on `/tf` and `/tf_static`.
  2. **joint_state_publisher_gui** opens a window with sliders for the 5 moving joints and publishes `/joint_states`.
  3. **rviz2** draws it all.

### Things to try (and why)

```bash
# 1. Slide boom_1_joint and boom_2_joint to the same value, then drop gate_joint. The net goes out and down.

# 2. See the data behind it (second terminal, source first):
ros2 topic list                       # /joint_states /robot_description /tf /tf_static
ros2 topic echo /joint_states         # move a slider, watch the numbers change
ros2 run tf2_ros tf2_echo base_footprint gate_link   # where the gate is, live

# 3. Draw the frame tree to a PDF
ros2 run tf2_tools view_frames        # writes frames_<date>.pdf in the current folder

# 4. Prove the size rule (needs only python3 + numpy + matplotlib)
cd ~/ros2_ws/src/PDE4430-Pushbot-for-Mobile-Robotics
xacro urdf/webslinger.urdf.xacro > /tmp/webslinger.urdf
python3 tools/check_footprint.py /tmp/webslinger.urdf --draw images/step1_footprint.png
```

Expected output of the check:

```
STOWED footprint: x -0.200 .. +0.229  (0.429 m)   y -0.230 .. +0.230  (0.459 m)   height 1.10 m
  margin to the 0.5 m pad edges: front 0.021  back 0.050  left 0.020  right 0.020   -> PASS
  small_sphere  ... boom reach 0.185  gate drop 0.620 | gap raised +0.451  lowered +0.012 -> PASS
  cylinder      ... boom reach 0.185  gate drop 0.620 | gap raised +0.240  lowered +0.012 -> PASS
  large_sphere  ... boom reach 0.603  gate drop 0.420 | gap raised +0.160  lowered +0.011 -> PASS
RESULT: PASS
```

So the stowed robot fits the pad, the raised net clears every object, and the lowered net sits about 1 cm from
each one on all three of its plates, which is a cage that never squeezes. Change any size in the xacro and run this again before you commit.

### Commit

```bash
git rm urdf/bay_pusher.urdf.xacro                 # the empty placeholder
git add urdf/webslinger.urdf.xacro urdf/inertial_macros.xacro launch/display.launch.py config/display.rviz \
        tools/check_footprint.py images/step1_footprint.png docs/step_by_step.md package.xml .gitattributes
git status                                        # read it: only the files above should be listed
git commit -m "Add Webslinger robot model: V cradle, telescoping boom, drop gate, footprint check"
git push
```

### If something goes wrong

| Symptom | Cause / fix |
|---|---|
| `package 'bay_pusher' not found` | `source install/setup.bash` in this terminal (or the build failed: read its output) |
| `file .../webslinger.urdf.xacro not found` | you did not rebuild after adding the file |
| RViz shows no robot, "No transform from ..." | the slider window is not running: install `ros-jazzy-joint-state-publisher-gui` |
| RViz window black or flickering in WSL | `export LIBGL_ALWAYS_SOFTWARE=1` then launch again |
| xacro error with a line number | a typo in the xacro: the message names the property or tag |

---

## Step 2 - Gazebo, driving and the cage joints (ros2_control)

### The idea

RViz only **draws** the robot. Gazebo **simulates** it: gravity, contacts, friction, motors and sensors.
Like the course PushBot, Webslinger's motors are driven through **ros2_control**:

```
   you / later your nodes                          inside Gazebo
 ─────────────────────────                  ─────────────────────────────────────────────
  /cmd_vel (TwistStamped) ──► diff_drive_controller ──► left/right_wheel_joint  (velocity)
                              │ wheel encoders ──► /odom + TF odom→base_footprint
  /cage_controller/commands ──► cage_controller ──► boom, gate                (position)
  (Float64MultiArray)
                              joint_state_broadcaster ──► /joint_states ──► robot_state_publisher ──► TF
  LiDAR, camera (Gazebo sensors) ──► ros_gz_bridge ──► /scan, /camera/image, /camera/camera_info, /clock
```

* **controller_manager** runs *inside* Gazebo (the `gz_ros2_control` plugin in `webslinger.gazebo.xacro`) and reads
  `config/controllers.yaml`.
* The `<ros2_control>` block lists each joint and what can be **commanded** (wheels: velocity, cage: position)
  and what is **read back** (position, velocity).
* **Controllers** are plug-ins that turn a ROS message into joint commands. `diff_drive_controller` does the wheel
  maths (wheel_separation 0.40 m, wheel_radius 0.05 m: these **must** match the URDF). `cage_controller`
  (a `JointGroupPositionController`) takes 2 numbers: `[boom, gate]` in metres.
* **ros_gz_bridge** copies the clock and sensor topics from Gazebo's own transport to ROS. The objects' ground-truth
  pose topics are **not** bridged, because rule 1 says the robot must not use them.
* `use_sim_time: True` on every node makes them use Gazebo's clock instead of the PC clock.

### Files in this step

| File | What it is |
|---|---|
| `urdf/webslinger.gazebo.xacro` | ros2_control joints, gz_ros2_control plugin, friction, LiDAR + camera |
| `urdf/webslinger.urdf.xacro` | now includes the file above, and adds `camera_optical_link` |
| `config/controllers.yaml` | joint_state_broadcaster, diff_drive_controller, cage_controller |
| `config/bridge.yaml` | clock, `/scan`, `/camera/image`, `/camera/camera_info` |
| `launch/simulation.launch.py` | world + robot on the start pad + controllers + bridge + RViz |
| `config/sim.rviz` | RViz with robot, laser scan and camera image |
| `package.xml` | simulation dependencies |

### Commands (WSL)

```bash
# once: Gazebo <-> ROS packages, ros2_control controllers, keyboard teleop
sudo apt install ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-ros2-controllers \
                 ros-jazzy-teleop-twist-keyboard

cd ~/ros2_ws
colcon build --symlink-install          # builds bay_pusher AND assessment_bay (the world)
source install/setup.bash
ros2 launch bay_pusher simulation.launch.py
```

The Gazebo window opens with the arena. About 5 s later the objects appear and Webslinger is on the light-blue pad,
facing the bay. In the terminal, wait for three lines like
`Configured and activated joint_state_broadcaster` / `diff_drive_controller` / `cage_controller`.

**Drive it** (second terminal, `source ~/ros2_ws/install/setup.bash` first):

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true
```

`i` forward, `,` back, `j`/`l` turn, `k` stop. Press `z` a few times first to slow down. Keep that terminal selected
while you type. (`stamped:=true` because Jazzy's diff_drive_controller expects `TwistStamped`.)

**Move the cage by hand** (third terminal). The 3 numbers are `[boom_1, boom_2, gate]`. Both boom stages always get the same value.

```bash
# stowed (spawn pose)
ros2 topic pub --once /cage_controller/commands std_msgs/msg/Float64MultiArray "{data: [0.0, 0.0, 0.0]}"

# LARGE sphere: 1) boom out, net still UP     2) then drop the net to the sphere's equator
ros2 topic pub --once /cage_controller/commands std_msgs/msg/Float64MultiArray "{data: [0.3013, 0.3013, 0.0]}"
ros2 topic pub --once /cage_controller/commands std_msgs/msg/Float64MultiArray "{data: [0.3013, 0.3013, 0.42]}"

# SMALL sphere or CYLINDER: 1) short reach, net up   2) net down low
ros2 topic pub --once /cage_controller/commands std_msgs/msg/Float64MultiArray "{data: [0.0925, 0.0925, 0.0]}"
ros2 topic pub --once /cage_controller/commands std_msgs/msg/Float64MultiArray "{data: [0.0925, 0.0925, 0.62]}"

# release: lift the net (then reverse away)
ros2 topic pub --once /cage_controller/commands std_msgs/msg/Float64MultiArray "{data: [0.3013, 0.3013, 0.0]}"
```

Always send it in **two** commands: boom first, gate second. The controller moves all three joints at the same
time, so a single `[0.3013, 0.3013, 0.42]` from stowed would drop the gate *while* the boom is still sliding, and the gate
would land on top of the sphere. Step 3's cage node does this sequencing for you.

**First real test (this is the minimum pass, so film it):** drive into the large sphere until it sits in the V,
send the two large-sphere commands, drive to the bay opening and through it, then lift the gate and reverse out.
The route is in Step 3 below. Step 3 also replaces these long commands with single keys.

### Look inside (worth knowing for the video and the documentation)

```bash
ros2 control list_controllers              # 3 controllers, all "active"
ros2 control list_hardware_interfaces      # wheel .../velocity and boom/gate .../position [claimed]
ros2 topic list                            # /cmd_vel /odom /scan /camera/image /joint_states /tf ...
ros2 topic echo /odom --field pose.pose.position    # moves as you drive
ros2 topic hz /scan                        # about 10 Hz
rqt_graph                                  # the node/topic diagram for your README
gz topic -l                                # Gazebo's own topics (the bridge copies some of them)
```

### Commit

```bash
git add urdf/ config/ launch/simulation.launch.py package.xml docs/step_by_step.md
git status
git commit -m "Simulate Webslinger in assessment_bay: ros2_control drive + cage, LiDAR, camera, bridge"
git push
```

### If something goes wrong

| Symptom | Cause / fix |
|---|---|
| `package 'assessment_bay' not found` | the world repo must be in `~/ros2_ws/src` and built (`colcon build` without `--packages-select`) |
| Gazebo black / flickering / crashes in WSL | keep the default `render_engine:=ogre`; still bad: `export LIBGL_ALWAYS_SOFTWARE=1` before launching (slower but works) |
| `Could not contact service /controller_manager/...` | the robot was not spawned (read the `create` lines above), or the gz_ros2_control package is missing |
| Robot does not move with teleop | forgot `-p stamped:=true`, or the teleop terminal is not the selected window |
| Robot drives backwards / spins | wheel_separation / wheel_radius in controllers.yaml must match the URDF |
| `/scan` or camera empty in RViz | `ros2 topic hz /scan`: if nothing arrives, the bridge is not running or the topic names differ (`gz topic -l`) |
| Everything is very slow | normal for WSL + software rendering. Close RViz (`rviz:=false`) when you only need Gazebo |

---

## Step 3 - the web cage node and the keyboard console

### The idea

In step 2 you worked the cage by typing raw joint numbers, and you had to remember to send the boom *before* the
gate. Step 3 puts that knowledge into code:

```
 spidey_console ──/web_cage/command (String)──► web_cage ──/cage_controller/commands──► cage_controller
   (your keys)  ◄──/web_cage/state (String)────    │      (Float64MultiArray)           (ros2_control)
       │                                           ▲
       └──/cmd_vel (TwistStamped)──► diff_drive_controller     /joint_states (where the joints really are)
```

* **`web_cage`** turns one word (`cage_small`, `cage_large`, `release`, `stow`) into **ordered steps** and only
  starts a step when `/joint_states` shows the previous one has been reached:
  `cage_large` = net up → boom out → net down in front of the sphere.
* **Safety checks** in the same node:
  * The gate **never presses on an object**. If it stops moving on the way down (the object isn't fully in the V, so the
    gate lands on top of it), it goes straight back up and the state says `BLOCKED`.
  * If any joint stalls or a step takes longer than 10 s, it holds still and reports `STUCK`.
  * Commands are refused until joint states arrive.
* **`spidey_console`**: one terminal for everything, game-style WASD: **hold** a key to move, let go to stop.
  A single tap is a short nudge, and the *slow* gear (0.08 m/s) is for lining up and seating objects.
  Both help with the small, precise corrections the Performance mark counts.
* The numbers (how far out and how far down for each object) are worked out in `cage_geometry.py` from the robot's
  dimensions, not typed in by hand. The tests check them against the same poses `check_footprint.py` measured on the URDF.

### Files in this step

| File | What it is |
|---|---|
| `bay_pusher/cage_geometry.py` | V seat position, boom reach and gate drop for each object (pure Python) |
| `bay_pusher/cage_sequencer.py` | step order + stall / timeout / blocked-gate checks (pure Python) |
| `bay_pusher/web_cage_node.py` | the ROS node around the sequencer |
| `bay_pusher/console_keys.py` | hold-to-drive WASD, gears, cage keys (pure Python) |
| `bay_pusher/spidey_console.py` | the keyboard console node |
| `test/test_cage.py` | 15 tests, including a fake cage that checks the step order and the BLOCKED/STUCK cases |
| `setup.py` | new programs `web_cage` and `spidey_console` (the empty `main.py` entry point is gone) |
| `launch/simulation.launch.py` | now also starts `web_cage` |

Keeping the logic in plain-Python files with no ROS imports is deliberate: you can test it in a second with
`pytest`, without starting Gazebo. Mention this in the Implementation part of your report (modularity, testing).

### Commands (WSL)

```bash
cd ~/ros2_ws/src/PDE4430-Pushbot-for-Mobile-Robotics
unzip -o /mnt/c/Users/aksra/Downloads/step3_webslinger.zip
python3 -m pytest test/ -v                 # 99 passed  (sudo apt install python3-pytest if missing)

cd ~/ros2_ws && colcon build --symlink-install
ros2 launch bay_pusher simulation.launch.py
```

Second terminal (it must be its own terminal, because it reads your key presses):

```bash
ros2 run bay_pusher spidey_console
```

```
 WEBSLINGER CONSOLE
 DRIVE  (hold to move, let go to stop)
   W / up     forward    S / down   back
   A / left   turn left  D / right  turn right
   Q / E      curve forward-left / right
   space      stop now   + / -      gear
 WEB CAGE
   C  cage small sphere / cylinder } creeps
   B  cage BIG sphere              } forward
   R  release (net up)     T  tuck (boom in)
 AUTOPILOT (find, cage, deliver to the bay)
   1 small sphere  2 big sphere  3 cylinder
   4 all three     5 go to bay   0 go home
   drive key / space = stop the autopilot
 Ctrl+C  quit (stops the robot)
```

While the big sphere is caged, the console caps the turn rate (0.45 rad/s): faster turns can fling it out.
The cage line also shows the **cargo check**: `[cargo OK large_sphere]`, or `[!! CAGE EMPTY - object lost !!]`.

How "hold to move" works in a terminal: the terminal only reports key *presses*, but a held key auto-repeats
(first repeat after about 0.5 s). The console keeps moving while presses keep arriving and stops 0.6 s after the
last one. If the robot stutters while you hold a key, your keyboard's repeat delay is longer than that:
`ros2 run bay_pusher spidey_console --ros-args -p hold_timeout:=0.9`.

### Caging an object by hand

```
 approach (cage tucked)      seat it in the V        press C / B: robot creeps, net closes     carry, then R
        ┌───┐                     ┌───┐              ┌───┐ ═══ boom ═══╗                  net up,
   ●    │ V │  →  slow, in  →     │ V●│  →  net up →  │ V●│ boom out →  ║ net drops    →   reverse away
        └───┘                     └───┘              └───┘             ▼ in front
```
1. **Approach** in the *normal* gear with the cage tucked (spawn pose).
2. **Seat**: switch to *slow* (`-`), line the object up with the middle of the V, and hold `W` until it touches
   **both** arms. A round object rolls to the centre by itself.
3. **Cage**: press `B` (big sphere) or `C` (small sphere / cylinder) and let the robot stand still. The console goes
   `raising net → extending boom → dropping net → pulling in → CAGED_… | done`: the net goes out past the object,
   drops onto clear floor, and pulls the object snugly into the V.
4. **Carry**: now you can turn and drive. Turn gently (normal gear).
5. **Release** inside the bay: `R` (net up), then hold `S` to back out. `T` tucks the cage for the next object.

If you get `BLOCKED`, the object wasn't fully in the V and the net landed on it. The net has already lifted
itself. Back off a little, push in again, press `B`/`C` again.

Where the objects start (fixed layout, world frame): **big sphere (2.2, 0)**, **small sphere (-2.2, -1.5)**,
**cylinder (-2.5, 2.5)**. The pad is at (0, -2.6) facing north, and the **bay opening is straight ahead at (0, 1.6)**.

**Parking in the bay** (it's only 1.0 m x 1.2 m): deliver the **big sphere first** and park it at the back. The small
ones then fit in the two front corners. The autopilot follows the same rule.

### Look inside

```bash
ros2 node list                            # /web_cage /spidey_console /controller_manager ...
ros2 topic echo /web_cage/state           # the cage's state changes
ros2 topic pub --once /web_cage/command std_msgs/msg/String "{data: cage}"   # without the console
rqt_graph                                 # now shows spidey_console -> web_cage -> cage_controller
```

### Commit

First, give git your real name and email, so GitHub links the commits to your account:

```bash
git config --global user.name "Akamksha"
git config --global user.email "akamksharanil@gmail.com"
```

Then commit:

```bash
cd ~/ros2_ws/src/PDE4430-Pushbot-for-Mobile-Robotics
git add bay_pusher/ test/test_cage.py setup.py launch/simulation.launch.py docs/step_by_step.md
git status
git commit -m "Add web_cage sequencer node with stall/blocked safety checks, spidey_console teleop, tests"
git push
```

GitHub asks for a *token*, not your account password. To stop typing it every time, use the Windows login helper
from Step 0, or `git config --global credential.helper store` (this saves the token in a plain file in your home folder).

### If something goes wrong

| Symptom | Cause / fix |
|---|---|
| `No executable found` for `web_cage` / `spidey_console` | you did not rebuild after unzipping (`colcon build`) |
| console says `waiting for /web_cage/state` | `web_cage` is not running: is it in the launch output? `ros2 node list` |
| `cage: no joint states yet` | the controllers are not active yet: wait for the three `activated` lines |
| `BLOCKED` every time | the object is not seated: drive in further; check that the sphere is touching both V arms |
| keys do nothing | the console terminal must be the selected window |
| robot stutters while a key is held | raise `hold_timeout` (see the key table above) |


---

## Step 4 - camera perception and the fetch autopilot

### The idea

Driving up to an object and seating it exactly in the middle of the V is the fiddly part by hand. Step 4 lets the
robot do it:

```
 /camera/image ──► object_detector ──/webslinger/<object> (PointStamped, robot frame)──► auto_pilot
                       │  colour blobs → 3-D position                                       │  /odom (wheel odometry)
                       └─/webslinger/debug_image, /webslinger/markers (RViz)               │  /web_cage/state
                                                                                           ▼
 spidey_console ──/autopilot/command (fetch_large | fetch_small | fetch_cylinder | cancel)──►  /cmd_vel, /web_cage/command
```

**What changed in v8: side web wings (big sphere)**

The net holds the big sphere at the front and the cradle at the back, but its **widest point is half-way between
them**, where nothing touched it. On a turn it could slide sideways and roll out between the cradle lip and the
net tip. v8 adds two flat flaps ("web wings"), hinged just outside the cradle lips:

| | |
|---|---|
| folded (spawn, small objects) | back along the robot's sides: footprint 0.429 × 0.464 m, still fits the 0.5 m pad |
| closed (after `B`) | swing forward round the sphere, 8 mm from it: a sideways slide of more than ~1 cm is stopped |
| release | open part-way (50°): 3 cm clear of the sphere, tips still 4.6 cm inside the bay walls, and behind the sphere's widest point, so backing out cannot drag it |
| height | 0.18–0.34 m: covers the sphere's equator (0.30), stays below the LiDAR's scan plane (0.37) |

* `web_cage` runs them (class `WebCage` in `cage_sequencer.py`) through a new `wing_controller`
  (`/wing_controller/commands`, two angles). `B` → cage → **close wings** → only then `CAGED_LARGE | done, side
  wings closed`, so the autopilot never drives off before the sphere is held. `R` → wings open part-way → net up.
  `T` → wings fold → boom in. `C` (small sphere / cylinder) leaves them folded.
* A wing blocked by a wall gives up after 3.5 s and the cage carries on (the state says so). The net is what cages
  the sphere; the wings only stop it sliding.
* **Tip-over beside the big sphere (fixed).** The camera showed the sphere 15° off to one side when the net came
  down: the net landed on its side and rolled the robot over. Now the camera takes a last look just before the net
  drops. If the object is more than 8 cm off-centre, the robot does not cage: it backs off 0.3 m and aims at it
  again (at most 3 times). After a blocked net it also re-aims with the camera, instead of driving straight back
  in blind. (Not in the along-the-wall approach, where the object starts off-centre on purpose.)
* **It tipped over sideways again, beside the big sphere (fixed).** `tools/check_stability.py` works out the
  centre of mass from the URDF and compares it with the wheels and casters. With the boom out round the big
  sphere, the centre of mass was only **6.6 cm** from the tipping edge: the front casters at (0.09, ±0.12) made a
  narrow nose. A ~14 N sideways push at sphere height was enough, and a wing closing against a wall pushes about
  that hard. Now the front casters sit at (0.15, ±0.17), just behind the V arms: **12.5 cm**, ~27 N. The wings'
  force is halved (2 N·m, ~7 N at the tip).
* **No fetching inside the bay.** A sighting of an object that is already inside the bay is ignored: no
  manoeuvring between three walls (where the second tip-over happened).
* **Cage closed on nothing.** After caging, the robot waits 1 s. If the camera sees the object lying *outside* the
  closed cage, it lifts the net (`UNCAGE`), backs off and re-aims. Again, only positive evidence counts.
* **Big sphere: picked up facing the bay, let go only in the bay.** The robot lines up behind the sphere facing
  a point on the bay's centre line before caging it. The LiDAR picks the first of six candidate points whose
  straight corridor is clear of pillars. So after caging it drives off straight and only turns gently once,
  near the bay. *Tried and removed:* putting the sphere down on the bay line and picking it up again facing the
  bay. In Gazebo a ball on open floor has almost no rolling resistance, so the slightest touch as the cage opened
  sent it rolling away. Now the cage only ever opens inside the bay.
* **The sphere rolled away the moment it was let go (fixed, found in a screen recording).** The straight carry
  worked: the sphere sat firmly in the cage all the way to the bay line. But as the net lifted, the sphere rolled
  off on its own, in the carry direction, with the robot standing still. The pull-in leaves the sphere squeezed
  between the net and the cradle; lifting the net let that squeeze spring out and flick it away. (This is also
  the likely cause of the earlier "rolled out of the bay".) Now `release` first moves the net ~8 cm *away* from
  the object (both boom stages out 4 cm, net still down), then lifts it. A wall in front (inside the bay) just
  stops the boom, and the net lifts from there. With the net already up, release doesn't move the boom.
* **"It fell out while being carried" - the robot had let go itself (fixed).** With the side wings closed, the
  camera sees only part of the big sphere. A smaller blob looks further away, so the camera reported it "on the
  floor, 1 m+ away" while it was still caged. The robot believed it, stowed the cage and dropped it. Now, for the
  big sphere and the cylinder, **the LiDAR has the final say**: while its cargo check says `OK` (it sees the object
  in the V), a camera sighting can't make the robot let go. The same veto covers the after-caging check. The
  wings are back to 4 N·m (~13 N at the tip, well under the ~27 N that would tip the robot).
* **Slow simulation.** Gazebo ran at ~15 % of real time in WSL (software rendering of the camera and LiDAR). The
  camera now renders 10 images/s instead of 15. The autopilot doesn't need more.
* **The big sphere went straight through the robot (fixed).** The net, wings and cradle arms had 1.2–1.5 cm thick
  collision plates. Pressed hard into one (pull-in, wings), the 1 kg ball could sink past the plate's middle, and
  the physics engine then pushed it out the *far* side ("tunnelling"). The collision plates are now 3 cm thick,
  thickened **away** from the object, so the object-side faces and all clearances are unchanged (footprint check:
  net 11–12 mm, wings 8 mm, as before). The visuals stay thin. Stowed footprint 0.429 × 0.478 m, still inside 0.5 m.
* **It circled the big sphere for minutes (fixed, from a screen recording).** While lining up behind the big sphere,
  the target point was re-aimed at every new camera sighting. In Gazebo the robot brushed the sphere going round
  it, the sphere moved, the point moved, and the robot went round again (4½ minutes in the video). The give-up
  timer was 90 *simulated* seconds, which at Gazebo's ~20 % speed is 7+ real minutes. Now:
  * the line-up point is fixed when it is planned, 1.0 m behind the sphere (more room to go round);
  * on arrival, if the camera says the sphere moved more than 20 cm, it re-plans (at most twice);
  * it gives up after 30 s and comes in directly.

  The test arena now lets the robot body push loose objects, as Gazebo does.
* **"It didn't recognise the bay" (cause found).** In the same long session SLAM had lost track of the robot's
  position: the console said `at the bay entrance` while the robot stood elsewhere. Circling and bumping a big
  sphere beside the robot (it fills the LiDAR's view and moves) is hard on SLAM. The release check did its job:
  `no bay walls beside me`, so it never let go outside the bay. **Relaunch between test runs.** `Z` drives home
  but does not reset SLAM.
* **Speed gear for the autopilot, real speed on the console.** The console's speed line used to show only what
  the *console* was commanding (0.00 whenever the autopilot drove), and `+`/`-` only changed manual driving.
  Now it shows the robot's actual speed from `/odom`, and the gear is sent to the autopilot too: ×0.6 / 1 / 1.4
  for everything done with an empty cage, capped at the wheel controller's 0.5 m/s. The last 0.35 m to an
  object and carrying stay slow in every gear. In the simulated arena, fast gear delivers all three ~19 %
  quicker, with the same reliability (26/30 random layouts). Under WSL the biggest speed-up is
  `gui:=false` (no Gazebo window; RViz still shows everything).
* **The robot parked behind the bay with the cylinder (`cannot confirm the bay walls - not releasing it`).** The
  release check worked, but the robot's idea of where the bay is was over a metre off. Two changes:
  * the LiDAR wall match may now turn the bay's direction by at most 3.4° from the map (its position was already
    capped at 0.4 m; the direction wasn't). In a test with lopsided scans the old code settled at ~2°, so
    this is insurance, not a proven cause;
  * RViz now draws where the robot thinks the bay is (`/autopilot/bay_estimate`: orange walls, yellow opening,
    arrow from the "bay entrance"). If the outline sits on the SLAM map's bay, the estimate is fine. If the SLAM
    map itself looks wrong (doubled or bent walls), SLAM lost track: relaunch.
* **The big sphere scraped off on a bay wall end, and the robot didn't notice (fixed).** The 0.6 m sphere (wings
  0.74 m) has only ~13 cm to spare on each side of the 1.0 m opening. A few cm off-centre and the wall end pushes
  it out sideways while the robot drives on, then "releases" an empty cage. Now:
  * just before the sphere reaches the opening it must be within 6 cm of the lane centre, else the robot backs
    out to the staging point and lines up again (at most twice);
  * if the LiDAR saw the big sphere / cylinder in the cage and then stops seeing it for 2 s, it has fallen out:
    the robot stops and the mission goes back for it.
* **"It doesn't know where the bay is" (several runs) - found by its shape now.** In long sessions the robot's own
  position estimate went wrong (SLAM lost track after bumping and scraping), so it carried objects to "the bay"
  in the middle of the arena, or behind it. The bay estimate itself was anchored to the map, which is no help when
  the robot doesn't know where it is on the map. Now, at the staging point, the LiDAR must see all three bay walls
  where expected. If not, the robot searches the whole scan for the bay's U shape (two parallel walls 1.1 m apart
  plus a back wall; nothing else in the arena looks like that), any position within 3.5 m and any direction,
  coarse then fine, and takes the bay from what it *sees*. No clear U → it stops: `I have lost track of where I
  am`, object still caged. Test arena with a wrong pose (0.6 m, 15°): 9 of 10 random layouts delivered, against
  0 of 10 before.
* **Rebuilt on the last version that worked (commit e28eb97), keeping only the fixes that matter.** The later
  versions had grown a check that misfired in Gazebo: "at the staging point the LiDAR must see all three bay
  walls". But a caged big sphere or cylinder blocks the LiDAR's view straight ahead (a cone of about ±18–32°),
  exactly where the bay is from there. So the robot wrongly decided it was lost and went searching. The test
  arena's LiDAR used to see *through* objects, which is why the tests never caught it. Now it returns only the
  nearest thing in each 0.5° direction, like the real sensor, and the check runs only for the small sphere
  (below the scan plane). Kept from after e28eb97:
  * shuffle / restart keys; real speed on the console; speed gear for the autopilot (empty cage only);
  * line-up behind the big sphere: fixed target, re-plan if bumped, give up after 30 s (no circling);
  * LiDAR slip detection; big sphere centred at the opening (10 cm, at most 2 re-line-ups, then carries on);
  * bay direction anchored to the map; bay outline in RViz;
  * bay-shape search when the release check fails (and at the staging point for the small sphere);
  * stricter release check: two real walls (lines ≥ 0.4 m) the bay's width apart.

  The robot model (URDF) and the cage sequencer are exactly as in e28eb97.
* **v9b: search and approach.**
  * **Not giving up too early:** a failed fetch used to skip the object for good. Now: 2 tries, then the other
    objects first, then 2 more tries (4 in all) before "not found".
  * **Already in the bay = delivered:** in one random layout the small sphere had been pushed into the bay by
    accident. The robot never fetches from inside the bay, so it searched the arena 4 times and reported it
    "not found". Seen inside the bay, it now counts as delivered.
  * **Big sphere pushed instead of caged:** a 1 kg ball keeps rolling if it is bumped. The drive-in behind it now
    keeps tracking it with the camera until 0.7 m away, creeps the last 20 cm at 5 cm/s, and no longer drives
    4 cm past the seated point on purpose. The route to the line-up point goes round the sphere via a waypoint
    1 m to the side if the straight way would pass within 0.75 m of it.
* **v10: back to e28eb97's bay logic.** In Gazebo the later bay-shape search and its extra checks could latch onto
  the wrong shape and send the robot "lining up again" away from the bay. v10 finds, enters and checks the bay
  exactly as e28eb97 did. It keeps only separate fixes: line-up without circling (fixed target, 30 s), search
  retries (2 tries, the others, 2 more) and already-in-bay = delivered, LiDAR slip detection, speed gear and
  console speed, `X`/`Z`, bay outline in RViz, the bay's direction anchored to the map, and the stricter release
  check (two real walls the bay's width apart). From the last video: with something caged, the stall rescue now
  only reverses (straight, then a gentle curve). The forward arcs and spins could shake the big sphere loose.
* **Test keys: `X` shuffle, `Z` restart** (in `spidey_console`). Both use the world's own spawner
  (`assessment_bay spawn_objects.py`), which removes the three objects and places them again. `X`: random layout
  (new seed each time, shown on the console so a layout can be repeated). `Z`: back to the fixed layout, the
  cage tucks in and the robot *drives* home (no teleporting, so SLAM keeps its map). Both tell the autopilot to
  forget where the objects were, so it has to find them again with the camera.
* **Random layouts (simulated arena, the world's own placement rules, 30 seeds):** all three objects delivered in
  26 of 30, no collisions in 29. The misses are the big sphere picked up hemmed in by pillars with no straight
  way out (seeds 15, 17, 20), and the cylinder not found once (seed 30). These need a real path planner
  (e.g. A* on the SLAM map), which is the next step.
* The angles are computed, not guessed: `cage_geometry.wing_closed_dir()` finds the angle at which the wing is 8 mm
  from the sphere, and the tests check that the swing from folded to closed never passes through the sphere.

**What changed in v7: speed, corners, slipping, and clicking in RViz**

* **Faster where it is safe.** Searching turns at 0.7 rad/s (was 0.5). Driving with an empty cage: up to
  0.45 m/s (was 0.30). Backing out of the bay: 0.30 (was 0.18). Into the bay: 0.18 (was 0.15). Two things stay
  slow on purpose, because speed there costs deliveries: the last 0.35 m to an object (0.06 m/s: a faster V knocks
  the spheres away before the net can close), and carrying (0.30 m/s, gentle turns with the big sphere).
* **Frozen in a corner (v6 bug).** To turn on the spot with an object in the cage, v6 first backed up until
  nothing at all was within the cage's reach. With a wall beside it and one behind it, it pushed backwards
  against the wall for ever ("carrying it to the bay", not moving). Now:
  * only the part of the floor the cage actually swings through counts (`turn_blocked`): turn the short way,
    else the long way, else back up if the space behind is clear, else creep forward;
  * a **stall watchdog** in every drive-to-point: told to move but not moving for 3 s, it wiggles free (an arc
    backwards, an arc forwards, a turn, away from the nearest obstacle) and shows `stuck: wiggling free`.
* **Tried and removed: re-seating a sliding sphere.** A test version watched the caged big sphere / cylinder
  with the LiDAR and re-caged it if it seemed to slide sideways. In Gazebo it made things worse. Re-caging has to
  lift the net, which is exactly when an object escapes. And when the cylinder is parked near a bay side wall,
  the wall came into the LiDAR window and looked like "the cylinder slid", so the net opened inside the bay. Lesson:
  a check that can fire falsely must not trigger an action that lets go of the object.

* **"It let go of the small sphere for no reason" (fixed).** The small sphere's cargo check uses the camera,
  but the camera looks over the V cradle (0.34 m tall) at a sphere only 0.2 m tall, so most of the time it
  can't see it. v4–v7 treated "not seen for 1.5 s" as "lost" and stowed the net to go back for it, which dropped
  a sphere that was still there. The tall cylinder is visible above the cradle, which is why it was delivered
  fine. Now **a failed check never makes the robot let go**. The cargo line only says `NOT SEEN`, as
  information. Only the camera seeing the object lying **away from the cage** counts as "it fell out", and every
  delivery is still checked afterwards (`CHECK`).
* **Tilt guard** now needs a steady lean (over 15° for 0.5 s, not one bump) and only stops the wheels. Lifting the
  net would just drop the object.
* **Wall detection** only looks at what is right behind the object (within 0.4 m of it), and it must be a straight
  line. Scattered points or a pillar no longer start a wall line-up. Spread out both ways = a corner.

**Clicking in RViz**

* The autopilot remembers where the camera last saw each object (in the map frame) and draws it in RViz as a
  see-through marker (display "Known objects").
* **2D Goal Pose** (toolbar): click on the floor and drag the arrow. The robot drives there, round obstacles,
  and faces the arrow. It gives up after 2 minutes if the spot can't be reached (e.g. inside a pillar).
* **Publish Point** (toolbar): click on an object marker. The robot goes to 0.9 m short of where it was last
  seen, finds it with the camera, cages it and delivers it to the bay, with all the usual checks. Clicking
  anywhere else that RViz can pick (the SLAM map, a marker) just drives there. An object already in the bay is
  refused.
* Topics: `/goal_pose` (geometry_msgs/PoseStamped) and `/clicked_point` (geometry_msgs/PointStamped), both
  standard RViz tools. The click is converted from RViz's fixed frame into the robot's pose frame with TF.
  Any drive key in the console still stops it.

**What changed in v6, and why:**

* **Delivery is checked.** After letting go, the robot waits 1 s for the object to settle, backs out slowly,
  then stops about 1 m in front of the bay and looks: the camera must see the object **inside** the bay
  (state `CHECK`). If it is seen outside (a sphere that bounced off the back wall and rolled out), the mission
  says `rolled out of the bay: going back for it` and fetches it again. If it can't be seen at all, it assumes
  the object is hidden in the bay and carries on.
* **Objects against a wall.** The net needs about 15 cm of floor beyond the object. When the LiDAR shows a wall
  (or pillar) closer than 20 cm behind it, the robot no longer drives straight at it (where it got stuck on the
  wall). It lines up 0.8 m back, **beside the wall and facing along it** (`WALL_LINEUP`), then drives in along the
  wall (`WALL_IN`). The V's angled arm pushes the object off the wall towards the middle, and the net now drops on
  the clear floor further along the wall. By hand: drive along the wall into it, then press `C`.
* **Corners**: if neither direction along the wall is clear, the fetch stops with `jammed in a corner` instead of
  ramming it. The mission skips that object. Drive the robot to push it out of the corner, then run it again.
* **Go to bay** (`5`) stops 1.3 m in front of the opening, facing in, on purpose: it's the same line-up spot
  that deliveries use before driving in.

**What changed in v5, and why:**

* **Pull-in cage** (`B` / `C`, and the autopilot): net up → boom out **15 cm past** the object → net down onto
  clear floor → boom **pulls back** until the net closes round the object and draws it snugly into the V.
  Before, the net was dropped right in front of the object, and a sphere that had rolled a few cm forward got the
  net on top of it, which led to the blocks and the tip-overs. Now the net can't land on the object, and a half-seated
  object gets pulled in. `web_cage` treats "the boom stopped while pulling in" as success (the net is snug), and
  "the boom hit a wall going out, but already past the cage pose" as "drop it here". The robot no longer creeps
  while caging.
* **LiDAR finds the bay.** Its three walls (0.5 m high) are clearly in the scan even when a caged sphere blocks the
  camera. Once a second, near the bay, the wall model (two side walls 1.1 m apart and a back wall) is matched against
  the scan, trying shifts of up to ±0.4 m and small turns, and the bay estimate moves onto the best match. A 30 cm
  error in the map gets corrected.
* **It never lets go outside the bay**: before releasing, the LiDAR must show a bay wall on **both** sides.
  If not, it backs out, lines up again (twice at most), and otherwise stops **with the object still caged**.
* **Tilt guard**: an IMU on the chassis. Leaning past the limit → the autopilot stops and the console shows `TILT` (v7: 15° for 0.5 s, wheels only).
* **Objects in corners**: the pull-in cage needs about 15 cm of floor beyond the object for the net. If the object is
  jammed right against a wall, it can't be caged in place. Nudge it out with a short push first, or let the
  autopilot's cage attempt fail and take over.

**What changed in v4, and why** (each from a test run in Gazebo):

| Problem seen | Cause | Fix |
|---|---|---|
| Object left between pillars / in a corner instead of the bay | (1) every sighting of the yellow strip nudged the bay estimate, and the "is this plausible?" check compared it with the *already-nudged* estimate, so a strip partly cut off at the image edge (biased centre) could walk it away step by step; (2) wheel-odometry drift on long runs | (1) the bay stays **anchored to the map**: max 25 cm correction, whole-strip sightings only; (2) **SLAM** (slam_toolbox) runs with the simulation and the autopilot uses its drift-corrected `map` pose |
| Autopilot pushed the cylinder along instead of caging it | the LiDAR also sees the cylinder; when the camera's range was a bit off, avoidance took the cylinder itself for an obstacle | wider "this is the target" zone in avoidance, and a **LiDAR seat check**: when the big sphere or cylinder is seen right in the V, cage at once |
| Cylinder not carried | net held it at 0.02 - 0.18 m, under its centre of mass | net now spans 0.08 - 0.24 m: across the cylinder's centre of mass *and* the small sphere's equator |
| Big sphere flung out on fast turns | turn rate, and a weak (10 N) net that a sphere could push up | turn rate capped while carrying it (console and autopilot); net holds with 20 N (still can't lift the robot) |
| "CAGED" but nothing in the cage | no check | **cargo check**: LiDAR for the big sphere and cylinder, camera for the small sphere. The autopilot resets the cage and **goes back for a lost object** (twice at most) |
| Search only turned on the spot | - | after a full turn, it drives to the nearest unvisited **look-out point** (`params.yaml`) and looks again |
| Too slow | - | ~1.6x faster everywhere; Gazebo on your PC runs at ~25 % real time, so it still looks slow on screen |

**Why not side covers / magnets?** A magnet that holds the *object* is exactly what rule 2 forbids ("attach them to
the robot"), and the objects aren't magnetic anyway. Covers that close the *sides* would have to unfold wider than
the 0.5 m spawn square, and then the robot would no longer fit the bay's 1.0 m opening with an object beside it.
The net's V already closes the front-sides. The real causes of the escapes (turning too fast, a net too weak to stay
down) are fixed above, and the cargo check catches anything that still gets out.

**Why the camera can't see past a caged object:** the camera looks forward and down, so a 0.6 m sphere in the cage
fills its view. That is expected: while carrying, the robot drives on SLAM + LiDAR, not the camera. A higher camera
would be blocked by the raised net instead. The camera does its job **before** the capture: searching and approaching.

**`object_detector`** (`vision.py`):
1. Turns each image into HSV and keeps strongly coloured pixels: blue = large sphere, red = small sphere, green =
   cylinder, yellow = bay strip. A high saturation threshold ignores the floor, the walls, the light-blue start pad
   and the robot's own black/white parts. That's why the robot's camera-facing parts are black and white.
2. Takes the biggest blob of each colour.
3. Works out **where** it is with a pinhole camera model (focal length from the 80° field of view, or from
   `/camera/camera_info`). Each pixel becomes a ray, rotated by the camera's 0.4 rad downward tilt.
   * **Object:** its real radius is known, so the angle between the rays through its left and right edges gives its
     distance: `distance = radius / sin(half-angle)`.
   * **Strip:** it lies on the floor, so each strip pixel is where its ray hits the ground.
4. Objects cut off by the image border aren't published, because their range would be wrong.

The synthetic-image tests (`test/test_vision.py`) put objects at known places, draw them as the camera would see
them, and check the detector finds them. The error is under 3 % out to 3.5 m.

**Plausibility checks** (`vision.plausible`): a blob only counts as an object if its **shape** fits (a sphere is about
as tall as wide, the cylinder is taller than wide) and its **size** fits its distance (the height of the centre that
the computed position implies must match the real object). A 1 m pillar, even one that looked green, fails both.

**`auto_pilot`** (`autopilot.py`): three layers, each a small state machine.

| Layer | States |
|---|---|
| **Fetch** an object | SEARCH (turn on the spot until the camera sees it) → TURN → APPROACH (steer to keep it centred and **round pillars seen by the LiDAR**) → COMMIT (last ~0.35 m on odometry, because the object drops out of the bottom of the image) → CAGE (`cage_small`/`cage_large` while creeping) → (BACKOFF + retry once if the net is BLOCKED) |
| **Deliver** it | STAGE (drive round obstacles to a point 1.3 m in front of the bay, then face it) → ENTER (straight in on odometry, holding its parking lane) → RELEASE → EXIT (reverse out) → TUCK |
| **Mission** | fetch + deliver for one object (keys 1 / 2 / 3) or all three (key 4, big sphere first); an object that can't be found is skipped and reported |

* **Obstacle avoidance** (`avoid` + `Detour`): LiDAR points in a corridor ahead push the robot sideways and slow it
  down. If something blocks the way, the robot **commits** to one side, turns until the corridor is clear, and drives
  0.5 m past it before heading for its goal again. Pointing at the goal and avoiding the obstacle pull in opposite
  directions, so without that commitment the robot would dither in place.
  The object it is fetching, and the object it carries in the cage, are left out of the avoidance.
* **Where is the bay?** `config/params.yaml` holds the static map facts (start pad, bay opening, direction into the
  bay), the same kind of information a SLAM map gives. The **objects' positions are never given**: the camera finds
  them (rule 1). Each time the camera sees the yellow strip, the bay position is pulled towards what it sees.
* **Parking**: big sphere first → back centre, small ones → front corners. Small ones first → back corners, big sphere
  → front centre. Any order that would trap an object is refused, with the reason.
* Everything runs in the **odom frame** (wheel odometry, origin = the start pad).

`test/test_autopilot.py` runs all of this in a simulated copy of the arena: the real pillar, wall and bay
positions, a camera with an 80° view, a LiDAR, and objects that get pushed, caged and released. It checks that each
object is fetched, that all three get delivered **in any requested order**, that they end up parked apart inside the
bay, and that **nothing is ever hit**.

### Files in this step

| File | What it is |
|---|---|
| `bay_pusher/vision.py` | colour blobs + camera geometry (pure Python + OpenCV) |
| `bay_pusher/object_detector.py` | the ROS node: image in, positions + markers + debug image out |
| `bay_pusher/autopilot.py` | fetch / deliver / mission state machines + obstacle avoidance (pure Python) |
| `bay_pusher/auto_pilot_node.py` | the ROS node around it (odom, scan, detections, cage state) |
| `config/params.yaml` | the bay map for the autopilot |
| `bay_pusher/console_keys.py`, `spidey_console.py` | keys `1 / 2 / 3 / 4`, autopilot status line; the console goes quiet while the autopilot drives |
| `test/test_vision.py`, `test/test_autopilot.py` | synthetic images; the simulated arena |
| `launch/simulation.launch.py`, `config/sim.rviz` | start both nodes; RViz shows the detections |
| `urdf/webslinger.urdf.xacro` | boom-tip sleeve now black (it can show at the top of the image) |

### Commands

```bash
sudo apt install python3-opencv ros-jazzy-slam-toolbox ros-jazzy-nav2-map-server    # once
cd ~/ros2_ws/src/PDE4430-Pushbot-for-Mobile-Robotics
python3 -m pytest test -q                     # 99 passed
cd ~/ros2_ws && colcon build --symlink-install
ros2 launch bay_pusher simulation.launch.py
ros2 run bay_pusher spidey_console            # second terminal
```

In RViz the **Camera (detections)** panel shows boxes with distance and angle, and coloured markers appear where the
objects are.

* `2`: the **big sphere**, all the way: find, cage, carry to the bay, park, back out. Do this first.
* `1` / `3`: the **small sphere** / the **cylinder**, the same way.
* `4`: **all three**, one after the other. The console's `auto:` line shows each phase.
* `5`: drive to the **bay entrance** and face it. `0`: drive **home** to the start pad.
* Any drive key or `space` cancels the autopilot and gives you control back.

SLAM starts with the simulation (`slam:=false` to switch it off). The autopilot logs `using the SLAM map pose` once it has one.

Check it without the console:

```bash
ros2 topic echo /webslinger/large_sphere          # where the camera sees the blue sphere (robot frame)
ros2 topic pub --once /autopilot/command std_msgs/msg/String "{data: deliver_large}"
ros2 topic pub --once /autopilot/command std_msgs/msg/String "{data: fetch_small}"     # find + cage only
ros2 topic echo /autopilot/state
```

### Commit

```bash
git add bay_pusher/ test/ launch/ config/ urdf/ setup.py package.xml docs/step_by_step.md
git commit -m "v7: corner-freeze fix, stall watchdog, faster when empty, click in RViz"
git push
```

### If something goes wrong

| Symptom | Cause / fix |
|---|---|
| no boxes in the Camera panel | `ros2 topic hz /camera/image`: if nothing arrives, the bridge is down. If images arrive but there are no boxes, the colours differ from expected: send me a screenshot of the panel |
| `FAILED | cannot see the ...` | the object is too far or hidden behind an obstacle: drive closer, then press the key again |
| `REFUSED | ...` | that delivery order would trap an object in the bay: do the one it suggests first |
| it goes round a pillar the long way, or hesitates | normal for reactive avoidance; if it gets stuck for good, take over (`space`), drive past, press the key again |
| it stops short of / pushes past the seat | tell me by how much. The range or the `push_extra` (4 cm) needs adjusting |
| robot turns the wrong way when searching | harmless: it searches with a full turn, so it still finds the object |

---

## Step 5 - a SLAM map of the arena

Same as course Session 2 (slam_toolbox, online async), with our robot's frames and range.

```bash
# 1. empty arena (objects would be mapped as walls), cage tucked, no built-in SLAM
ros2 launch bay_pusher simulation.launch.py spawn_objects:=false slam:=false
# 2. second terminal: SLAM on its own, to build a clean map to keep
ros2 launch bay_pusher slam.launch.py
# 3. third terminal: drive slowly round the whole arena and round the bay
ros2 run bay_pusher spidey_console
# 4. save it
cd ~/ros2_ws/src/PDE4430-Pushbot-for-Mobile-Robotics/maps
ros2 run nav2_map_server map_saver_cli -f assessment_bay
```

You get `maps/assessment_bay.pgm` (a picture of walls, obstacles and the bay) and `.yaml` (its scale and origin).
In RViz, add the **SLAM map** display, or it's already there in `sim.rviz`. Put a screenshot in the README.
This is the "information gathered that would enable" autonomous delivery in the excellent band.
Next would be Nav2 driving to the point in front of the bay opening with a caged object.

Commit the map:

```bash
git add maps/ launch/slam.launch.py config/slam_params.yaml
git commit -m "Add slam_toolbox mapping launch and the assessment_bay map"
git push
```


---

## Step 6 - mark versions in git (tags)

A **tag** is a permanent name for one commit, like a bookmark. Tag each version on the commit where it really
landed, so the history shows how the design evolved:

| Tag | Version |
|---|---|
| `v1-tall-webslinger` | the first tall robot (branch `backup/tall-webslinger`) |
| `v5` | pull-in cage, LiDAR bay detection, tilt guard |
| `v6` | delivery check, wall approach |
| `v7` | corner fix, safe cargo check, click in RViz |
| `v8` | side web wings for the big sphere |

The Lite / web-net / v4 stages in between are described in the design history table above.

```bash
git tag -a v6 -m "v6: delivery check, wall approach"     # tags the commit you are on
git push origin --tags
git checkout v5                 # look at an old version (the files now ARE that version)
git checkout main               # back to the latest
```

On GitHub they appear under **Tags** (next to the branch menu).

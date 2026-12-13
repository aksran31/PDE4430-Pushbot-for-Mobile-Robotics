# Building Webslinger step by step (Windows + WSL)

Each step ends with something you can **see working** and **one git commit**. That gives you the
"regular commits, separated into logical parts" the brief marks.

| Step | What you build | You can see |
|---|---|---|
| 0 | One working copy inside WSL, opened from VS Code | `code .` opens the repo, `git push` works |
| **1** | **Robot model (URDF): body, V cradle, telescoping boom, drop gate, sensors** | **Robot in RViz, sliders move the boom and gate, footprint check PASS** |
| 2 | Gazebo + ros2_control: driving + cage joints, LiDAR, camera | Robot on the start pad, drives with the keyboard |
| 3 | Cage controller node (`stow / open / cage / release`) + console | Cage the large sphere by hand and push it into the bay (**minimum pass**) |
| 4 | Perception: yellow strip + object colours, LiDAR self-filter | Boxes on the objects in RViz |
| 5 | Autonomy state machine | Robot delivers on its own (**excellent**) |
| 6 | README, architecture, rqt_graph, video | Submission |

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
    └── boom_1_link             PRISMATIC x  0 .. 0.32 m   (stage 1)
        └── boom_2_link         PRISMATIC x  0 .. 0.32 m   (stage 2)
            └── gate_link       PRISMATIC -z 0 .. 0.60 m   (drop gate on the "web line")
```

**Why this shape works for all three objects**

* The V arms meet at 134 deg. A round object pushed into a V slides to the middle: the small sphere and the cylinder sit
  at x = 0.25 m, and the large sphere rests on both arms at x = 0.47 m (its centre stays on the robot's centre line).
* Plates from 0.04 to 0.34 m touch the small sphere at its equator (0.10 m), the large one at its equator (0.30 m),
  and the cylinder along a line whose middle is about 0.19 m high, which is under its 0.20 m centre of mass, so it slides and does not tip.
* The boom is 0.86 m up, above the 0.60 m sphere. The gate drops in front of the object, and then the object
  is trapped between the arms and the gate (a **caging grasp**). Nothing squeezes and nothing attaches.

**Size (the 0.5 m rule).** With every joint at 0 (= how Gazebo spawns it) the robot is 0.43 m long and 0.44 m wide,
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
# 1. Slide boom_1 and boom_2 to the same value, then drop gate_joint. The gate goes out and down.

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
STOWED footprint: x -0.200 .. +0.229  (0.429 m)   y -0.220 .. +0.220  (0.440 m)   height 1.09 m
  margin to the 0.5 m pad edges: front 0.021  back 0.050  left 0.030  right 0.030   -> PASS
  small_sphere  ... boom reach 0.169  gate drop 0.590 | gap raised +0.451  lowered +0.012 -> PASS
  cylinder      ... boom reach 0.169  gate drop 0.590 | gap raised +0.240  lowered +0.012 -> PASS
  large_sphere  ... boom reach 0.587  gate drop 0.400 | gap raised +0.161  lowered +0.012 -> PASS
```

So the stowed robot fits the pad, the raised gate clears every object, and the lowered gate stops 1.2 cm in front of
each one, which is a cage that never squeezes. Change any size in the xacro and run this again before you commit.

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
  /cage_controller/commands ──► cage_controller ──► boom_1, boom_2, gate      (position)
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
  (a `JointGroupPositionController`) takes 3 numbers: `[boom_1, boom_2, gate]` in metres.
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

# LARGE sphere: 1) boom out, gate still UP     2) then drop the gate to the sphere's equator
ros2 topic pub --once /cage_controller/commands std_msgs/msg/Float64MultiArray "{data: [0.294, 0.294, 0.0]}"
ros2 topic pub --once /cage_controller/commands std_msgs/msg/Float64MultiArray "{data: [0.294, 0.294, 0.40]}"

# SMALL sphere or CYLINDER: 1) short reach, gate up   2) gate down low
ros2 topic pub --once /cage_controller/commands std_msgs/msg/Float64MultiArray "{data: [0.085, 0.085, 0.0]}"
ros2 topic pub --once /cage_controller/commands std_msgs/msg/Float64MultiArray "{data: [0.085, 0.085, 0.59]}"

# release: lift the gate (then reverse away)
ros2 topic pub --once /cage_controller/commands std_msgs/msg/Float64MultiArray "{data: [0.294, 0.294, 0.0]}"
```

Always send it in **two** commands: boom first, gate second. The controller moves all three joints at the same
time, so a single `[0.294, 0.294, 0.40]` from stowed would drop the gate *while* the boom is still sliding, and the gate
would land on top of the sphere. Step 3's cage node does this sequencing for you.

**First real test (this is the minimum pass, so film it):** drive into the large sphere (straight ahead of the pad,
at (2.2, 0)) until it sits in the V, send the two large-sphere commands, drive to the bay opening and through it,
lift the gate and reverse out.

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

# rackbot

ROS 2 Jazzy workspace for RackBot, a home mobile manipulator inspired by
[XLeRobot](https://github.com/Vector-Wangel/XLeRobot). RackBot has its own
mechanics and architecture; XLeRobot is acknowledged as inspiration, not as a
source dependency. No XLeRobot files are currently copied into this repository.
If copied files are added later, retain their licence and copyright notice and
record their origin here.

## Status

The first SO-101 arm is working on a fixed rack with ROS 2 Jazzy, MoveIt 2 and
[`adoodevv/so101_ros2`](https://github.com/adoodevv/so101_ros2). The entry
point is `so101_real_moveit.launch.py`. The workspace pin below is the commit
found in the working local checkout; it is the current bench candidate.

| Component | Status | Notes |
| --- | --- | --- |
| SO-101 #1 | working bench | Jazzy, MoveIt 2, real hardware |
| SO-101 #2 | planned | second arm |
| Wrist RGB | planned | on arm #1 |
| Head depth/RGB | planned | physical device reported as “Astra v1”; identify exact SKU/firmware first |
| Base | planned | Unitree L2 + two Lichuan CAN drives, differential drive |
| Audio | later | microphone and speaker |

## Workspace layout

```text
.
├── dependencies.repos          # immutable external-source pins
└── src
    ├── rackbot_bringup         # RackBot launch entry points
    ├── rackbot_description     # RackBot-owned description/config placeholders
    └── vendor                  # populated locally by vcstool; not committed
```

`rackbot_bringup` intentionally delegates the known-good arm launch to the
vendor package. `rackbot_description` contains no robot geometry yet, so it
declares no speculative ROS dependencies.

## Clean install — Ubuntu 24.04 / ROS 2 Jazzy

Install ROS 2 Jazzy first using the [official ROS 2 Jazzy Ubuntu
instructions](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html),
then run:

```bash
sudo apt update
sudo apt install -y python3-vcstool python3-rosdep python3-colcon-common-extensions \
  build-essential git ros-jazzy-desktop ros-jazzy-pilz-industrial-motion-planner

sudo rosdep init  # only once per machine; omit if it says it already exists
rosdep update

git clone <your-rackbot-remote> rackbot
cd rackbot/ros2_ws
vcs import src/vendor < ../dependencies.repos

source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

The final `apt` line is deliberate: on this machine `rosdep resolve
pilz_industrial_motion_planner` has no rule. The SO-101 MoveIt configuration
needs Pilz, and without it `move_group` can exit at startup. Keep the explicit
`ros-jazzy-pilz-industrial-motion-planner` install even if `rosdep` completes.

The pinned `so101_ros2` source may have its own system/Python prerequisites;
`rosdep` is the first source of truth after import. Do not copy its sources into
RackBot packages: update `dependencies.repos` only after bench validation.

### Jetson Orin Nano 8 GB

Use an NVIDIA JetPack/L4T image whose underlying Ubuntu release is 24.04 and
install ROS 2 Jazzy for that image before following the same commands above.
Confirm the board has NVIDIA drivers/toolkit visible with `nvcc --version` (and
`nvidia-smi` only if that command is provided by the image). The arm-only
profile has no CUDA requirement.

For a future YOLO profile, use a Jetson-compatible CUDA-enabled runtime that
matches the CUDA version shipped by JetPack; do not install a desktop x86_64
CUDA wheel on the ARM64 board. Build and test the perception dependencies on
the Jetson itself, and keep model weights outside Git. No YOLO package is
imported by the current arm-only profile.

## SO-101 calibration and safe first run

Calibration is required for each physical follower (and later each leader).
Follow the official [LeRobot SO-101 calibration
guide](https://huggingface.co/docs/lerobot/v0.5.0/so101#calibrate). With the arm
supported and all joints roughly at the middle of their travel, the follower
command is:

```bash
lerobot-calibrate \
  --robot.type=so101_follower \
  --robot.port=/dev/serial/by-id/<stable-arm-port> \
  --robot.id=rackbot_arm_1
```

That process produces a per-arm calibration JSON. By default the vendor launch
expects it at:

```text
$HF_LEROBOT_HOME/calibration/robots/so_follower/rackbot_arm_1.json
```

(`HF_LEROBOT_HOME` normally defaults to `~/.cache/huggingface/lerobot`.) Keep
the real file in a private calibration directory or the LeRobot cache—never in
Git. `src/rackbot_description/config/calibration/README.md` is intentionally
only a non-runnable template. If the file is elsewhere, pass its explicit path:

```bash
ros2 launch rackbot_bringup so101_real_moveit.launch.py \
  port:=/dev/serial/by-id/<stable-arm-port> \
  follower_id:=rackbot_arm_1 \
  calibration_file:=/secure/rackbot/calibration/rackbot_arm_1.json \
  read_only:=true
```

Start with `read_only:=true`: it does not enable torque, and lets you check the
model while moving the supported arm by hand. Only after directions, zero pose,
and gripper behaviour are verified, start the powered MoveIt stack:

```bash
ros2 launch rackbot_bringup so101_real_moveit.launch.py \
  port:=/dev/serial/by-id/<stable-arm-port> \
  follower_id:=rackbot_arm_1 \
  calibration_file:=/secure/rackbot/calibration/rackbot_arm_1.json \
  use_rviz:=true
```

The second command opens MoveIt RViz by default. In a second terminal (after
`source /opt/ros/jazzy/setup.bash && source install/setup.bash`) verify:

```bash
ros2 topic echo /joint_states --once
ros2 node list | grep -E 'move_group|rviz'
ros2 topic list | grep -E '^/joint_states$|^/move_group'
```

Support a raised arm throughout testing. On shutdown the vendor driver disables
torque, so the arm can go limp.

## Dependency policy

`dependencies.repos` pins the arm stack to local-working candidate
`3fb5182614b8e672ab8784b2a10b50656f976c9c`; revalidate it on this bench after a
fresh import before calling it verified on another machine. The source's
BSD-3-Clause licence remains in its imported checkout.

[`mgonzs13/yolo_ros`](https://github.com/mgonzs13/yolo_ros) is the candidate for
the next perception profile and supports Jazzy, but is deliberately not in the
current import: there is no tested RGB/depth pipeline or model yet. The target
pipeline is RGB/depth Astra → YOLO → depth-associated detections → TF → 3D
observations and RViz markers. Test the selected weights against mouse, box,
salt shaker, and watch before committing them or asserting support.

The current Orbbec ROS 2 wrapper documentation supports Jazzy but its listed
current Astra family entries do not establish support for the original “Astra
v1”. Confirm the exact product label, USB identifiers, firmware and whether it
uses the legacy OpenNI protocol before selecting a driver. Do not add the
Orbbec driver to `dependencies.repos` yet.

## Roadmap

1. Fixed-rack arm bench (now): reliable calibration, MoveIt and safety checks.
2. Astra + YOLO + TF-aligned 3D detections and RViz markers.
3. Pick skills/actions on the fixed arm; a VLA is a parallel experiment here,
   not a prerequisite for deterministic skills.
4. Differential base, CAN motor interface, odometry and Nav2.
5. Named ROS 2 Actions exposed to an agent; integrate VLA where it proves useful.

Weights, calibration JSON, bag/log files and colcon `build/`, `install/`, and
`log/` outputs are local artifacts and are ignored by Git.

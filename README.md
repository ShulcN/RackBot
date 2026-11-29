# rackbot

Repository for RackBot, a home mobile manipulator with a ROS 2 Jazzy workspace in
`ros2_ws/`, inspired by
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
└── ros2_ws                     # colcon workspace root
    └── src
        ├── rackbot_bringup     # RackBot launch entry points
        ├── rackbot_description # RackBot-owned description/config placeholders
        ├── rackbot_teleop      # headless SO-101 and remote gamepad/RViz
        └── vendor              # populated locally by vcstool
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
Git. `ros2_ws/src/rackbot_description/config/calibration/README.md` is intentionally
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

The second command opens MoveIt RViz by default. In a second terminal, from the
repository root, run:

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
ros2 topic echo /joint_states --once
ros2 node info /move_group
```

Support a raised arm throughout testing. On shutdown the vendor driver disables
torque, so the arm can go limp.

## ROS 2 gamepad control

`rackbot_teleop` runs the SO-101 hardware plugin and position controllers on
the Jetson. The laptop publishes SDL gamepad input to `/rackbot/gamepad` and
displays the robot’s measured `/joint_states` via TF in RViz. The Jetson
converts the input to bounded joint positions locally. It cancels motion on
RB release or stale gamepad input or joint feedback. After a disconnect,
release RB and center the controls before arming again.

From the repository root on **both** machines, with the vendor checkout imported:

```bash
source /opt/ros/jazzy/setup.bash
cd ros2_ws
rosdep install --from-paths src/rackbot_teleop \
  src/vendor/so101_ros2/so101_description src/vendor/so101_ros2/so101_hardware --ignore-src -y
colcon build --symlink-install --packages-up-to rackbot_teleop
source install/setup.bash
export ROS_DOMAIN_ID=42
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
```

Use the same domain on a trusted LAN and ensure neither shell restricts discovery
to localhost. The targeted build does not require building the vendor MoveIt
packages. Stop other processes that open the arm’s USB port.

On the **Jetson**, copy the original LeRobot calibration JSON to a private path.
Use the arm’s stable serial path from `ls -l /dev/serial/by-id/`. First verify
feedback with torque disabled:

```bash
ros2 launch rackbot_teleop arm_headless.launch.py mode:=read_only \
  port:=/dev/serial/by-id/YOUR_SO101 \
  calibration_file:="$HOME/.config/rackbot/rack_follower.json"
```

On the **laptop**, connect the gamepad and start its driver and RViz:

```bash
ros2 run joy joy_enumerate_devices
ros2 launch rackbot_teleop gamepad_rviz.launch.py device_id:=0
```

Use `use_gamepad:=false` for RViz alone and `use_rviz:=false` for input alone.
If the robot is missing, check `ros2 topic echo /joint_states --once` and
`ros2 topic info /rackbot/gamepad` on the laptop.

After verifying joint directions, restart the Jetson command with `mode:=real`.
The vendor driver enables torque and holds the current pose when it starts,
before RB is pressed. Start within the driver’s joint limits and keep the arm
supported at shutdown. The ROS 2 profile defaults to `p_coefficient:=64` to
match the current standalone setup. Set `p_coefficient:=32` to use the vendor
URDF’s original value. `mode:=mock` starts the same controller stack with mock
hardware and needs no serial port or calibration.

Hold **RB / R1** with centered controls first. Left-stick horizontal controls
the base and vertical controls wrist flex. Right-stick vertical controls the
shoulder and horizontal controls the elbow. **Y/A** (Triangle/Cross) roll the
wrist. **X/B** (Square/Circle) move the gripper. The D-pad **Up** returns home
and **Right** starts or stops the dance from home. Automatic moves leave the
gripper in place. The modes use joint limits and speed caps, so check clearance
between poses on the physical rack.

The Jetson reads `~/.config/rackbot/gamepad-poses.json`. To reuse poses from the
standalone script, copy that file together with the byte-identical calibration
JSON. The ROS 2 driver also enforces its URDF limits, so poses outside that
range need to be taught again. Use `poses_file:=/path/to/other.json` to teach a
new set separately. Launch the Jetson with `teach:=true` and, with RB held and
controls centered, press **Up** to save home, **Right** to save the extended
pose, and **Down** to save the bent pose. Restart with `teach:=false` to play
them back. You can tune `speed_deg_s:=8.0`, `elbow_lead_deg:=2.0` and reverse
selected joints with, for example, `'invert:=elbow_flex wrist_flex'`.

MoveIt remains useful for named poses, collision-aware planning and recovery.
SmolVLA can instead produce joint targets directly when trained with that
action representation. For a future policy integration, record synchronized
RGB, measured joints and issued joint targets, then send policy targets through
the same bounded interface with one active command source at a time. The
gamepad launch is for teleoperation and does not record a LeRobot dataset.
See the [SmolVLA guide](https://huggingface.co/docs/lerobot/main/smolvla).

## Phone teleoperation and SmolVLA demonstrations

For the first recording session, use the existing SO-101 follower, a phone
as the motion controller, and a fixed RGB camera pointed at the robot's
workspace. Run the [LeRobot phone examples](https://huggingface.co/docs/lerobot/phone_teleop)
on the laptop. Android uses a WebXR page and iOS uses HEBI Mobile I/O. Holding
the movement button enables relative end-effector motion, and a separate input
controls the jaws. Both platforms use inverse kinematics on the laptop.

1. Stop ROS 2 bringup before starting LeRobot. Both drivers need exclusive
   access to the follower's serial port. Reuse the existing follower ID and
   matching calibration JSON.
2. Follow the phone guide to install LeRobot in its own Python environment and
   add the SO-101 URDF. Set the phone platform in `PhoneConfig` and check the
   startup behavior before running `teleoperate.py`. The upstream example
   moves the arm to a homing pose on startup.
3. Configure the follower port, ID, camera and a task description in the
   [phone recording example](https://github.com/huggingface/lerobot/blob/main/examples/phone_to_so100/record.py).
   Review the SDK example for Hub upload calls and disable them for a local
   pilot. Record a few short episodes of one pick-and-place task and inspect
   the video, state and actions before collecting a larger dataset.

The phone recording example saves end-effector state and actions. If deployment
will use the standard joint-space SO-101 rollout, adapt the recorder to save
measured joint positions and the joint commands sent after IK, including the
gripper. Keep the feature names, joint order, units and camera names consistent
with the rollout. If you keep the end-effector format, pair it with the matching
IK pipeline during rollout. See the [SmolVLA training guide](https://huggingface.co/docs/lerobot/main/smolvla)
for camera key mapping. The policy needs images of the robot workspace
synchronized with its state and actions.

To keep ROS 2 in control during teleoperation, add a node that receives
relative motion from the phone and forwards bounded Cartesian velocity commands
to MoveIt Servo, with a separate gripper command. Configure Servo for the
SO-101 and stop motion on button release or stale input. The current
`teleop:=true` launch starts a physical leader and is a different input mode.
A ROS-based recorder would need to align camera frames, joint feedback and
commands and export them as a LeRobot dataset. See the
[MoveIt Servo documentation](https://moveit.picknik.ai/main/doc/examples/realtime_servo/realtime_servo_tutorial.html).

A webcam can also drive simpler gestures. A practical first test is planar
gripper movement at fixed height with a pinch gesture for the jaws. MediaPipe
Hand Landmarker returns landmarks relative to the hand, so estimating the
hand's absolute 3D position in the robot frame requires a separate depth or
calibrated pose estimate. See the [Hand Landmarker documentation](https://developers.google.com/edge/mediapipe/solutions/vision/hand_landmarker?tab=Python).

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

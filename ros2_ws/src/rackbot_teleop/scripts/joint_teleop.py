#!/usr/bin/env python3
"""Receive SDL gamepad state and stream bounded SO-101 joint positions on the Jetson."""

import math
from pathlib import Path
from time import monotonic

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState, Joy
from std_msgs.msg import Float64MultiArray

from rackbot_teleop.positions import ARM, JOINTS, TICKS_TO_RAD, joint_model, load_poses, save_poses


RB, BACK = 10, 4
UP, DOWN, RIGHT = 11, 12, 14
TEACH_BUTTONS = {UP: "home", RIGHT: "vertical", DOWN: "bent"}
ROUTES = {"home": ("home",), "dance": ("vertical", "bent", "home")}
POSE_TOLERANCE = 16 * TICKS_TO_RAD
WAYPOINT_TIMEOUT = 40.0


def controls(joy: Joy) -> dict[str, float]:
    # game_controller_node inverts SDL axis signs. Its deadzone is set in the laptop launch.
    return dict(zip(JOINTS, (
        -joy.axes[0], joy.axes[3], -joy.axes[2], joy.axes[1],
        joy.buttons[3] - joy.buttons[0], joy.buttons[2] - joy.buttons[1],
    )))


class JointTeleop(Node):
    def __init__(self) -> None:
        super().__init__("rackbot_joint_teleop")
        description = self.declare_parameter("robot_description", "").value
        calibration = self.declare_parameter("calibration_file", "").value
        pose_file = self.declare_parameter("poses_file", "").value
        self.teach = self.declare_parameter("teach", False).value
        speed = self.declare_parameter("speed_deg_s", 8.0).value
        elbow_lead = self.declare_parameter("elbow_lead_deg", 2.0).value
        self.timeout = self.declare_parameter("input_timeout_s", 0.30).value
        inverted = self.declare_parameter("invert", "").value
        self.inverted = set(inverted.split()) - {""}
        if self.inverted - set(JOINTS):
            raise ValueError("invert must contain space-separated SO-101 joint names")
        if not 0 < speed <= 45 or not 2 <= elbow_lead <= 6 or not 0.1 <= self.timeout <= 1.0:
            raise ValueError("Expected speed in (0, 45], elbow lead in [2, 6], timeout in [0.1, 1]")
        self.joints, self.fingerprint = joint_model(description, calibration)
        self.pose_path = Path(pose_file).expanduser()
        if self.teach and not pose_file:
            raise ValueError("Teach mode needs a poses_file")
        self.poses = load_poses(self.pose_path, self.fingerprint, self.joints) if pose_file else {}
        self.rates = {name: math.radians(speed) for name in ARM}
        grip = self.joints["gripper"]
        self.rates["gripper"] = (grip.upper - grip.lower) * 0.25
        self.lead = {
            name: abs(joint.units_per_tick) * int((elbow_lead if name == "elbow_flex" else 2) * 4095 / 360)
            for name, joint in self.joints.items()
        }
        self.auto_rate = math.radians(min(speed, 8.0))
        self.arm_pub = self.create_publisher(Float64MultiArray, "arm_forward_controller/commands", 1)
        self.grip_pub = self.create_publisher(Float64MultiArray, "gripper_forward_controller/commands", 1)
        latest = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Joy, "rackbot/gamepad", self.on_joy, latest)
        self.create_subscription(JointState, "joint_states", self.on_feedback, latest)
        self.joy = None
        self.feedback = None
        self.joy_time = self.feedback_time = 0.0
        self.last_tick = monotonic()
        self.ready_to_arm = self.armed = False
        self.dpad = set(TEACH_BUTTONS)
        self.goals = {}
        self.sent = {}
        self.motion = None
        self.waypoint = 0
        self.deadline = 0.0
        self.create_timer(1 / 30, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(
            "With RB held: D-pad up/right/down saves home/vertical/bent." if self.teach else
            "With RB held: D-pad up returns home, right toggles dance. Release RB to stop."
        )

    def on_joy(self, msg: Joy) -> None:
        if len(msg.axes) < 4 or len(msg.buttons) <= RIGHT or any(
            not math.isfinite(value) or abs(value) > 1.0 for value in msg.axes[:4]
        ):
            self.joy = None
            return
        if any(value not in (0, 1) for value in msg.buttons[:RIGHT + 1]):
            self.joy = None
            return
        self.joy, self.joy_time = msg, monotonic()

    def on_feedback(self, msg: JointState) -> None:
        positions = dict(zip(msg.name, msg.position))
        if all(name in positions and math.isfinite(positions[name]) for name in JOINTS):
            self.feedback = {name: positions[name] for name in JOINTS}
            self.feedback_time = monotonic()

    def publish(self) -> None:
        arm = [self.goals[name] for name in ARM]
        grip = self.goals["gripper"]
        if any(abs(value - self.sent[name]) > 1e-5 for name, value in zip(ARM, arm)):
            self.arm_pub.publish(Float64MultiArray(data=arm))
            self.sent.update(zip(ARM, arm))
        if abs(grip - self.sent["gripper"]) > 1e-5:
            self.grip_pub.publish(Float64MultiArray(data=[grip]))
            self.sent["gripper"] = grip

    def at_pose(self, target: dict[str, float]) -> bool:
        return all(abs(self.feedback[name] - value) <= POSE_TOLERANCE for name, value in target.items())

    def pose(self, name: str) -> dict[str, float]:
        return {joint: self.joints[joint].clip(self.joints[joint].position(ticks))
                for joint, ticks in self.poses[name].items()}

    def step_joint(self, name: str, delta: float) -> None:
        feedback = self.feedback[name]
        lead = self.lead[name]
        self.goals[name] = self.joints[name].clip(
            max(feedback - lead, min(feedback + lead, self.goals[name] + delta))
        )

    def stop(self, feedback_ok: bool, reason: str) -> None:
        if self.armed and feedback_ok:
            self.goals = {name: self.joints[name].clip(self.feedback[name]) for name in JOINTS}
            self.publish()
        if self.armed:
            self.get_logger().info(reason)
        self.armed = self.ready_to_arm = False
        self.motion = None

    def pose_button(self, button: int, now: float) -> None:
        if self.teach:
            name = TEACH_BUTTONS[button]
            self.poses[name] = {joint: self.joints[joint].ticks(self.feedback[joint]) for joint in ARM}
            try:
                save_poses(self.pose_path, self.fingerprint, self.poses)
            except OSError as error:
                self.get_logger().error(f"Could not save poses: {error}")
                return
            self.get_logger().info(f"Saved {name} to {self.pose_path}")
            return
        if button == DOWN:
            return
        name = "home" if button == UP else "dance"
        if any(label not in self.poses for label in ROUTES[name]):
            self.get_logger().warning(f"Teach the poses for {name} first.")
            return
        if name == "dance" and not self.at_pose(self.pose("home")):
            self.get_logger().warning("Return home before starting dance.")
            return
        self.motion, self.waypoint, self.deadline = name, 0, now + WAYPOINT_TIMEOUT
        self.get_logger().info(f"Starting {name}.")

    def tick(self) -> None:
        now = monotonic()
        dt = min(now - self.last_tick, 0.05)
        self.last_tick = now
        feedback_ok = self.feedback is not None and now - self.feedback_time <= self.timeout and all(
            self.joints[name].contains(value, TICKS_TO_RAD / 2) for name, value in self.feedback.items()
        )
        connected = self.arm_pub.get_subscription_count() and self.grip_pub.get_subscription_count()
        if not feedback_ok or not connected or self.joy is None or now - self.joy_time > self.timeout:
            self.stop(feedback_ok, "Input or feedback lost. Release RB before rearming.")
            return

        buttons = self.joy.buttons
        dpad = {button for button in TEACH_BUTTONS if buttons[button]}
        pressed, self.dpad = dpad - self.dpad, dpad
        values = {
            name: value * math.copysign(1.0, self.joints[name].units_per_tick) *
            (-1 if name in self.inverted else 1)
            for name, value in controls(self.joy).items()
        }
        if not buttons[RB] or buttons[BACK]:
            self.stop(True, "Manual commands stopped.")
            self.ready_to_arm = not buttons[RB] and not buttons[BACK]
            return
        if not self.armed:
            if not self.ready_to_arm or any(values.values()) or dpad:
                self.ready_to_arm = False
                return
            self.goals = {name: self.joints[name].clip(self.feedback[name]) for name in JOINTS}
            self.sent = self.goals.copy()
            self.armed = True
            return

        if self.motion and (pressed or any(values.values()) or now >= self.deadline):
            self.motion = None
            self.goals.update((name, self.joints[name].clip(self.feedback[name])) for name in ARM)
            self.publish()
            self.get_logger().info("Automatic motion stopped.")
            return
        if len(pressed) == 1 and not any(values.values()):
            self.pose_button(next(iter(pressed)), now)
        if self.motion:
            route = ROUTES[self.motion]
            target = self.pose(route[self.waypoint])
            step = self.auto_rate * dt
            for name, value in target.items():
                self.step_joint(name, max(-step, min(step, value - self.goals[name])))
            if self.at_pose(target) and all(abs(self.goals[name] - value) < 1e-5 for name, value in target.items()):
                if self.motion == "home":
                    self.motion = None
                    self.get_logger().info("Home reached.")
                else:
                    self.waypoint = (self.waypoint + 1) % len(route)
                    self.deadline = now + WAYPOINT_TIMEOUT
        else:
            for name, value in values.items():
                if value:
                    self.step_joint(name, value * self.rates[name] * dt)
        self.publish()


def main() -> None:
    rclpy.init()
    node = None
    try:
        node = JointTeleop()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

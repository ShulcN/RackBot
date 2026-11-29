"""Run the SO-101 driver, position controllers and the gamepad watchdog."""

from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro

from rackbot_teleop.positions import joint_model, load_poses


def setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    mode = arg("mode")
    mock = mode == "mock"
    calibration = arg("calibration_file")
    if calibration:
        calibration = str(Path(calibration).expanduser().resolve(strict=True))
    elif not mock:
        raise ValueError("Pass calibration_file:=/path/to/your/follower.json")
    share = Path(get_package_share_directory("rackbot_teleop"))
    model_share = get_package_share_directory("so101_description")
    description = xacro.process_file(str(share / "config/arm.urdf.xacro"), mappings={
        "port": arg("port"),
        "calibration_file": calibration,
        "use_mock": str(mock).lower(),
        "use_real": str(not mock).lower(),
        "read_only": str(mode == "read_only").lower(),
    }).toxml()
    # The laptop resolves package URIs against its own workspace installation.
    root = ET.fromstring(description.replace(f"file://{model_share}/", "package://so101_description/"))
    if mode == "real":
        gain = int(arg("p_coefficient"))
        if not 1 <= gain <= 64:
            raise ValueError("p_coefficient must be in [1, 64]")
        root.find("./ros2_control/hardware/param[@name='p_coefficient']").text = str(gain)
    description = ET.tostring(root, encoding="unicode")
    joints, fingerprint = joint_model(description, calibration)
    pose_file = arg("poses_file")
    # Mock poses are separate by default. A mock run without calibration has a different fingerprint.
    if not pose_file:
        pose_file = str(Path.home() / ".config/rackbot" / (
            "gamepad-mock-poses.json" if mock else "gamepad-poses.json"
        ))
    if mode != "read_only":
        load_poses(Path(pose_file).expanduser(), fingerprint, joints)

    publisher = Node(
        package="robot_state_publisher", executable="robot_state_publisher",
        parameters=[{"robot_description": description}], output="screen",
    )
    manager = Node(
        package="controller_manager", executable="ros2_control_node",
        parameters=[str(share / "config/controllers.yaml")], output="screen",
    )
    controllers = ["joint_state_broadcaster"]
    if mode != "read_only":
        controllers.extend(("arm_forward_controller", "gripper_forward_controller"))
    spawner = Node(
        package="controller_manager", executable="spawner",
        arguments=[*controllers, "--controller-manager", "/controller_manager", "--controller-manager-timeout", "30"],
        output="screen",
    )
    required = [publisher, manager]
    if mode != "read_only":
        required.append(Node(
            package="rackbot_teleop", executable="joint_teleop.py", output="screen",
            parameters=[{
                "robot_description": description, "calibration_file": calibration, "poses_file": pose_file,
                "teach": arg("teach") == "true", "speed_deg_s": float(arg("speed_deg_s")),
                "elbow_lead_deg": float(arg("elbow_lead_deg")), "invert": arg("invert"),
            }],
        ))
    handlers = [
        RegisterEventHandler(OnProcessExit(
            target_action=node, on_exit=[EmitEvent(event=Shutdown(reason="Required arm node exited"))]
        ))
        for node in required
    ]

    def on_spawner_exit(event, _context):
        if event.returncode:
            return [EmitEvent(event=Shutdown(reason="Could not start arm controllers"))]
        return []

    handlers.append(RegisterEventHandler(OnProcessExit(target_action=spawner, on_exit=on_spawner_exit)))
    return [*handlers, *required, spawner]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("mode", default_value="read_only", choices=["read_only", "real", "mock"]),
        DeclareLaunchArgument("port", default_value="/dev/ttyACM0"),
        DeclareLaunchArgument("calibration_file", default_value=""),
        DeclareLaunchArgument("p_coefficient", default_value="64"),
        DeclareLaunchArgument("speed_deg_s", default_value="8.0"),
        DeclareLaunchArgument("elbow_lead_deg", default_value="2.0"),
        DeclareLaunchArgument("invert", default_value="", description="Space-separated names of reversed joints"),
        DeclareLaunchArgument("teach", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("poses_file", default_value=""),
        OpaqueFunction(function=setup),
    ])

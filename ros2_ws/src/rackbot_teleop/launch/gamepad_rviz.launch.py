"""Read a laptop gamepad and view the actual robot state received from ROS 2."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = Path(get_package_share_directory("rackbot_teleop")) / "config/arm.rviz"
    return LaunchDescription([
        DeclareLaunchArgument("device_id", default_value="0"),
        DeclareLaunchArgument("use_gamepad", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("use_rviz", default_value="true", choices=["true", "false"]),
        Node(
            package="joy", executable="game_controller_node", name="rackbot_gamepad",
            condition=IfCondition(LaunchConfiguration("use_gamepad")),
            parameters=[{
                "device_id": ParameterValue(LaunchConfiguration("device_id"), value_type=int),
                "deadzone": 0.15,
                "autorepeat_rate": 30.0,
            }],
            remappings=[("joy", "/rackbot/gamepad")], output="screen",
        ),
        Node(
            package="rviz2", executable="rviz2", name="rackbot_rviz",
            condition=IfCondition(LaunchConfiguration("use_rviz")),
            arguments=["-d", str(config)], output="screen",
        ),
    ])

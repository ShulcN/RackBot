"""RackBot entry point for the tested SO-101 real-hardware MoveIt launch.

The implementation lives in the pinned vendor package. This thin wrapper keeps
RackBot commands stable while allowing that dependency to remain separately
versioned and licensed.
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    arguments = (
        ('port', '/dev/ttyACM0', 'Serial port of the SO-101 follower.'),
        ('follower_id', 'rackbot_arm_1', 'LeRobot ID used during follower calibration.'),
        ('calibration_file', '', 'Calibration JSON; empty uses the LeRobot default path.'),
        ('use_rviz', 'true', 'Start MoveIt RViz.'),
        ('read_only', 'false', 'Never enable torque; use for the first safety check.'),
        ('teleop', 'false', 'Use a leader arm instead of MoveIt.'),
        ('leader_port', '/dev/ttyACM1', 'Serial port of the SO-101 leader.'),
        ('leader_id', 'rackbot_leader_1', 'LeRobot ID used during leader calibration.'),
        ('leader_calibration_file', '', 'Leader calibration JSON; empty uses LeRobot default.'),
        ('robot_name', 'so101', 'Vendor MoveIt robot configuration name.'),
    )
    vendor_launch = os.path.join(
        FindPackageShare('so101_bringup').find('so101_bringup'),
        'launch', 'so101_real_moveit.launch.py')

    return LaunchDescription([
        *(DeclareLaunchArgument(name, default_value=default, description=description)
          for name, default, description in arguments),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(vendor_launch),
            launch_arguments={name: LaunchConfiguration(name) for name, _, _ in arguments}.items(),
        ),
    ])

"""Replays a recorded experiment in RViz (on the PC).

  ros2 launch experimental_tools replay.launch.py bag:=~/experiments/sc2_20261204_101500/bag  [rate:=1.0]
"""
import os

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction,
                            SetEnvironmentVariable, TimerAction)
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def play(context):
    bag = os.path.expanduser(LaunchConfiguration('bag').perform(context))
    rate = LaunchConfiguration('rate').perform(context)
    return [TimerAction(period=3.0, actions=[ExecuteProcess(cmd=['ros2', 'bag', 'play', bag, '--rate', rate, '--topics', '/usv5/odometry/filtered', '/usv5/experiment/reference', '/usv5/experiment/plan', '/usv5/experiment/markers', '/usv5/experiment/data', '/usv5/pwm_out'], output='screen')])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('bag', description='folder of the rosbag (<run>/bag)'),
        DeclareLaunchArgument('rate', default_value='1.0'),
        DeclareLaunchArgument('domain_id', default_value='42', description='a domain without the live system'),
        SetEnvironmentVariable('ROS_DOMAIN_ID', LaunchConfiguration('domain_id')),
        IncludeLaunchDescription(PathJoinSubstitution([FindPackageShare('experimental_tools'), 'launch', 'view.launch.py']),
                                 launch_arguments={'domain_id': LaunchConfiguration('domain_id')}.items()),
        OpaqueFunction(function=play),
    ])

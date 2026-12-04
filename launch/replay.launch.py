"""Replays a recorded experiment in RViz (on the PC).

  ros2 launch experimental_tools replay.launch.py bag:=~/experiments/sc2_20261204_101500/bag  [rate:=1.0]
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, SetEnvironmentVariable, TimerAction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def play(context):
    bag = os.path.expanduser(LaunchConfiguration('bag').perform(context))
    rate = LaunchConfiguration('rate').perform(context)
    return [TimerAction(period=3.0, actions=[ExecuteProcess(cmd=['ros2', 'bag', 'play', bag, '--rate', rate], output='screen')])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('bag', description='folder of the rosbag (<run>/bag)'),
        DeclareLaunchArgument('rate', default_value='1.0'),
        DeclareLaunchArgument('domain_id', default_value='42', description='a domain without the live system'),
        SetEnvironmentVariable('ROS_DOMAIN_ID', LaunchConfiguration('domain_id')),
        Node(package='rviz2', executable='rviz2', name='rviz2',
             arguments=['-d', PathJoinSubstitution([FindPackageShare('experimental_tools'), 'config', 'experiments.rviz'])]),
        OpaqueFunction(function=play),
    ])

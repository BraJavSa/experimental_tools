"""Virtual BlueROV2 driven with the joystick, to test the leader-follower experiment (Laptop, ROS_DOMAIN_ID=0).

Launches joy_node + virtual_leader.py: the stick drives the identified model of PlaDyPos and the throttle sets the
depth (0-8 m, NED); the pose is published on /blueROV/odom/reference. Do NOT run pladypos teleop.launch.py at the
same time: its mixer would also drive the USV with the same stick until the experiment takes over.

  ros2 launch experimental_tools leader_teleop.launch.py
  ros2 launch experimental_tools leader_teleop.launch.py invert_depth:=true
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('invert_depth', default_value='false',
                              description='false: throttle +1 -> 8 m, -1 -> 0 m; true: the opposite'),
        SetEnvironmentVariable('ROS_DOMAIN_ID', '0'),
        Node(package='joy', executable='joy_node', name='joy_node', namespace='blueROV', output='screen'),
        Node(package='experimental_tools', executable='virtual_leader.py', name='virtual_leader', namespace='blueROV',
             output='screen', parameters=[{'invert_depth': ParameterValue(LaunchConfiguration('invert_depth'), value_type=bool)}]),
    ])

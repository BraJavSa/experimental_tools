"""RViz on the PC: 3D PlaDyPos model (real and reference), BlueROV2 (leader), active plan, obstacles and pool.

  ros2 launch experimental_tools view.launch.py            (domain_id:=0 by default, matching start_zenoh_gcs.sh)
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('domain_id', default_value='0'),
        DeclareLaunchArgument('rviz', default_value='true'),
        SetEnvironmentVariable('ROS_DOMAIN_ID', LaunchConfiguration('domain_id')),
        Node(package='experimental_tools', executable='odom_tf.py', name='odom_tf'),
        Node(package='experimental_tools', executable='bluerov_viz.py', name='bluerov_viz'),
        Node(package='rviz2', executable='rviz2', name='rviz2',
             arguments=['-d', PathJoinSubstitution([FindPackageShare('experimental_tools'), 'config', 'experiments.rviz'])]),
    ])

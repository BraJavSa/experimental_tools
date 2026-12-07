"""Takes the vehicle to the start pose of an experiment and holds it (on the vehicle, ROS_DOMAIN_ID 5).

  ros2 launch experimental_tools go_to_start.launch.py experiment:=t1     (openloop | sc1 | sc2 | sc3 | sc4 | t1 | t2 | t3)
When it prints IN POSITION, stop it with Ctrl+C and launch experiment.launch.py with the same experiment.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('experiment', default_value='sc1', description='openloop | sc1 | sc2 | sc3 | sc4 | t1 | t2 | t3'),
        DeclareLaunchArgument('config', default_value='', description='experiments.yaml (default: the installed one)'),
        DeclareLaunchArgument('domain_id', default_value='5'),
        SetEnvironmentVariable('ROS_DOMAIN_ID', LaunchConfiguration('domain_id')),
        Node(package='experimental_tools', executable='go_to_start.py', name='go_to_start', output='screen',
             emulate_tty=True,
             parameters=[{'experiment': LaunchConfiguration('experiment'), 'config': LaunchConfiguration('config')}]),
    ])

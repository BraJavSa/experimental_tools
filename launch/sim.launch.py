"""Simulated vehicle and RViz on the PC, to test go_to_start and the experiments without the boat.

  ros2 launch experimental_tools sim.launch.py                 (then, in other terminals, the same launches as on
  ros2 launch experimental_tools go_to_start.launch.py experiment:=sc2     the vehicle)
  ros2 launch experimental_tools experiment.launch.py experiment:=sc2
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    args = [('x0', '1.5'), ('y0', '3.0'), ('psi0', '0.0'), ('dist', '0.0'), ('noise', '0.0')]
    return LaunchDescription([
        *[DeclareLaunchArgument(k, default_value=v) for k, v in args],
        DeclareLaunchArgument('config', default_value=''),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('domain_id', default_value='5'),
        SetEnvironmentVariable('ROS_DOMAIN_ID', LaunchConfiguration('domain_id')),
        Node(package='experimental_tools', executable='usv_sim.py', name='usv_sim', output='screen',
             parameters=[{k: LaunchConfiguration(k) for k, _ in args} | {'config': LaunchConfiguration('config')}]),
        IncludeLaunchDescription(PathJoinSubstitution([FindPackageShare('experimental_tools'), 'launch', 'view.launch.py']),
                                 launch_arguments={'domain_id': LaunchConfiguration('domain_id')}.items(),
                                 condition=IfCondition(LaunchConfiguration('rviz'))),
    ])

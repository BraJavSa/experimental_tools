"""RViz on the PC: model of the real vehicle (odometry) and of the reference, the whole plan, obstacles and pool.

  ros2 launch experimental_tools view.launch.py            (domain_id:=5 by default, as the vehicle)
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def model(name, hull, accent):
    xacro = PathJoinSubstitution([FindPackageShare('experimental_tools'), 'urdf', 'pladypos.urdf.xacro'])
    desc = ParameterValue(Command([FindExecutable(name='xacro'), ' ', xacro, f' hull:="{hull}" accent:="{accent}"']), value_type=str)
    return Node(package='robot_state_publisher', executable='robot_state_publisher', namespace=name, name='robot_state_publisher',
                parameters=[{'robot_description': desc, 'frame_prefix': f'{name}/'}])


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('domain_id', default_value='5'),
        DeclareLaunchArgument('rviz', default_value='true'),
        SetEnvironmentVariable('ROS_DOMAIN_ID', LaunchConfiguration('domain_id')),
        model('real', '0.92 0.93 0.95 1.0', '0.92 0.35 0.05 1.0'),     # white hull, orange details
        model('ref', '0.55 0.62 0.75 1.0', '0.15 0.39 0.92 1.0'),      # grey-blue, shown translucent in RViz
        Node(package='experimental_tools', executable='odom_tf.py', name='odom_tf'),
        Node(package='rviz2', executable='rviz2', name='rviz2',
             arguments=['-d', PathJoinSubstitution([FindPackageShare('experimental_tools'), 'config', 'experiments.rviz'])]),
    ])

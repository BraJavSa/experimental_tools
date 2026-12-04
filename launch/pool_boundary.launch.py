from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    """Pool walls, safety margin and figure-8 reference as RViz markers on /pool_boundary (GCS, frame odom)."""
    return LaunchDescription([
        Node(
            package='experimental_tools',
            executable='pool_boundary_publisher.py',
            name='pool_boundary_publisher',
            output='screen',
            parameters=[{'frame_id': 'odom', 'marker_topic': '/pool_boundary'}],
        ),
    ])

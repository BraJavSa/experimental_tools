"""Runs an experiment and records it on the vehicle (ROS_DOMAIN_ID 5).

  ros2 launch experimental_tools experiment.launch.py experiment:=t1    (openloop | sc1 | sc2 | sc3 | sc4 | t1 | t2 | t3 | lf)
  ros2 launch experimental_tools experiment.launch.py experiment:=sc2 vfrac:=0.6

Output: <output_dir>/<experiment>_<date>/ with the CSVs of the node and the rosbag (bag/) of the odometry, IMU,
thruster commands, reference, plan, markers and the data row of every control period. The launch ends by itself
when the experiment finishes (or with Ctrl+C, which stops the thrusters and closes the bag).
"""
import sys
import os

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction, RegisterEventHandler,
                            SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(__file__))
from common import load, run_dir  # noqa: E402


def setup(context):
    name = LaunchConfiguration('experiment').perform(context)
    cfg_path = LaunchConfiguration('config').perform(context)
    cfg = load(cfg_path)
    exp = cfg['experiments'][name]
    out = run_dir(cfg, name)
    exe_by_type = {'openloop': 'openloop_8.py', 'flat': 'flat_experiment.py', 'sta': 'sta_experiment.py', 'leader': 'leader_experiment.py'}
    exe = exe_by_type[exp['type']]
    node = Node(package='experimental_tools', executable=exe, name=name, output='screen', emulate_tty=True,
                parameters=[{'experiment': name, 'config': cfg_path, 'out_dir': out,
                             'vfrac': float(LaunchConfiguration('vfrac').perform(context))}])
    tp = cfg['topics']
    topics = [tp['odom'], tp['pwm'], tp['autonomous'], tp['reference'], tp['data'], tp['plan'], tp['markers'], tp.get('plan_heading', '/usv5/experiment/plan_heading'),
              '/usv5/imu/data', '/usv5/camera_pose', '/usv5/motor_feedback', '/tf', '/tf_static']
    if 'leader_topic' in exp:
        topics.append(exp['leader_topic'])
    # camera_pose: raw tag pose (bridged); motor_feedback: what the Arduino writes to the ESCs
    bag = ExecuteProcess(cmd=['ros2', 'bag', 'record', '-o', os.path.join(out, 'bag'), '--storage', 'mcap'] + topics,
                         output='screen', condition=IfCondition(LaunchConfiguration('record')))
    stop = RegisterEventHandler(OnProcessExit(target_action=node, on_exit=[EmitEvent(event=Shutdown(reason='experiment finished'))]))
    return [bag, node, stop]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('experiment', default_value='sc1', description='openloop | sc1 | sc2 | sc3 | sc4 | t1 | t2 | t3 | lf'),
        DeclareLaunchArgument('config', default_value='', description='experiments.yaml (default: the installed one)'),
        DeclareLaunchArgument('record', default_value='true', description='record a rosbag on this machine'),
        DeclareLaunchArgument('vfrac', default_value='-1.0',
                              description='flat experiments: initial durations at vfrac x top surge speed (0.66 m/s); <= 0 uses experiments.yaml'),
        DeclareLaunchArgument('domain_id', default_value='5'),
        SetEnvironmentVariable('ROS_DOMAIN_ID', LaunchConfiguration('domain_id')),
        OpaqueFunction(function=setup),
    ])

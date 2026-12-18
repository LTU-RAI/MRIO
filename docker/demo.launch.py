"""Headless MRIO demo: upstream static TFs + upstream nodes + synthetic radar/IMU stream.

    ros2 launch /ws/src/MRIO/docker/demo.launch.py [stage1:=true|false] [params:=default.yaml]

Set MRIO_DEMO_VERBOSE=1 to see the upstream nodes' own (very chatty) output on the console.

The upstream nodes are started exactly as in mrio/launch/mrio_launch.yml (``python3 <node>.py
--ros-args --params-file <config>``) so that their ``from ekf import EKF`` import resolves.
The simulator/evaluator exits when the trajectory is finished, which shuts the launch down.
"""

import os

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            Shutdown)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

SRC = os.environ.get("MRIO_SRC", "/ws/src/MRIO")
NODES_DIR = os.path.join(SRC, "mrio", "mrio")
# The upstream nodes log every IMU message at INFO; keep them in ~/.ros/log unless asked.
NODE_OUTPUT = "screen" if os.environ.get("MRIO_DEMO_VERBOSE", "0") == "1" else "log"


def _node(script, condition=None):
    params = PathJoinSubstitution(
        [FindPackageShare("mrio"), "config", LaunchConfiguration("params")])
    return ExecuteProcess(
        cmd=["python3", os.path.join(NODES_DIR, script), "--ros-args", "--params-file", params],
        cwd=NODES_DIR, output=NODE_OUTPUT, condition=condition)


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("stage1", default_value="true",
                              description="Run ekf_stage1 (IMU bias compensation)"),
        DeclareLaunchArgument("params", default_value="default.yaml"),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("mrio"), "launch", "static_tf_launch.py"]))),
        _node("filter_and_merge_pcl.py"),
        _node("estimate_ego_velocity_from_doppler.py"),
        _node("ekf_stage1.py", IfCondition(LaunchConfiguration("stage1"))),
        _node("ekf_stage2.py"),
        _node("mapping.py"),
        ExecuteProcess(
            cmd=["python3", os.path.join(SRC, "docker", "sim_radar_imu.py"),
                 "--stage1", LaunchConfiguration("stage1")],
            output="screen", on_exit=Shutdown()),
    ])

"""FERRO with ros2_control mock hardware (no simulator, no robot) + MoveIt + RViz.
Fastest way to try motion planning:  ros2 launch ferro_bringup mock.launch.py ee:=gripper_2f
  monitor:=true                 + FERRO monitor (plots + jog box: - / + per joint, keys, joint-array command)
  initial_positions_file:=...   start pose (default all 0 = arm straight up = zero pose)"""
import os, sys
sys.path.insert(0, os.path.dirname(__file__))
from ferro_common import common_args, robot_description, rsp, control_node, spawners, moveit, api, floor_scene, jog_panel  # noqa: E402
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    desc = robot_description("mock", {"initial_positions_file": LaunchConfiguration("initial_positions_file")})
    return LaunchDescription(common_args() + [
        DeclareLaunchArgument("monitor", default_value="false", description="FERRO monitor + jog box"),
        DeclareLaunchArgument("initial_positions_file", default_value=PathJoinSubstitution(
            [FindPackageShare("ferro_description"), "config", "initial_positions.yaml"])),
        Node(package="ferro_monitor", executable="ferro_monitor", output="screen",
             condition=IfCondition(LaunchConfiguration("monitor"))),
        Node(package="ferro_sdk", executable="ferro_plan_watch", name="ferro_plan_watch", output="screen"),
        rsp(desc), control_node(description=desc),
        OpaqueFunction(function=lambda ctx: spawners(ctx)),
        moveit("false"),
        api("mock", use_sim_time=False),
        floor_scene(),
        jog_panel(),
    ])

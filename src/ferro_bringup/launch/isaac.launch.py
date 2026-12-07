"""FERRO driven by NVIDIA Isaac Sim through topic_based_ros2_control.
In Isaac: import ferro_isaac.urdf (ros2 run ferro_description export_urdf.py --isaac) and add an
action graph publishing /isaac_joint_states and subscribing /isaac_joint_commands
(ROS2 Publish Joint State + ROS2 Subscribe Joint State -> Articulation Controller).
  ros2 launch ferro_bringup isaac.launch.py"""
import os, sys
sys.path.insert(0, os.path.dirname(__file__))
from ferro_common import common_args, robot_description, rsp, control_node, spawners, moveit, api, floor_scene, jog_panel  # noqa: E402
from launch import LaunchDescription
from launch.actions import OpaqueFunction


def generate_launch_description():
    desc = robot_description("isaac")
    return LaunchDescription(common_args() + [
        rsp(desc, use_sim_time=True), control_node([{"use_sim_time": True}], description=desc),
        OpaqueFunction(function=lambda ctx: spawners(ctx, use_sim_time=True, delay=2.0)),
        moveit("true"),
        api("isaac", use_sim_time=True),
        floor_scene(),
        jog_panel(),
    ])

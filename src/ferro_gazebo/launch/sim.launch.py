"""FERRO in Gazebo Harmonic + ros2_control + MoveIt + RViz.

  ros2 launch ferro_gazebo sim.launch.py
  ros2 launch ferro_gazebo sim.launch.py ee:=gripper_2f camera:=true
  ros2 launch ferro_gazebo sim.launch.py headless:=true moveit:=false     # physics only
"""
import os, sys
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription,
                            ExecuteProcess, OpaqueFunction, SetEnvironmentVariable, TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory

sys.path.insert(0, os.path.join(get_package_share_directory("ferro_bringup"), "launch"))
from ferro_common import common_args, robot_description, rsp, spawners, moveit, controllers_file, api, jog_panel  # noqa: E402


def gz_side(context):
    world = LaunchConfiguration("world").perform(context)
    headless = LaunchConfiguration("headless").perform(context).lower() == "true"
    camera = LaunchConfiguration("camera").perform(context).lower() == "true"
    gz_args = f"-r -v 2 {world}" + (" -s --headless-rendering" if headless else "")
    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare("ros_gz_sim"), "launch", "gz_sim.launch.py"])),
        launch_arguments={"gz_args": gz_args, "on_exit_shutdown": "true"}.items())
    # the physics model gets end stops 0.05 rad beyond the joint window (a joint resting exactly on a
    # Gazebo limit sticks there); ros2_control / MoveIt / SDK keep the exact window from /robot_description
    spawn_desc = robot_description("gz", {"controllers_file": controllers_file(), "sim_stop_margin": "0.05"})
    spawn = Node(package="ros_gz_sim", executable="create", output="screen",
                 parameters=[{"ferro_spawn_description": spawn_desc}],
                 arguments=["-param", "ferro_spawn_description", "-name", "ferro", "-allow_renaming", "false"])
    share = get_package_share_directory("ferro_gazebo")
    bridge = Node(package="ros_gz_bridge", executable="parameter_bridge", output="screen",
                  parameters=[{"config_file": os.path.join(share, "config",
                                                           "gz_bridge_camera.yaml" if camera else "gz_bridge.yaml"),
                               "use_sim_time": True}])
    out = [gz, spawn, bridge] + spawners(context, use_sim_time=True, after=spawn)
    if not headless:
        # point the Gazebo view at the arm (the default camera sits 8 m away)
        out.append(TimerAction(period=12.0, actions=[ExecuteProcess(cmd=[
            "gz", "service", "-s", "/gui/move_to/pose", "--reqtype", "gz.msgs.GUICamera",
            "--reptype", "gz.msgs.Boolean", "--timeout", "5000", "--req",
            "pose: {position: {x: 1.9, y: -1.55, z: 1.45}, "
            "orientation: {w: 0.3898, x: -0.1593, y: 0.0687, z: 0.9044}}"], output="log")]))
    return out


def generate_launch_description():
    desc = robot_description("gz", {"controllers_file": controllers_file()})
    share_parent = os.path.dirname(get_package_share_directory("ferro_description"))
    return LaunchDescription(common_args() + [
        DeclareLaunchArgument("world", default_value=PathJoinSubstitution(
            [FindPackageShare("ferro_gazebo"), "worlds", "ferro_cell.sdf"])),
        DeclareLaunchArgument("headless", default_value="false"),
        DeclareLaunchArgument("software_render", default_value="false",
                              description="true = CPU rendering (use if Gazebo shows no robot / black window in WSL)"),
        SetEnvironmentVariable("LIBGL_ALWAYS_SOFTWARE", "1", condition=IfCondition(LaunchConfiguration("software_render"))),
        AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", share_parent),
        rsp(desc, use_sim_time=True),
        OpaqueFunction(function=gz_side),
        moveit("true"),
        api("gz", use_sim_time=True),
        jog_panel(),
        # same table as the world -> MoveIt plans around it
        TimerAction(period=8.0, actions=[Node(
            package="ferro_bringup", executable="ferro_scene.py", output="screen",
            condition=IfCondition(LaunchConfiguration("moveit")))]),
    ])

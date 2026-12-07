"""Shared launch pieces for FERRO (imported by the launch files in this folder)."""
import os
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler, TimerAction
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

GRIPPERS = ("gripper_2f", "gripper_3f", "gripper_4f")


def common_args(moveit_default="true"):
    return [
        DeclareLaunchArgument("ee", default_value="none",
                              description="none|gripper_2f|gripper_3f|gripper_4f|welding_torch|laser_head"),
        DeclareLaunchArgument("camera", default_value="false", description="wrist RGB-D camera"),
        DeclareLaunchArgument("moveit", default_value=moveit_default, description="start move_group"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("mount_xyz", default_value="0 0 0"),
        DeclareLaunchArgument("mount_rpy", default_value="0 0 0"),
        DeclareLaunchArgument("floor", default_value="true",
                              description="add the floor (z = 0, the base plate) to MoveIt as an obstacle"),
        DeclareLaunchArgument("jog", default_value="true", description="open the collision-checked jog panel"),
        DeclareLaunchArgument("api", default_value="true",
                              description="ferro_api: /ferro/* services, /ferro/state, REST on api_port"),
        DeclareLaunchArgument("api_port", default_value="8080", description="REST port (0 = off)"),
        DeclareLaunchArgument("api_host", default_value="127.0.0.1",
                              description="127.0.0.1 = this PC (+ Windows via WSL), 0.0.0.0 = whole LAN"),
        DeclareLaunchArgument("api_token", default_value="", description="REST bearer token (empty = none)"),
    ]


def robot_description(mode, extra=None):
    xacro_file = PathJoinSubstitution([FindPackageShare("ferro_description"), "urdf", "ferro.urdf.xacro"])
    cmd = [FindExecutable(name="xacro"), " ", xacro_file, " ros2_control_mode:=", mode,
           " ee:=", LaunchConfiguration("ee"), " camera:=", LaunchConfiguration("camera"),
           " mount_xyz:='", LaunchConfiguration("mount_xyz"), "' mount_rpy:='", LaunchConfiguration("mount_rpy"), "'"]
    for k, v in (extra or {}).items():
        cmd += [f" {k}:=", v]
    return ParameterValue(Command(cmd), value_type=str)


def rsp(description, use_sim_time=False):
    return Node(package="robot_state_publisher", executable="robot_state_publisher", output="screen",
                parameters=[{"robot_description": description, "use_sim_time": use_sim_time,
                             "publish_frequency": 100.0}])


def controllers_file():
    return PathJoinSubstitution([FindPackageShare("ferro_description"), "config", "ros2_controllers.yaml"])


def control_node(extra_params=None, description=None):
    # Humble: ros2_control_node reads the URDF from its robot_description PARAMETER (Jazzy: from the topic)
    return Node(package="controller_manager", executable="ros2_control_node", output="screen",
                parameters=[controllers_file()] + ([{"robot_description": description}] if description is not None
                                                   else []) + (extra_params or []),
                remappings=[("~/robot_description", "/robot_description")])


def spawners(context, use_sim_time=False, after=None, delay=0.0):
    ee = context.launch_configurations["ee"]
    common = ["--controller-manager", "/controller_manager", "--controller-manager-timeout", "60"]
    nodes = [Node(package="controller_manager", executable="spawner", output="screen",
                  arguments=["joint_state_broadcaster", "arm_controller"] + common,
                  parameters=[{"use_sim_time": use_sim_time}])]
    if ee in GRIPPERS:
        pfile = os.path.join(FindPackageShare("ferro_description").perform(context),
                             "config", "gripper_controllers", f"{ee}.yaml")
        nodes.append(Node(package="controller_manager", executable="spawner", output="screen",
                          arguments=["gripper_controller", "-t", "joint_trajectory_controller/JointTrajectoryController",
                                     "-p", pfile] + common,
                          parameters=[{"use_sim_time": use_sim_time}]))
    if after is not None:
        return [RegisterEventHandler(OnProcessExit(target_action=after, on_exit=nodes))]
    if delay > 0:
        return [TimerAction(period=delay, actions=nodes)]
    return nodes


def moveit(use_sim_time="false"):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare("ferro_moveit_config"), "launch", "moveit.launch.py"])),
        launch_arguments={"ee": LaunchConfiguration("ee"), "camera": LaunchConfiguration("camera"),
                          "use_sim_time": use_sim_time, "rviz": LaunchConfiguration("rviz"),
                          "limits_file": LaunchConfiguration("limits_file", default="")}.items(),
        condition=IfCondition(LaunchConfiguration("moveit")))


def api(mode, use_sim_time=False):
    """High-level API node (ferro_sdk/ferro_api): ROS services + state topic + REST/JSON server."""
    return TimerAction(period=6.0, actions=[Node(
        package="ferro_sdk", executable="ferro_api", output="screen",
        parameters=[{"mode": mode, "use_sim_time": use_sim_time,
                     "http_port": ParameterValue(LaunchConfiguration("api_port"), value_type=int),
                     "http_host": LaunchConfiguration("api_host"),
                     "api_token": ParameterValue(LaunchConfiguration("api_token"), value_type=str)}],
        condition=IfCondition(LaunchConfiguration("api")))])


def floor_scene():
    """Floor in the MoveIt planning scene (no table) - the arm can never plan through the ground."""
    return TimerAction(period=10.0, actions=[Node(
        package="ferro_bringup", executable="ferro_scene.py", arguments=["--no-table"], output="screen",
        condition=IfCondition(LaunchConfiguration("floor")))])


def jog_panel():
    return TimerAction(period=12.0, actions=[Node(
        package="ferro_sdk", executable="ferro_jog", output="screen",
        condition=IfCondition(LaunchConfiguration("jog")))])

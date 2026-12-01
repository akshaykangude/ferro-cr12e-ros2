"""MoveIt 2 move_group (+ RViz MotionPlanning) for FERRO.

Included by ferro_bringup (mock / real / isaac) and ferro_gazebo (sim). Stand-alone:
  ros2 launch ferro_moveit_config moveit.launch.py ee:=gripper_2f use_sim_time:=false
RViz only (move_group already running, e.g. on another PC):
  ros2 launch ferro_moveit_config moveit.launch.py move_group:=false ee:=gripper_2f
Needs a running controller_manager with arm_controller (+ gripper_controller for grippers).
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
import os

from moveit_configs_utils import MoveItConfigsBuilder

ARM_JOINTS = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"]
EE_JOINTS = {
    "gripper_2f": ["ee_finger_left_joint", "ee_finger_right_joint"],
    "gripper_3f": ["ee_finger_1_joint", "ee_finger_2_joint", "ee_finger_3_joint"],
    "gripper_4f": ["ee_finger_1_joint", "ee_finger_2_joint", "ee_finger_3_joint", "ee_finger_4_joint"],
}


def build(context):
    ee = context.launch_configurations["ee"]
    camera = context.launch_configurations["camera"]
    use_sim_time = context.launch_configurations["use_sim_time"].lower() == "true"
    rviz = context.launch_configurations["rviz"].lower() == "true"
    run_move_group = context.launch_configurations["move_group"].lower() == "true"
    goal_gate = context.launch_configurations.get("goal_gate", "true").lower() == "true"
    limits_file = context.launch_configurations.get("limits_file", "")
    if limits_file:
        limits_file = os.path.expanduser(limits_file)
    rviz_config = context.launch_configurations["rviz_config"] or \
        FindPackageShare("ferro_moveit_config").perform(context) + "/config/moveit.rviz"

    desc = FindPackageShare("ferro_description").perform(context)
    cfg = (MoveItConfigsBuilder("ferro", package_name="ferro_moveit_config")
           .robot_description(file_path=f"{desc}/urdf/ferro.urdf.xacro",
                              mappings={"ros2_control_mode": "none", "ee": ee, "camera": camera,
                                        **({"limits_file": limits_file} if limits_file else {})})
           .robot_description_semantic(file_path="config/ferro.srdf.xacro",
                                       mappings={"ee": ee, "camera": camera})
           .robot_description_kinematics(file_path="config/kinematics.yaml")
           .joint_limits(file_path="config/joint_limits.yaml")
           .pilz_cartesian_limits(file_path="config/pilz_cartesian_limits.yaml")
           .trajectory_execution(file_path="config/moveit_controllers.yaml")
           .planning_pipelines(default_planning_pipeline="ompl",
                               pipelines=["ompl", "pilz_industrial_motion_planner"])
           .planning_scene_monitor(publish_robot_description=False,   # RSP publishes the full one (with ros2_control)
                                   publish_robot_description_semantic=True,
                                   publish_planning_scene=True)
           .to_moveit_configs())
    if limits_file:     # session window: MoveIt plans at planning_velocity (or 90 % of velocity), leaving
                        # headroom below the ros2_control clamp (velocity)
        import yaml
        with open(os.path.expanduser(limits_file)) as f:
            win = (yaml.safe_load(f) or {}).get("joint_limits", {})
        jl = cfg.joint_limits["robot_description_planning"]["joint_limits"]
        for j, e in win.items():
            if j in jl and "velocity" in e:
                vp = float(e.get("planning_velocity", 0.9 * float(e["velocity"])))
                jl[j]["max_velocity"] = min(jl[j].get("max_velocity", 1e9), vp)

    controllers = ["arm_controller"]
    scm = {"arm_controller": {"type": "FollowJointTrajectory", "action_ns": "follow_joint_trajectory",
                              "default": True, "joints": ARM_JOINTS}}
    if ee in EE_JOINTS:
        controllers.append("gripper_controller")
        scm["gripper_controller"] = {"type": "FollowJointTrajectory", "action_ns": "follow_joint_trajectory",
                                     "default": True, "joints": EE_JOINTS[ee]}
    execution = {
        "moveit_controller_manager": "moveit_simple_controller_manager/MoveItSimpleControllerManager",
        "moveit_simple_controller_manager": {"controller_names": controllers, **scm},
        "moveit_manage_controllers": False,
        "trajectory_execution.allowed_execution_duration_scaling": 1.3,
        "trajectory_execution.allowed_goal_duration_margin": 1.0,
        "trajectory_execution.allowed_start_tolerance": 0.02,
        "trajectory_execution.execution_duration_monitoring": True,
    }
    params = [cfg.to_dict(), execution, {"use_sim_time": use_sim_time}]

    nodes = []
    if run_move_group:
        nodes.append(Node(package="moveit_ros_move_group", executable="move_group", output="screen",
                          parameters=params, arguments=["--ros-args", "--log-level", "info"],
                          # goal gate: clear "not feasible" messages + range correction in front of move_group
                          remappings=[("move_action", "move_action_inner")] if goal_gate else []))
        if goal_gate:
            nodes.append(Node(package="ferro_sdk", executable="ferro_goal_gate", output="screen",
                              parameters=[{"use_sim_time": use_sim_time}]))
        nodes.append(Node(package="ferro_sdk", executable="ferro_workspace", output="screen",
                          parameters=[{"use_sim_time": use_sim_time}]))
    if rviz:
        nodes.append(Node(package="ferro_description", executable="joint_axes.py", output="log"))
        nodes.append(Node(package="rviz2", executable="rviz2", output="log",
                          arguments=["-d", rviz_config],
                          parameters=[cfg.robot_description, cfg.robot_description_semantic,
                                      cfg.robot_description_kinematics, cfg.planning_pipelines,
                                      cfg.joint_limits, {"use_sim_time": use_sim_time}]))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("ee", default_value="none"),
        DeclareLaunchArgument("camera", default_value="false"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("move_group", default_value="true",
                              description="false = RViz only (e.g. on a second PC / display)"),
        DeclareLaunchArgument("rviz_config", default_value="", description="custom .rviz file"),
        DeclareLaunchArgument("limits_file", default_value="", description="joint window yaml ('' = default)"),
        DeclareLaunchArgument("goal_gate", default_value="true",
                              description="check every MoveIt goal and explain why it is not feasible"),
        OpaqueFunction(function=build),
    ])

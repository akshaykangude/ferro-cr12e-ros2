"""View FERRO in RViz with joint sliders.

ros2 launch ferro_description display.launch.py ee:=gripper_2f camera:=true
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    args = [
        DeclareLaunchArgument("ee", default_value="none",
                              description="none|gripper_2f|gripper_3f|gripper_4f|welding_torch|laser_head"),
        DeclareLaunchArgument("camera", default_value="false"),
        DeclareLaunchArgument("prefix", default_value=""),
        DeclareLaunchArgument("gui", default_value="true", description="joint_state_publisher_gui sliders"),
        DeclareLaunchArgument("rviz", default_value="true"),
    ]
    xacro_file = PathJoinSubstitution([FindPackageShare("ferro_description"), "urdf", "ferro.urdf.xacro"])
    robot_description = ParameterValue(Command([
        FindExecutable(name="xacro"), " ", xacro_file,
        " ros2_control_mode:=none",
        " ee:=", LaunchConfiguration("ee"),
        " camera:=", LaunchConfiguration("camera"),
        " prefix:=", LaunchConfiguration("prefix"),
    ]), value_type=str)
    rviz_cfg = PathJoinSubstitution([FindPackageShare("ferro_description"), "rviz", "view.rviz"])
    return LaunchDescription(args + [
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": robot_description}], output="screen"),
        Node(package="joint_state_publisher_gui", executable="joint_state_publisher_gui",
             condition=IfCondition(LaunchConfiguration("gui"))),
        Node(package="joint_state_publisher", executable="joint_state_publisher",
             condition=UnlessCondition(LaunchConfiguration("gui"))),
        Node(package="ferro_description", executable="joint_axes.py", output="log",
             condition=IfCondition(LaunchConfiguration("rviz"))),
        Node(package="rviz2", executable="rviz2", arguments=["-d", rviz_cfg],
             condition=IfCondition(LaunchConfiguration("rviz"))),
    ])

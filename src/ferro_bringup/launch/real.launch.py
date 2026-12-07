"""FERRO real arm: CANalyst-II CAN bridge + ros2_control (topic hardware) + controllers + MoveIt.

  ros2 launch ferro_bringup real.launch.py                      # real CANalyst-II
  ros2 launch ferro_bringup real.launch.py transport:=sim       # whole real stack vs simulated drives
  ros2 launch ferro_bringup real.launch.py monitor:=true        # + live monitor window
  ros2 launch ferro_bringup real.launch.py bridge:=sdk           # FERRO SDK driver (PDO streaming, own process):
                                                                 # smooth ~100 Hz even over WSL / usbipd
  ros2 launch ferro_bringup real.launch.py limits_file:=$HOME/.ros/ferro_session_limits.yaml require_calibration:=false
                                   # first run on an unknown arm: window = captured pose +-20 deg (ferro_session)

The bridge starts DISABLED. Enable from the monitor (Enable button) or:
  ros2 service call /ferro_driver/enable std_srvs/srv/Trigger
"""
import os, sys
sys.path.insert(0, os.path.dirname(__file__))
from ferro_common import common_args, robot_description, rsp, control_node, spawners, moveit, api, floor_scene, jog_panel  # noqa: E402
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition, LaunchConfigurationEquals, LaunchConfigurationNotEquals
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    desc = robot_description("real", {"limits_file": LaunchConfiguration("limits_file")})
    driver_cfg = LaunchConfiguration("driver_config")
    return LaunchDescription(common_args() + [
        DeclareLaunchArgument("driver_config", default_value=PathJoinSubstitution(
            [FindPackageShare("ferro_driver"), "config", "ferro_driver.yaml"])),
        DeclareLaunchArgument("transport", default_value="canalyst", description="canalyst | sim"),
        DeclareLaunchArgument("bridge", default_value="can_bridge",
                              description="can_bridge (SDO streaming) | sdk (FERRO SDK driver, PDO streaming)"),
        DeclareLaunchArgument("sdk_mode", default_value="pdo", description="bridge:=sdk driver mode: pdo | pp"),
        DeclareLaunchArgument("monitor", default_value="false"),
        DeclareLaunchArgument("limits_file", default_value="",
                              description="joint window yaml for this session ('' = ferro_description/config/joint_limits.yaml)"),
        DeclareLaunchArgument("offsets_file", default_value="",
                              description="per-joint angle offsets in deg ('' = ~/.ros/ferro_joint_offsets.yaml if present)"),
        DeclareLaunchArgument("require_calibration", default_value="true",
                              description="false: allow motion before calibrate_zero (only with a captured session window!)"),
        Node(package="ferro_bringup", executable="ferro_sdk_bridge.py", name="ferro_driver", output="screen",
             condition=LaunchConfigurationEquals("bridge", "sdk"),
             parameters=[{"transport": LaunchConfiguration("transport"), "mode": LaunchConfiguration("sdk_mode")}]),
        Node(package="ferro_driver", executable="can_bridge", name="ferro_driver", output="screen",
             condition=LaunchConfigurationNotEquals("bridge", "sdk"),
             parameters=[driver_cfg, {"transport": LaunchConfiguration("transport"),
                                      "limits_file": LaunchConfiguration("limits_file"),
                                      "offsets_file": LaunchConfiguration("offsets_file"),
                                      "require_calibration": ParameterValue(
                                          LaunchConfiguration("require_calibration"), value_type=bool)}]),
        rsp(desc), control_node(description=desc),
        OpaqueFunction(function=lambda ctx: spawners(ctx, delay=2.0)),
        moveit("false"),
        api("real", use_sim_time=False),
        Node(package="ferro_sdk", executable="ferro_plan_watch", name="ferro_plan_watch", output="screen"),
        floor_scene(),
        jog_panel(),
        Node(package="ferro_monitor", executable="ferro_monitor", output="screen",
             condition=IfCondition(LaunchConfiguration("monitor"))),
    ])

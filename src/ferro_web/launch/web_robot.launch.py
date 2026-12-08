"""Robot + operator web page in one command (test on the Ubuntu PC, then on the NUC).

  ros2 launch ferro_web web_robot.launch.py                    # mock hardware + MoveIt + RViz + web page
  ros2 launch ferro_web web_robot.launch.py robot:=gz          # Gazebo + MoveIt + RViz + web page
  ros2 launch ferro_web web_robot.launch.py robot:=real        # REAL ARM (CANalyst) + web page
  ros2 launch ferro_web web_robot.launch.py robot:=none        # web page only (robot started elsewhere)
  ... rviz:=false  config:=/path/my_ferro_web.yaml

Then open http://localhost:8090 (or http://<this-PC-IP>:8090 from another PC / tablet).
"""
import os
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _robot(context):
    robot = LaunchConfiguration("robot").perform(context)
    rviz = LaunchConfiguration("rviz").perform(context)
    files = {"mock": ("ferro_bringup", "mock.launch.py"), "real": ("ferro_bringup", "real.launch.py"),
             "gz": ("ferro_gazebo", "sim.launch.py")}
    if robot not in files:
        return []
    pkg, f = files[robot]
    try:
        share = get_package_share_directory(pkg)
    except PackageNotFoundError:
        print("\n[ferro_web] robot:=%s needs the '%s' package, which is not in this workspace.\n"
              "            This repository supports robot:=mock (RViz + MoveIt) and robot:=real "
              "(CANalyst-II).\n            Gazebo (gz) is in the full FERRO_Product workspace.\n" % (robot, pkg))
        return []
    path = os.path.join(share, "launch", f)
    return [IncludeLaunchDescription(PythonLaunchDescriptionSource(path), launch_arguments=dict({"rviz": rviz}, **{k: v for k, v in context.launch_configurations.items()
        if k in ("offsets_file", "limits_file", "transport", "require_calibration", "ee")}).items())]


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory("ferro_web"), "config", "ferro_web.yaml")
    web = Node(package="ferro_web", executable="ferro_web", name="ferro_web", output="screen",
               parameters=[LaunchConfiguration("config")])
    return LaunchDescription([
        DeclareLaunchArgument("robot", default_value="mock", description="mock | gz | real | none"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("config", default_value=cfg),
        OpaqueFunction(function=_robot),
        TimerAction(period=3.0, actions=[web]),      # robot_description + ferro_api first
    ])

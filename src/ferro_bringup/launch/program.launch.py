"""Run a FERRO Studio program in ROS 2 with RViz - one command.

  ros2 launch ferro_bringup program.launch.py program:=$HOME/Test.json transport:=sim          # simulated drives
  ros2 launch ferro_bringup program.launch.py program:=$HOME/Test.json loops:=0                # REAL ARM, forever
  ros2 launch ferro_bringup program.launch.py program:=$HOME/Test.json record:=$HOME/recordings

Arguments: program (required), transport (canalyst | sim), loops (1, 0 = forever), speed_cap (default 0.25 =
FERRO Studio real-arm cap), record (folder, '' = off), rviz (true), start_delay (s until the program starts).
The arm starts DISABLED; the program enables it and disables it again at the end. Ctrl+C stops everything.
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory, get_package_prefix


def _program(ctx):
    lc = lambda k: LaunchConfiguration(k).perform(ctx)   # noqa: E731
    exe = os.path.join(get_package_prefix("ferro_bringup"), "lib", "ferro_bringup", "ferro_program.py")
    cmd = ["python3", exe, os.path.expanduser(lc("program")), "--loops", lc("loops")]
    if lc("speed_cap"):
        cmd += ["--speed-cap", lc("speed_cap")]
    if lc("record"):
        cmd += ["--record", os.path.expanduser(lc("record"))]
    return [TimerAction(period=float(lc("start_delay")),
                        actions=[ExecuteProcess(cmd=cmd, output="screen", name="ferro_program")])]


def generate_launch_description():
    share = get_package_share_directory("ferro_bringup")
    return LaunchDescription([
        DeclareLaunchArgument("program", description="FERRO Studio program .json"),
        DeclareLaunchArgument("transport", default_value="canalyst", description="canalyst (real arm) | sim"),
        DeclareLaunchArgument("loops", default_value="1", description="cycles, 0 = forever"),
        DeclareLaunchArgument("speed_cap", default_value="", description="max speed fraction ('' = 0.25)"),
        DeclareLaunchArgument("record", default_value="", description="folder for a recording ('' = off)"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("bridge", default_value="sdk", description="sdk (smooth PDO streaming) | can_bridge"),
        DeclareLaunchArgument("start_delay", default_value="15.0"),
        DeclareLaunchArgument("limits_file", default_value=os.path.join(share, "config", "program_limits.yaml")),
        DeclareLaunchArgument("offsets_file", default_value=""),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, "launch", "real.launch.py")),
            launch_arguments={"transport": LaunchConfiguration("transport"), "rviz": LaunchConfiguration("rviz"),
                              "jog": "false", "monitor": "false",
                              "limits_file": LaunchConfiguration("limits_file"), "bridge": LaunchConfiguration("bridge"),
                              "offsets_file": LaunchConfiguration("offsets_file")}.items()),
        OpaqueFunction(function=_program),
    ])

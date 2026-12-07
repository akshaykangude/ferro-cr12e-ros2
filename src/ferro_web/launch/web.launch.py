"""ros2 launch ferro_web web.launch.py [config:=/path/to/my_ferro_web.yaml]

Start it next to the robot (real.launch.py / mock.launch.py, which run ferro_api)."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory("ferro_web"), "config", "ferro_web.yaml")
    args = [DeclareLaunchArgument("config", default_value=cfg)]
    node = Node(package="ferro_web", executable="ferro_web", name="ferro_web", output="screen",
                parameters=[LaunchConfiguration("config")])
    return LaunchDescription(args + [node])

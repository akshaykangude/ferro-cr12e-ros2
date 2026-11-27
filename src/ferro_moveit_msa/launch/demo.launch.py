from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_demo_launch
from launch_ros.actions import Node


def generate_launch_description():
    moveit_config = (
        MoveItConfigsBuilder("ferro", package_name="ferro_moveit_msa")
        .planning_pipelines(default_planning_pipeline="ompl", pipelines=["ompl", "pilz_industrial_motion_planner"])
        .to_moveit_configs()
    )
    ld = generate_demo_launch(moveit_config)
    # FERRO extra: joint rotation axes in RViz ("JointAxes" display)
    ld.add_action(Node(package="ferro_description", executable="joint_axes.py", output="log"))
    return ld

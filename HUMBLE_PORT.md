# FERRO ROS 2 workspace v3.0.0 — ROS 2 Humble (Ubuntu 22.04)

This is the Humble version of `ferro_jazzy_ws` (which stays unchanged for Jazzy / WSL).
Setup on the Ubuntu PC: `bash setup_ubuntu_humble.sh` (see the script header).

## What changed from Jazzy

| Area | Jazzy (24.04) | Humble (22.04, this workspace) |
|---|---|---|
| Gazebo | Harmonic, `gz_ros2_control/GazeboSimSystem` | Fortress, `ign_ros2_control/IgnitionSystem`, plugin `libign_ros2_control-system.so` |
| World `ferro_cell.sdf` | `gz-sim-*-system`, SDF 1.10 | `ignition-gazebo-*-system`, SDF 1.9 |
| Bridge types | `gz.msgs.*` | `ignition.msgs.*` |
| Camera frame tag | `<gz_frame_id>` | `<ignition_frame_id>` |
| Resource path | `GZ_SIM_RESOURCE_PATH` | also `IGN_GAZEBO_RESOURCE_PATH` |
| GUI camera call | `gz service ... gz.msgs.GUICamera` | `ign service ... ignition.msgs.GUICamera` |
| ros2_control_node | URDF from `/robot_description` topic | URDF passed as `robot_description` parameter (`ferro_common.control_node`) |
| Gripper spawner | type from the param file | `-t joint_trajectory_controller/JointTrajectoryController` added |
| MoveIt OMPL pipeline | `planning_plugins` list + request/response adapters | `planning_plugin` + `default_planner_request_adapters/*` (`ompl_planning.yaml`) |
| Pilz pipeline | moveit default | `pilz_industrial_motion_planner_planning.yaml` added (Humble format) |
| Localhost-only ROS | `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` | `ROS_LOCALHOST_ONLY=1` |
| Python | 3.12 | 3.10 (all files checked to parse on 3.10) |
| Versions | 2.x | **3.0.0** on every package |

## Known differences to check on the first run

- `enforce_command_limits` (controller_manager, Jazzy) does not exist in Humble ros2_control: the limits are still
  applied by MoveIt, the FERRO SDK guard and the real-arm driver (`can_bridge` soft limits).
- Ruckig jerk smoothing is off in the OMPL pipeline (see the comment in `ompl_planning.yaml` to enable it).
- `topic_based_ros2_control` (real arm / Isaac): installed from apt if available, otherwise the setup script
  clones it into `src/`.
- Not part of this workspace: the compliance controller (FERRO Studio v3 feature). `ferro_compliance` here is the
  ISO 10218 / limits test runner, not compliance control.

## First test (together)

```bash
ros2 launch ferro_web web_robot.launch.py            # mock + MoveIt + RViz + web page  -> http://localhost:8090
ros2 launch ferro_web web_robot.launch.py robot:=gz  # Gazebo Fortress
```
Check: RViz plans and executes; the web page 3D view and graphs follow; jog from the page moves RViz/Gazebo;
`ros2 topic echo /ferro_web/joints_deg` shows data.

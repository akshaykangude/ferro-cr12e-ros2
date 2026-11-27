# FERRO compliance report

- target: **real-stack/sim-drives**
- time: 20261125_123413
- summary: PASS 10, PLANNED 3

| result | test | standard | details |
|---|---|---|---|
| PASS | limits.table<br>Master joint-window table is complete and valid |  |  |
| PASS | limits.urdf<br>Robot model (/robot_description) uses the master window |  |  |
| PASS | limits.ros2_control<br>ros2_control clamps every command to the window (enforce_command_limits) |  |  |
| PASS | limits.driver<br>Real-arm driver holds the same window (clamp + trip + drive 0x607D) |  |  |
| PASS | limits.current_inside<br>Arm is currently inside the window |  |  |
| PASS | limits.sdk_rejects<br>SDK / CLI / REST refuse a target outside the window (no motion) |  |  |
| PASS | limits.moveit_saturates<br>MoveIt never plans past the window (an outside goal is refused or capped at the limit) |  |  |
| PASS | limits.raw_command_clamped<br>A raw trajectory past the window (bypassing SDK + MoveIt) is stopped AT the limit |  |  |
| PASS | motion.velocity_limits<br>Full-speed moves stay within each joint's velocity limit |  |  |
| PASS | motion.stop_response<br>stop() halts a running move quickly and the arm holds position |  |  |
| PLANNED | iso10218.reduced_speed_tcp<br>TCP speed <= 250 mm/s in reduced-speed (teach) mode | ISO 10218-1:2011 5.6 | not implemented yet |
| PLANNED | iso15066.pfl_contact_force<br>Power & force limiting: contact force below body-region limits | ISO/TS 15066 Annex A | not implemented yet |
| PLANNED | iso10218.estop_category<br>E-stop stop category and stopping distance/time per joint | ISO 10218-1 5.5 / IEC 60204-1 | not implemented yet |

## Measurements

```json
{
 "limits.table": {
  "file": "/home/claude/ferro_jazzy_ws/install/ferro_description/share/ferro_description/config/joint_limits.yaml",
  "joint_1": {
   "lower_deg": -360.00084,
   "upper_deg": 360.00084,
   "velocity_rad_s": 2.0944
  },
  "joint_2": {
   "lower_deg": -360.00084,
   "upper_deg": 360.00084,
   "velocity_rad_s": 2.0944
  },
  "joint_3": {
   "lower_deg": -159.99846,
   "upper_deg": 159.99846,
   "velocity_rad_s": 2.0944
  },
  "joint_4": {
   "lower_deg": -360.00084,
   "upper_deg": 360.00084,
   "velocity_rad_s": 3.1416
  },
  "joint_5": {
   "lower_deg": -360.00084,
   "upper_deg": 360.00084,
   "velocity_rad_s": 3.1416
  },
  "joint_6": {
   "lower_deg": -360.00084,
   "upper_deg": 360.00084,
   "velocity_rad_s": 3.1416
  }
 },
 "limits.urdf": {},
 "limits.ros2_control": {},
 "limits.driver": {
  "drive_soft_limits": true,
  "limit_margin": 0.02,
  "joint_1": [
   -6.2832,
   6.2832
  ],
  "joint_2": [
   -6.2832,
   6.2832
  ],
  "joint_3": [
   -2.7925,
   2.7925
  ],
  "joint_4": [
   -6.2832,
   6.2832
  ],
  "joint_5": [
   -6.2832,
   6.2832
  ],
  "joint_6": [
   -6.2832,
   6.2832
  ]
 },
 "limits.current_inside": {
  "joint_1": 0.0,
  "joint_2": 0.0,
  "joint_3": 0.0,
  "joint_4": 0.0,
  "joint_5": 0.0,
  "joint_6": 0.0
 },
 "limits.sdk_rejects": {
  "message": "joint_6 = 6.3832 rad outside limits [-6.2832, 6.2832]"
 },
 "limits.moveit_saturates": {
  "moveit": "SUCCESS",
  "goal": 6.3832,
  "upper": 6.2832,
  "peak": 6.2822
 },
 "limits.raw_command_clamped": {
  "commanded": 6.5832,
  "upper": 6.2832,
  "peak": 6.2822,
  "controller": "Aborted due to path tolerance violation",
  "returned": true
 },
 "motion.velocity_limits": {
  "joint_1": {
   "peak_rad_s": 1.32904,
   "limit_rad_s": 2.0944,
   "ratio": 0.63457
  },
  "joint_2": {
   "peak_rad_s": 1.29817,
   "limit_rad_s": 2.0944,
   "ratio": 0.61983
  },
  "joint_3": {
   "peak_rad_s": 1.33695,
   "limit_rad_s": 2.0944,
   "ratio": 0.63834
  },
  "joint_4": {
   "peak_rad_s": 1.63019,
   "limit_rad_s": 3.1416,
   "ratio": 0.5189
  },
  "joint_5": {
   "peak_rad_s": 1.57802,
   "limit_rad_s": 3.1416,
   "ratio": 0.5023
  },
  "joint_6": {
   "peak_rad_s": 1.60676,
   "limit_rad_s": 3.1416,
   "ratio": 0.51145
  }
 },
 "motion.stop_response": {
  "stop_time_s": 0.12967,
  "drift_after_1s_rad": 0.0,
  "limit_s": 0.5
 },
 "iso10218.reduced_speed_tcp": {},
 "iso15066.pfl_contact_force": {},
 "iso10218.estop_category": {}
}
```

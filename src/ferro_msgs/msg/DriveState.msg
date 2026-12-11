# State of one Ferro 14R-12P-CAN CiA-402 joint drive (published by ferro_driver/can_bridge).
# Joint-side SI units unless noted. NaN = object not supported / not read yet.
string  joint            # joint name in the URDF (joint_1 ... joint_6)
uint8   channel          # 0 = CAN1, 1 = CAN2
uint8   node_id          # CANopen node id
bool    online           # answers SDO
bool    enabled          # CiA-402 "Operation enabled"
bool    fault            # statusword bit 3
bool    target_reached   # statusword bit 10
uint16  statusword       # 0x6041
string  state            # decoded CiA-402 state
int8    mode             # 0x6061 (1 = profile position)
uint16  error_code       # 0x603F
string  error_text       # decoded alarm (A.xx)
int32   position_counts  # 0x6064 raw encoder counts (motor side)
float64 position         # rad   (joint, zero-offset + direction applied)
float64 velocity         # rad/s (joint)
float64 torque_percent   # % of rated torque (0x6077 / 10)
float64 torque           # N*m at the joint (torque_percent * rated_torque / 100)
float64 current          # A or % rated (0x6078, see current_unit in ferro_driver.yaml)
float64 dc_voltage       # V   (0x6079)
float64 temperature      # degC (vendor object, optional)
float64 command          # rad  last position command sent
float64 following_error  # rad  command - position

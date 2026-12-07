# High-level robot state published by ferro_api on /ferro/state (same in mock / Gazebo / real / Isaac).
std_msgs/Header header
string   mode                 # mock | gz | real | isaac | unknown
bool     ready                # accepts motion (real: driver armed; simulation: always true)
bool     moving               # a motion requested through ferro_api / SDK is running
string   message              # last event / error
string[] joint_names
float64[] position            # rad
float64[] velocity            # rad/s
float64[] effort              # N*m
geometry_msgs/Pose tcp_pose   # TCP in base_frame
string   base_frame
string   tcp_frame
float64  gripper              # 0 = closed ... 1 = open (NaN = no gripper)

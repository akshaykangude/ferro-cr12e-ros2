std_msgs/Header header
bool       armed            # bridge accepts motion commands
bool       calibrated       # zero offsets loaded
float64    loop_hz          # measured CAN update rate
string     message          # last event / safety reason
DriveState[] drives

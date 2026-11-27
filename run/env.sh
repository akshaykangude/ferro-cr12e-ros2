# common environment for the FERRO run scripts (sourced)
export SRC=/mnt/c/Users/AKSHAY/Documents/project/ferro_jazzy_ws
export WS=$HOME/ferro_jazzy_ws
export LOGS=$SRC/run/logs
export PYTHONUNBUFFERED=1
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp   # same as ~/.bashrc
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}
mkdir -p "$LOGS"
source /opt/ros/jazzy/setup.bash
[ -f "$WS/install/setup.bash" ] && source "$WS/install/setup.bash"

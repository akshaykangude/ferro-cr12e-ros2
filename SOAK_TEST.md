# FERRO soak test (endless program loop + recording)

Robot + web page must run first (terminal 1):

    ferro
    ros2 launch ferro_web web_robot.launch.py robot:=real offsets_file:=$HOME/ferro_humble_ws/joint_offsets.yaml

Soak test (terminal 2):

    bash ~/ferro_humble_ws/run/soak_test.sh                        # Demo_Small_J4zero, 60 min, speed 0.15
    bash ~/ferro_humble_ws/run/soak_test.sh Demo_Small_J4zero 120  # 2 hours
    bash ~/ferro_humble_ws/run/soak_test.sh Demo_Cycle 30 0.1      # other program, 30 min, speed 0.1

It logs in as operator (password from src/ferro_web/config/ferro_web.yaml), enables, goes to zero,
starts recording `soak_<program>_<date>`, runs the program forever and stops both after the time.
Ctrl+C stops at once and saves the recording. E-STOP (page / arm) always works.

Results:
- web page: Graphs > recording > Open graph (position, velocity, acceleration, torque; All / zoom / scroll)
- CSV (every sample, 20 Hz): ~/.ferro_web/recordings/soak_<program>_<date>.csv
- faults during the run: Errors tab

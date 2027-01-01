#!/bin/bash
# The ordering cases of REPLICATION_LOG.md (about 2 min): three small plans, then the ROS nodes with one agent paused for 16 s.
# The exit code is 0 only if no case shows a problem (with the released code it is 1).
source /opt/ros/humble/setup.bash; source /ws/install/setup.bash
export ROS_LOCALHOST_ONLY=1
python3 /demo/switch_cases.py; A=$?
python3 /demo/ros_stop_case.py full_maze 10 9 4 16; B=$?
exit $(( A || B ))

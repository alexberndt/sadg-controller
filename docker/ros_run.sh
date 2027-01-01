#!/bin/bash
# ros_run.sh <roadmap> <agents> <limit in s> <out dir> [launch command]: default is upstream scenario.launch.xml, checked by ros_monitor.py
source /opt/ros/humble/setup.bash; source /ws/install/setup.bash
export ROS_LOG_DIR=$4/roslog ROS_LOCALHOST_ONLY=1
python3 /demo/ros_monitor.py "$1" "$2" "$3" "$4/ros_$1_$2.json" & MON=$!
sleep 3
timeout -s INT -k 20 $(( $3 + 20 )) ros2 launch ${5:-sadg_controller scenario.launch.xml} agent_count:="$2" roadmap:="$1" \
  > "$4/launch_$1_$2.log" 2>&1 & LAUNCH=$!
wait $MON; CODE=$?
kill -INT $LAUNCH; wait $LAUNCH
grep -E 'Error|Traceback|has died' "$4/launch_$1_$2.log" | sort | uniq -c | head -5
rm -rf "$4/roslog"
exit $CODE

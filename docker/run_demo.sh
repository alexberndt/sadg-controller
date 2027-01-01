#!/bin/bash
# Headless demo (about 4 min): upstream nodes with 8 agents (as in the README, but the controller starts 10 s later), then the simulator with
# brute-force checks and two 30-agent plans. The PASS covers only these seeds; the ordering cases of the log are in switch_cases.py and ros_stop_case.py.
source /opt/ros/humble/setup.bash; source /ws/install/setup.bash
OUT=${OUT_DIR:-$(mktemp -d)}; mkdir -p "$OUT"; export MPLCONFIGDIR=$OUT/.mpl
bash /demo/ros_run.sh test 8 240 "$OUT" "/demo/large_fleet.launch.py agent_step:=0.04 controller_delay:=10"
python3 /demo/sadg_sim.py --roadmaps test cover --agents 8 --seeds 0 4 --delays 10 25 --brute 8 --minutes 2 --out "$OUT/small.jsonl"
python3 /demo/sadg_sim.py --roadmaps warehouse full_maze --agents 30 --seeds 0 1 --delays 10 50 --minutes 4 --out "$OUT/fleet.jsonl"
python3 /demo/summarise.py "$OUT" small.jsonl fleet.jsonl; CODE=$?
rm -rf "$OUT/.mpl"; echo "[demo] outputs in $OUT"; exit $CODE

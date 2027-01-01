"""Run the released ROS nodes and pause ONE agent process (SIGSTOP) while it drives one step of its route.

usage: ros_stop_case.py <roadmap> <agents> <agent to pause> <step of its route, from 0> <pause in s>
The nodes are started as in scenario.launch.xml, without the drawing node; the controller starts when all agents publish.
Exit code 0: all agents arrive and no two agents come closer than one cell (2.5 m); 1: otherwise.
"""
import json
import math
import os
import signal
import subprocess
import sys
import tempfile
import time

import rclpy
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from geometry_msgs.msg import Pose

from sadg_controller.mapf.roadmap import Roadmap
from start_poses import StartPoses


def main():
    name, count, paused, step, pause = sys.argv[1], int(sys.argv[2]), int(sys.argv[3]), int(sys.argv[4]), float(sys.argv[5])
    path = f"{get_package_share_directory('sadg_controller')}/data/roadmaps/{name}/"
    nodes = f"{get_package_prefix('sadg_controller')}/lib/sadg_controller"
    out = os.environ.get("OUT_DIR") or tempfile.mkdtemp()
    roadmap = Roadmap(path)  # seeds `random` with 1, so these are the starts and goals of the controller
    dims = roadmap.get_dimensions()["dimensions"]
    draw = [[(c * dims["resolution"] + dims["x_offset"], -r * dims["resolution"] + dims["y_offset"])
             for r, c in (p.get_row_col() for p in roadmap.random_locations(count))] for _ in range(2)]
    starts, goals = draw
    pose, placed, state, track = {}, set(), {"goals": 0, "stop": None, "cont": None}, []
    rclpy.init()
    node = rclpy.create_node("stop_case")

    def on_pose(i):
        def store(msg):
            pose[i] = (msg.position.x, msg.position.y)
            if math.dist(pose[i], starts[i]) < 1e-6:
                placed.add(i)
        return store

    def on_goal(_msg):
        state["goals"] += 1
        if state["goals"] == step + 1 and pause > 0:
            state["stop"] = time.time() + 0.5  # in the middle of the step

    keep = [node.create_subscription(Pose, f"/agent{i}/current", on_pose(i), 10) for i in range(count)]
    keep.append(node.create_subscription(Pose, f"/agent{paused}/goal", on_goal, 10))
    helper = StartPoses(node, count, placed)
    with open(f"{out}/nodes.log", "w", encoding="utf-8") as log:
        agents = [subprocess.Popen([f"{nodes}/agent", "--ros-args", "-r", f"__node:=agent{i}", "-p", f"agent_ns:=agent{i}"],
                                   stdout=log, stderr=log) for i in range(count)]
        ready = time.time() + 60  # all agents must run before the controller publishes their start poses
        while len(pose) < count and time.time() < ready:
            rclpy.spin_once(node, timeout_sec=0.02)
        time.sleep(3)
        controller = subprocess.Popen([f"{nodes}/controller", "--ros-args", "-p", f"agent_count:={count}", "-p",
                                       f"roadmap_path:={path}", "-p", "ecbs_sub_factor:=1.8"], stdout=log, stderr=log)
        begin, tick, arrived, closest = time.time(), 0, 0, (math.inf,)
        while time.time() - begin < 150 and arrived < count and controller.poll() is None:
            rclpy.spin_once(node, timeout_sec=0.02)
            helper.check()
            now = time.time()
            if state["stop"] and now >= state["stop"]:
                agents[paused].send_signal(signal.SIGSTOP)
                state.update(stop=None, cont=now + pause)
                print(f"[stop] {now - begin:5.1f} s: agent{paused} paused at {pose[paused]}")
            if state["cont"] and now >= state["cont"]:
                agents[paused].send_signal(signal.SIGCONT)
                state["cont"] = None
                print(f"[stop] {now - begin:5.1f} s: agent{paused} continues")
            if now < tick or len(placed) < count:
                continue
            tick = now + 0.05
            arrived = sum(math.dist(pose[i], goals[i]) < 1e-6 for i in range(count))
            track.append([round(now - begin, 2)] + [pose[i] for i in range(count)])
            closest = min([closest] + [(math.dist(pose[i], pose[j]), j, i, round(now - begin, 1)) for i in range(count) for j in range(i)])
        alive = controller.poll() is None
        for p in agents + [controller]:
            if p.poll() is None:
                p.send_signal(signal.SIGCONT)
                p.send_signal(signal.SIGINT)
        for p in agents + [controller]:
            try:
                p.wait(10)
            except subprocess.TimeoutExpired:
                p.kill()
    node.destroy_node()
    rclpy.shutdown()
    ok = alive and arrived == count and closest[0] > 2.4
    with open(f"{out}/stop_case.json", "w", encoding="utf-8") as stream:
        json.dump({"argv": sys.argv[1:], "closest": closest, "arrived": arrived, "controller_alive": alive, "track": track}, stream)
    print(f"[stop] start poses received {len(placed)}/{count} (sent again to {len(helper.resent)}), arrived {arrived}/{count}, controller running: {alive}")
    if len(closest) > 1:
        print(f"[stop] smallest distance {closest[0]:.2f} m, agent{closest[1]} and agent{closest[2]} at {closest[3]} s (one cell is 2.5 m)")
    print("[stop] RESULT:", "no collision" if ok else "NOT ok")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())

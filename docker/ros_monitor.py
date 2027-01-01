"""Record the agents' poses of a running scenario.launch.xml and check arrival and the closest distance."""
import json
import math
import os
import sys
import time

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Pose

from sadg_controller.mapf.roadmap import Roadmap
from start_poses import StartPoses


def main():
    name, count, limit, out = sys.argv[1], int(sys.argv[2]), float(sys.argv[3]), sys.argv[4]
    # roadmap.py seeds `random` with 1 at import, so the same draws give the controller's starts and goals
    roadmap = Roadmap(f"{get_package_share_directory('sadg_controller')}/data/roadmaps/{name}")
    dims = roadmap.get_dimensions()["dimensions"]

    def metres(loc):
        row, col = loc.get_row_col()
        return (col * dims["resolution"] + dims["x_offset"], -row * dims["resolution"] + dims["y_offset"])

    starts = [metres(p) for p in roadmap.random_locations(count)]
    goals = [metres(p) for p in roadmap.random_locations(count)]
    pose, at_start, messages = {}, set(), [0] * count
    rclpy.init()
    node = rclpy.create_node("replication_monitor")

    def callback(index):
        def store(msg):
            pose[index] = (msg.position.x, msg.position.y)
            messages[index] += 1
            if math.dist(pose[index], starts[index]) < 1e-6:
                at_start.add(index)
        return store

    subs = [node.create_subscription(Pose, f"/agent{i}/current", callback(i), 10) for i in range(count)]
    helper = StartPoses(node, count, at_start)
    begin = time.time()
    closest, pair, samples, track, arrived = math.inf, None, 0, [], 0
    next_sample = begin
    while time.time() - begin < limit:
        rclpy.spin_once(node, timeout_sec=0.05)
        helper.check()
        if time.time() < next_sample or len(pose) < count:
            continue
        next_sample = time.time() + 0.1
        arrived = sum(math.dist(pose[i], goals[i]) < 1e-6 for i in range(count))
        if len(at_start) == count:
            samples += 1
            track.append([round(time.time() - begin, 2)] + [[round(c, 3) for c in pose[i]] for i in range(count)])
            for i in range(count):
                for j in range(i):
                    gap = math.dist(pose[i], pose[j])
                    if gap < closest:
                        closest, pair = gap, (j, i, round(time.time() - begin, 1))
        if arrived == count and (samples > 20 or len(at_start) < count):
            break
    ok = arrived == count and len(at_start) == count and closest >= 2.4
    result = {"roadmap": name, "agents": count, "arrived": arrived, "seen_at_start": len(at_start), "start_pose_sent_again": len(helper.resent),
              "closest_m": round(closest, 3) if pair else None, "closest_pair_time": pair, "samples": samples,
              "seconds": round(time.time() - begin, 1), "min_messages": min(messages), "load": os.getloadavg()[0], "ok": ok}
    print("[ros] " + json.dumps(result))
    with open(out, "w", encoding="utf-8") as stream:
        json.dump(dict(result, starts=starts, goals=goals, track=track, subscriptions=len(subs)), stream)
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()

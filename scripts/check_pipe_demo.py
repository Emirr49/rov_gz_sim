#!/usr/bin/env python3
"""V-06: run examples/follow_pipe_demo.py and check with ground truth that the vehicle
actually followed the pipe to the first corner.

Needs the pool sim with the bottom camera as main camera:
  ros2 launch rov_sim sim.launch.py world:=tac_pool.sdf x:=-3.5 y:=-1.5 z:=-1 camera_main:=bottom

Pass = demo exits 0, cross-track error from the first pipe leg stays small, and the
vehicle ends near the corner. Trajectory -> ~/.ros/rov_sim/pipe_demo_track.csv
Pipe geometry below must match worlds/tac_pool.sdf.
"""
import os
import subprocess
import sys
import threading

import rclpy
import yaml
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node

REPO_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PIPE_Y = -1.5               # first leg runs along x at this y
CORNER = (2.5, -1.5)
MAX_CROSS_TRACK_M = 0.5
MAX_CORNER_DIST_M = 0.8
MIN_PROGRESS_M = 4.0        # distance travelled along the pipe
OUT = os.path.expanduser("~/.ros/rov_sim/pipe_demo_track.csv")


def main():
    contract_path = os.path.join(REPO_DIR, "config", "interface_contract.yaml")
    topic = yaml.safe_load(open(contract_path))["ground_truth"]["pose_topic"]

    rclpy.init()
    node = Node("pipe_demo_check")
    track = []
    node.create_subscription(PoseStamped, topic,
                             lambda m: track.append((m.pose.position.x, m.pose.position.y,
                                                     m.pose.position.z)), 10)
    spin = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin.start()

    demo = subprocess.run([sys.executable, os.path.join(REPO_DIR, "examples", "follow_pipe_demo.py"),
                           "--contract", contract_path])
    node.destroy_node()
    rclpy.shutdown()

    if not track:
        sys.exit(f"[check] FAIL: no ground truth on {topic}")
    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    with open(OUT, "w") as f:
        f.write("x,y,z\n" + "".join(f"{x:.3f},{y:.3f},{z:.3f}\n" for x, y, z in track))

    on_leg = [p for p in track if p[0] < CORNER[0] - 0.3 and p[2] < -1.0]   # submerged, before the corner
    cross = max(abs(y - PIPE_Y) for _, y, _ in on_leg) if on_leg else float("inf")
    end = track[-1]
    corner_dist = ((end[0] - CORNER[0]) ** 2 + (end[1] - CORNER[1]) ** 2) ** 0.5
    progress = end[0] - track[0][0]

    checks = [
        (demo.returncode == 0, f"demo exit code {demo.returncode}"),
        (cross <= MAX_CROSS_TRACK_M, f"max cross-track {cross:.2f} m (<= {MAX_CROSS_TRACK_M})"),
        (progress >= MIN_PROGRESS_M, f"progress along pipe {progress:.2f} m (>= {MIN_PROGRESS_M})"),
        (corner_dist <= MAX_CORNER_DIST_M, f"end ({end[0]:.2f}, {end[1]:.2f}) is {corner_dist:.2f} m "
                                           f"from the corner (<= {MAX_CORNER_DIST_M})"),
    ]
    for ok, text in checks:
        print(f"[{'ok' if ok else 'FAIL'}] {text}")
    print(f"[check] trajectory: {OUT} ({len(track)} poses)")
    passed = all(ok for ok, _ in checks)
    print("PASS" if passed else "FAIL")
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
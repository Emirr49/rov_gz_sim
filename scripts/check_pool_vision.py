#!/usr/bin/env python3
"""Pool vision check: the bottom camera sees the pipe (HSV mask) and an ArUco marker.

Run while `sim.launch.py world:=tac_pool.sdf` is up. Teleports the vehicle over the
first pipe leg (gz set_pose), grabs one bottom-camera frame and runs the same detection
our mission code uses. Annotated frame -> ~/.ros/rov_sim/pool_check.png

Usage: scripts/check_pool_vision.py [--pose X Y Z] [--no-teleport] [--contract ...]
Exit code 0 = pipe and marker found.
"""
import argparse
import os
import subprocess
import sys
import time

import cv2
import numpy as np
import rclpy
import yaml
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

REPO_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
# Mission pipe thresholds (OpenCV HSV, H 0-179)
HSV_LO = (15, 101, 143)
HSV_HI = (82, 255, 255)
MIN_PIPE_PIXELS = 500
ARUCO_DICT = cv2.aruco.DICT_ARUCO_ORIGINAL
OUT = os.path.expanduser("~/.ros/rov_sim/pool_check.png")


def teleport(world, model, x, y, z):
    req = f'name: "{model}", position: {{x: {x}, y: {y}, z: {z}}}, orientation: {{w: 1}}'
    subprocess.run(["gz", "service", "-s", f"/world/{world}/set_pose", "--reqtype", "gz.msgs.Pose",
                    "--reptype", "gz.msgs.Boolean", "--timeout", "3000", "--req", req],
                   check=True, capture_output=True)


def grab(topic, after):
    """First frame stamped after `after` (monotonic), as BGR."""
    rclpy.init()
    node = Node("pool_vision_check")
    frame = []
    node.create_subscription(Image, topic,
                             lambda m: frame.append(m) if time.monotonic() > after else None,
                             qos_profile_sensor_data)
    deadline = time.monotonic() + 10
    while not frame and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.shutdown()
    if not frame:
        sys.exit(f"[vision] FAIL: no image on {topic}")
    return CvBridge().imgmsg_to_cv2(frame[0], "bgr8")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--contract", default=os.path.join(REPO_DIR, "config", "interface_contract.yaml"))
    ap.add_argument("--pose", nargs=3, type=float, default=[-2.5, -1.4, -1.8], metavar=("X", "Y", "Z"))
    ap.add_argument("--world", default="tac_pool")
    ap.add_argument("--model", default="bluerov2")
    ap.add_argument("--no-teleport", action="store_true")
    args = ap.parse_args()
    topic = yaml.safe_load(open(args.contract))["cameras"]["bottom"]["image_topic"]

    if not args.no_teleport:
        teleport(args.world, args.model, *args.pose)
    img = grab(topic, after=time.monotonic() + 0.5)   # skip frames rendered before the teleport

    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, HSV_LO, HSV_HI)
    pipe_px = int(np.count_nonzero(mask))
    detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(ARUCO_DICT),
                                       cv2.aruco.DetectorParameters())
    corners, ids, _ = detector.detectMarkers(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY))
    ids = [] if ids is None else sorted(ids.flatten().tolist())

    vis = img.copy()
    vis[mask > 0] = (0.5 * vis[mask > 0] + (0, 127, 0)).astype(np.uint8)
    cv2.aruco.drawDetectedMarkers(vis, corners)
    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    cv2.imwrite(OUT, vis)

    pipe_ok, marker_ok = pipe_px >= MIN_PIPE_PIXELS, bool(ids)
    print(f"[{'ok' if pipe_ok else 'FAIL'}] pipe mask: {pipe_px} px (need >= {MIN_PIPE_PIXELS})")
    print(f"[{'ok' if marker_ok else 'FAIL'}] aruco ids: {ids}")
    print(f"[vision] annotated frame: {OUT}")
    print("PASS" if pipe_ok and marker_ok else "FAIL")
    return 0 if pipe_ok and marker_ok else 1


if __name__ == "__main__":
    sys.exit(main())
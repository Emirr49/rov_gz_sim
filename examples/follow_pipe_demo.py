#!/usr/bin/env python3
"""Example mission client: follow the pipe to its first corner.

Written like code in an external mission repo: it touches the vehicle only through the
interface contract (pymavlink on the `missions` port + the main camera topic), never
through anything sim-specific. Point it at the real vehicle and it would do the same.

  1. ALT_HOLD, arm, descend to --depth
  2. each frame: HSV-mask the pipe, fit a line to it in the lower half of the image
     -> yaw to align, strafe to centre, go forward
  3. when the pipe in the middle of the image turns sideways: corner reached, stop, disarm

Run the sim with the bottom camera as main camera:
  ros2 launch rov_sim sim.launch.py world:=tac_pool.sdf x:=-3.5 y:=-1.5 z:=-1 camera_main:=bottom
  examples/follow_pipe_demo.py
Exit code 0 = corner reached.
"""
import argparse
import math
import os
import sys
import time

import cv2
import numpy as np
import rclpy
import yaml
from cv_bridge import CvBridge
from pymavlink import mavutil
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

REPO_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
HSV_LO, HSV_HI = (15, 101, 143), (82, 255, 255)   # pipe colour
MIN_PIPE_PX = 300          # smaller blobs are not pipe
MIN_ELONGATION = 3.0       # pipe blob length / width
CONTROL_HZ = 10
# MANUAL_CONTROL is -1000..1000 (z: 0..1000, 500 neutral); ArduSub scales it by the pilot gain
FORWARD = 600
K_YAW = 1200.0             # per rad of pipe angle
K_LATERAL = 2.0            # per pixel of pipe offset
MAX_CMD = 1000


def udp_listen_url(out_url):
    _, host, port = out_url.split(":")
    return f"udpin:{host}:{port}"


def clamp(v, lim=MAX_CMD):
    return int(max(-lim, min(lim, v)))


class Camera(Node):
    """Keeps the latest frame of the main camera."""

    def __init__(self, topic):
        super().__init__("follow_pipe_demo")
        self.bridge, self.frame = CvBridge(), None
        self.create_subscription(Image, topic, self._on_image, qos_profile_sensor_data)

    def _on_image(self, msg):
        self.frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")


def pipe_line(mask, min_len):
    """(angle, offset_px) of the biggest pipe-like blob in a mask region, or None.
    angle: 0 = pipe points straight up the image (= ahead), + = leans right.
    offset: + = pipe right of the image centre column, measured at the region's centre row.
    A blob only counts as pipe if it is elongated (an end cap or a speck is not a direction)."""
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    if not contours:
        return None
    blob = max(contours, key=cv2.contourArea)
    if cv2.contourArea(blob) < MIN_PIPE_PX:
        return None
    w, h = cv2.minAreaRect(blob)[1]
    if max(w, h) < min_len or max(w, h) < MIN_ELONGATION * min(w, h):
        return None
    vx, vy, x0, y0 = cv2.fitLine(blob.reshape(-1, 2).astype(np.float32),
                                 cv2.DIST_L2, 0, 0.01, 0.01).flatten()
    ## cv2.DIST_L2 l2 norm (oklid)
    if vy > 0:                       # make the direction point up the image
        vx, vy = -vx, -vy
    angle = math.atan2(vx, -vy)
    row = mask.shape[0] / 2
    x_at_row = x0 + (row - y0) * vx / vy if abs(vy) > 1e-3 else x0
    return angle, x_at_row - mask.shape[1] / 2


def sideways(mask):
    """True if a long pipe segment runs mostly across this region (a corner)."""
    line = pipe_line(mask, min_len=mask.shape[1] / 4)
    return line is not None and abs(line[0]) > math.radians(60)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--contract", default=os.path.join(REPO_DIR, "config", "interface_contract.yaml"))
    ap.add_argument("--depth", type=float, default=1.8, help="cruise depth [m]")
    ap.add_argument("--timeout", type=float, default=180.0)
    args = ap.parse_args()
    c = yaml.safe_load(open(args.contract))

    rclpy.init()
    cam = Camera(c["cameras"]["main"]["image_topic"])
    mav = mavutil.mavlink_connection(udp_listen_url(c["mavlink"]["outputs"]["missions"]),
                                     source_system=c["mavlink"]["gcs_sysid"])
    mav.wait_heartbeat(timeout=30)
    print(f"[demo] vehicle sys {mav.target_system}, camera {c['cameras']['main']['image_topic']}")
    mav.mav.request_data_stream_send(mav.target_system, mav.target_component,
                                     mavutil.mavlink.MAV_DATA_STREAM_ALL, 10, 1)
    deadline = time.time() + args.timeout
    depth = None

    def send(x=0, y=0, z=500, r=0):
        mav.mav.manual_control_send(mav.target_system, x, y, z, r, 0)

    def poll():
        nonlocal depth
        while (msg := mav.recv_match(blocking=False)) is not None:
            if msg.get_type() == "VFR_HUD":
                depth = -msg.alt
        rclpy.spin_once(cam, timeout_sec=0)

    def finish(code, text):
        send()
        mav.arducopter_disarm()
        print(f"[demo] {text}")
        cam.destroy_node()
        rclpy.shutdown()
        return code

    mav.set_mode("ALT_HOLD")
    while not mav.motors_armed():
        if time.time() > deadline:
            return finish(1, "FAIL: could not arm")
        send()
        mav.arducopter_arm()
        mav.recv_match(type="HEARTBEAT", blocking=True, timeout=1)
    print("[demo] armed in ALT_HOLD, descending")

    while depth is None or depth < args.depth:
        if time.time() > deadline:
            return finish(1, "FAIL: timeout while descending")
        send(z=150)
        poll()
        time.sleep(1 / CONTROL_HZ)
    print(f"[demo] at {depth:.2f} m, following the pipe")

    lost_since = None
    while time.time() < deadline:
        t0 = time.time()
        poll()
        if cam.frame is None:
            send()
            continue ## skips to next iter on while loop since no camera data
        mask = cv2.inRange(cv2.cvtColor(cam.frame, cv2.COLOR_BGR2HSV), HSV_LO, HSV_HI)
        h = mask.shape[0]
        top, middle, bottom = mask[: h // 3], mask[h // 3: 2 * h // 3], mask[h // 2:]

        if sideways(middle):
            return finish(0, f"corner reached at depth {depth:.2f} m, stopping. PASS")

        line = pipe_line(bottom, min_len=h / 4)
        if line is None:
            lost_since = lost_since or time.time()
            if time.time() - lost_since > 10:
                return finish(1, "FAIL: pipe lost for 10 s")
            # pipe only ahead (e.g. at its start): creep towards it, else hold (ALT_HOLD keeps depth)
            ys, xs = np.nonzero(top)
            if len(xs) >= MIN_PIPE_PX:
                send(x=FORWARD // 2, y=clamp(K_LATERAL * (xs.mean() - mask.shape[1] / 2)))
            else:
                send()
        else:
            lost_since = None
            angle, offset = line
            # slow down once the corner shows up ahead
            fwd = FORWARD // 2 if sideways(top) else FORWARD
            fwd = fwd if abs(angle) < math.radians(20) else 0   # align before moving on
            send(x=fwd, y=clamp(K_LATERAL * offset), r=clamp(K_YAW * angle))
        time.sleep(max(0.0, 1 / CONTROL_HZ - (time.time() - t0)))

    return finish(1, "FAIL: timeout")


if __name__ == "__main__":
    sys.exit(main())
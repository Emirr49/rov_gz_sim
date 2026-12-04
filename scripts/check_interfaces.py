#!/usr/bin/env python3
"""Check the sim's ROS side against the interface contract (run while sim.launch.py is up).

- every camera image topic publishes at ~rate_hz with the contract's size
- camera_info topics publish
- /mavros/state reports connected (skip with --no-mavros)
- fake ESP32 sensor topics publish (skip with --no-fake-hw)
- ground-truth pose publishes

Usage: scripts/check_interfaces.py [--contract ...] [--seconds 5] [--no-mavros] [--no-fake-hw]
Exit code 0 = pass.
"""
import argparse
import os
import sys
import time

import rclpy
import yaml
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Bool, Float32

REPO_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RATE_TOLERANCE = 0.2   # image rate must be within +-20 % of the contract


class Probe(Node):
    def __init__(self):
        super().__init__("rov_sim_check")
        self.msgs = {}   # topic -> list of (recv_time, msg)

    def watch(self, topic, msg_type, qos=10):
        self.msgs[topic] = []
        self.create_subscription(msg_type, topic,
                                 lambda m, t=topic: self.msgs[t].append((time.monotonic(), m)), qos)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--contract", default=os.path.join(REPO_DIR, "config", "interface_contract.yaml"))
    ap.add_argument("--seconds", type=float, default=5.0)
    ap.add_argument("--no-mavros", action="store_true")
    ap.add_argument("--no-fake-hw", action="store_true")
    args = ap.parse_args()
    c = yaml.safe_load(open(args.contract))
    cam = c["cameras"]

    rclpy.init()
    probe = Probe()
    images = [cam[n]["image_topic"] for n in ("front", "bottom", "main")]
    infos = [cam[n]["info_topic"] for n in ("front", "bottom", "main")]
    for t in images:
        probe.watch(t, Image, qos_profile_sensor_data)
    for t in infos:
        probe.watch(t, CameraInfo, qos_profile_sensor_data)
    probe.watch(c["ground_truth"]["pose_topic"], PoseStamped)
    if not args.no_mavros:
        probe.watch("/mavros/state", State)
    if not args.no_fake_hw:
        hw = c["fake_esp32"]
        probe.watch(hw["battery_voltage_topic"], Float32)
        probe.watch(hw["battery_percentage_topic"], Float32)
        probe.watch(hw["leak_topic"], Bool)

    # warm-up so discovery doesn't count against the rate window
    end = time.monotonic() + 2.0
    while time.monotonic() < end:
        rclpy.spin_once(probe, timeout_sec=0.05)
    for v in probe.msgs.values():
        v.clear()
    t0 = time.monotonic()
    while time.monotonic() - t0 < args.seconds:
        rclpy.spin_once(probe, timeout_sec=0.05)

    failures = []

    def check(ok, text):
        print(f"[{'ok' if ok else 'FAIL'}] {text}")
        if not ok:
            failures.append(text)

    for t in images:
        got = probe.msgs[t]
        hz = len(got) / args.seconds
        size = f"{got[-1][1].width}x{got[-1][1].height}" if got else "-"
        want = f"{cam['width']}x{cam['height']}"
        check(abs(hz - cam["rate_hz"]) <= RATE_TOLERANCE * cam["rate_hz"] and size == want,
              f"{t}: {hz:.1f} Hz, {size} (want ~{cam['rate_hz']} Hz, {want})")
    for t in infos + [c["ground_truth"]["pose_topic"]]:
        check(len(probe.msgs[t]) > 0, f"{t}: {len(probe.msgs[t])} msgs")
    if not args.no_mavros:
        st = probe.msgs["/mavros/state"]
        check(bool(st) and st[-1][1].connected, f"/mavros/state connected={bool(st) and st[-1][1].connected}")
    if not args.no_fake_hw:
        for t in (hw["battery_voltage_topic"], hw["battery_percentage_topic"], hw["leak_topic"]):
            last = probe.msgs[t][-1][1].data if probe.msgs[t] else None
            check(last is not None, f"{t}: {len(probe.msgs[t])} msgs, last={last}")

    probe.destroy_node()
    rclpy.shutdown()
    print("PASS" if not failures else f"FAIL ({len(failures)})")
    return 0 if not failures else 1


if __name__ == "__main__":
    sys.exit(main())
#!/usr/bin/env python3
"""Smoke test: the sim dives when commanded over the mission MAVLink port.

MANUAL mode -> arm -> full down throttle for 5 s -> assert depth change > 0.3 m -> disarm.
Talks only to the contract's `missions` UDP output, like a real mission script would.

Usage: scripts/smoke_test.py [--contract config/interface_contract.yaml]
Exit code 0 = pass.
"""
import argparse
import os
import sys
import time

import yaml
from pymavlink import mavutil

REPO_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DIVE_SECONDS = 5.0
MIN_DEPTH_CHANGE_M = 0.3
THROTTLE_DOWN = 0     # MANUAL_CONTROL z: 0 = full down, 500 = neutral, 1000 = full up (scaled by pilot gain, default 50%)


def udp_listen_url(out_url):
    """MAVProxy sends to udp:HOST:PORT, so we listen on udpin:HOST:PORT."""
    _, host, port = out_url.split(":")
    return f"udpin:{host}:{port}"


def depth_m(mav, timeout=2.0):
    """Current depth in metres (positive down) from VFR_HUD.alt (ArduSub reports depth as -alt)."""
    msg = mav.recv_match(type="VFR_HUD", blocking=True, timeout=timeout)
    if msg is None:
        raise RuntimeError("no VFR_HUD received")
    return -msg.alt


def latest_depth(mav):
    """Drain the buffer and return the newest depth reading."""
    d = depth_m(mav)
    while True:
        msg = mav.recv_match(type="VFR_HUD", blocking=False)
        if msg is None:
            return d
        d = -msg.alt


def manual_control(mav, z):
    mav.mav.manual_control_send(mav.target_system, 0, 0, z, 0, 0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--contract", default=os.path.join(REPO_DIR, "config", "interface_contract.yaml"))
    ap.add_argument("--timeout", type=float, default=120.0, help="seconds to wait for the vehicle")
    args = ap.parse_args()

    contract = yaml.safe_load(open(args.contract))
    url = udp_listen_url(contract["mavlink"]["outputs"]["missions"])
    print(f"[smoke] connecting {url}")
    mav = mavutil.mavlink_connection(url, source_system=contract["mavlink"]["gcs_sysid"])

    # Wait for the autopilot heartbeat (not MAVProxy's / a GCS's)
    deadline = time.time() + args.timeout
    while True:
        hb = mav.recv_match(type="HEARTBEAT", blocking=True, timeout=5)
        if hb and hb.autopilot != mavutil.mavlink.MAV_AUTOPILOT_INVALID:
            break
        if time.time() > deadline:
            sys.exit("[smoke] FAIL: no vehicle heartbeat")
    print(f"[smoke] heartbeat from sys {mav.target_system}")

    mav.mav.request_data_stream_send(mav.target_system, mav.target_component,
                                     mavutil.mavlink.MAV_DATA_STREAM_ALL, 10, 1)

    mav.set_mode("MANUAL")

    # Arming can be refused until the EKF settles; keep trying
    while not mav.motors_armed():
        if time.time() > deadline:
            sys.exit("[smoke] FAIL: could not arm")
        manual_control(mav, 500)
        mav.arducopter_arm()
        mav.recv_match(type="HEARTBEAT", blocking=True, timeout=2)
        st = mav.recv_match(type="STATUSTEXT", blocking=False)
        if st:
            print(f"[smoke]   autopilot: {st.text}")
    print("[smoke] armed")

    start = latest_depth(mav)
    print(f"[smoke] start depth {start:.2f} m, diving {DIVE_SECONDS:.0f} s")
    t_end = time.time() + DIVE_SECONDS
    while time.time() < t_end:
        manual_control(mav, THROTTLE_DOWN)
        time.sleep(0.05)
    manual_control(mav, 500)
    end = latest_depth(mav)

    mav.arducopter_disarm()
    mav.motors_disarmed_wait()
    change = end - start
    print(f"[smoke] end depth {end:.2f} m, change {change:+.2f} m, disarmed")

    if change > MIN_DEPTH_CHANGE_M:
        print("[smoke] PASS")
        return 0
    print(f"[smoke] FAIL: depth change {change:.2f} m <= {MIN_DEPTH_CHANGE_M} m")
    return 1


if __name__ == "__main__":
    sys.exit(main())

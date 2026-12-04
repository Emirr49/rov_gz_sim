#!/usr/bin/env python3
"""Stand-in for the ESP32 board: battery + leak sensors, gripper/LED/eye command sink.

All topic names come from the contract's `fake_esp32` section. Every command received
is echoed as JSON on `state_topic`, so tests can check what the mission asked for.

Params:
  contract     path to interface_contract.yaml (required)
  leak_at_sec  >= 0: report a leak this many seconds after start (default from contract).
               Can be changed live:  ros2 param set /fake_esp32 leak_at_sec 10.0
"""
import json
import time

import rclpy
import yaml
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from std_msgs.msg import Bool, Float32, String


class FakeEsp32(Node):
    def __init__(self):
        super().__init__("fake_esp32")
        with open(self.declare_parameter("contract", "").value) as f:
            self.cfg = cfg = yaml.safe_load(f)["fake_esp32"]
        self.leak_at = float(self.declare_parameter("leak_at_sec", float(cfg["leak_at_sec"])).value)
        self.add_on_set_parameters_callback(self._on_params)
        self.t0 = time.monotonic()

        self.pub_volt = self.create_publisher(Float32, cfg["battery_voltage_topic"], 10)
        self.pub_pct = self.create_publisher(Float32, cfg["battery_percentage_topic"], 10)
        self.pub_leak = self.create_publisher(Bool, cfg["leak_topic"], 10)
        self.pub_state = self.create_publisher(String, cfg["state_topic"], 10)

        self.state = {"gripper_motor": 0.0, "gripper_servo": 0.0, "gripper_servo2": 0.0,
                      "led": "", "eye": ""}
        for key, topic, msg_type in [
            ("gripper_motor", cfg["gripper_motor_topic"], Float32),
            ("gripper_servo", cfg["gripper_servo_topic"], Float32),
            ("gripper_servo2", cfg["gripper_servo2_topic"], Float32),
            ("led", cfg["led_topic"], String),
            ("eye", cfg["eye_topic"], String),
        ]:
            self.create_subscription(msg_type, topic, lambda msg, k=key: self._on_command(k, msg.data), 10)

        self.create_timer(1.0 / cfg["publish_rate_hz"], self._tick)
        self.get_logger().info(f"fake ESP32 up, leak_at_sec={self.leak_at}")

    def _on_params(self, params):
        for p in params:
            if p.name == "leak_at_sec":
                self.leak_at = float(p.value)
                self.get_logger().info(f"leak_at_sec -> {self.leak_at}")
        return SetParametersResult(successful=True)

    def _on_command(self, key, value):
        self.state[key] = value
        self._publish_state()

    def _publish_state(self):
        self.pub_state.publish(String(data=json.dumps(self.state)))

    def _tick(self):
        elapsed = time.monotonic() - self.t0
        cfg = self.cfg
        pct = max(0.0, 100.0 - cfg["battery_drain_pct_per_min"] * elapsed / 60.0)
        volts = cfg["battery_empty_v"] + (cfg["battery_full_v"] - cfg["battery_empty_v"]) * pct / 100.0
        self.pub_volt.publish(Float32(data=volts))
        self.pub_pct.publish(Float32(data=pct))
        self.pub_leak.publish(Bool(data=0.0 <= self.leak_at <= elapsed))
        self._publish_state()


def main():
    rclpy.init()
    node = FakeEsp32()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
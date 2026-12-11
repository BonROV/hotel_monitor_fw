#!/usr/bin/env python3
"""ROS-side soak counter, run by tools/soak.py in the ROS 2 environment it discovered (local or container).

Subscribes to the hotel's 10 Hz analog array, the leak array and /diagnostics and prints one JSON line
per minute: message counts, the longest gap between consecutive analog messages, and the largest
difference between header.stamp and the receive time (board clock vs this host)."""
import json
import sys
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from io_interfaces.msg import RawAnalogArray, RawDigitalArray
from rclpy.node import Node

NS = sys.argv[1] if len(sys.argv) > 1 else sys.exit("usage: soak_ros_counter.py NAMESPACE (tools/soak.py passes it)")


class Counter(Node):
    def __init__(self):
        super().__init__("hh_soak_counter")
        self.reset()
        self.last_analog = None
        self.create_subscription(RawAnalogArray, f"{NS}/j2_analog", self.on_analog, 10)
        self.create_subscription(RawDigitalArray, f"{NS}/leak", self.on_leak, 10)
        self.create_subscription(DiagnosticArray, "/diagnostics", self.on_diag, 10)
        self.create_timer(60.0, self.report)

    def reset(self):
        self.n_analog = self.n_leak = self.n_diag = 0
        self.max_gap_ms = 0.0
        self.max_stamp_off_ms = 0.0
        self.leak_wet = False

    def on_analog(self, msg):
        now = time.time()
        if self.last_analog is not None:
            self.max_gap_ms = max(self.max_gap_ms, (now - self.last_analog) * 1000.0)
        self.last_analog = now
        self.n_analog += 1
        st = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if st > 0:
            self.max_stamp_off_ms = max(self.max_stamp_off_ms, abs(now - st) * 1000.0)

    def on_leak(self, msg):
        self.n_leak += 1
        self.leak_wet = self.leak_wet or any(d.state for d in msg.digitals)

    def on_diag(self, msg):
        self.n_diag += 1

    def report(self):
        print(json.dumps({
            "t": time.strftime("%Y-%m-%dT%H:%M:%S"),
            "j2_analog": self.n_analog,
            "leak": self.n_leak,
            "diagnostics": self.n_diag,
            "max_gap_ms": round(self.max_gap_ms),
            "max_stamp_offset_ms": round(self.max_stamp_off_ms),
            "leak_wet_seen": self.leak_wet,
        }), flush=True)
        self.reset()


def main():
    rclpy.init()
    node = Counter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == "__main__":
    main()

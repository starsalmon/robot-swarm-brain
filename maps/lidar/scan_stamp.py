#!/usr/bin/env python3
"""Republish /rover/scan on the NUC clock, stamped at (estimated) capture time.

The Pro S3 stamps LaserScan with its own uptime clock. Stamping on arrival is wrong over
Wi-Fi: after a stall, seconds of backlogged scans arrive in a burst all stamped "now", so
slam_toolbox pairs old scans with the current odom pose (bad matches, yaw jumps on map g)
and its 1-deep message filter overflows ("queue is full"). Instead map the board stamp to
NUC time with a min-latency clock offset over a sliding window, and drop scans that arrive
more than STALE_S late. A board reboot (stamp going backwards) resets the estimator.
"""
import collections
import os
import json
import time
from pathlib import Path

import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

HEALTH = Path("/maps/lidar/house_run/lidar_health.json")


class ScanStamp(Node):
    def __init__(self):
        super().__init__("rover_scan_stamp")
        self.pub = self.create_publisher(LaserScan, "/rover/scan_sync", 10)
        self.create_subscription(LaserScan, "/rover/scan", self._cb, qos_profile_sensor_data)
        self.create_timer(0.3, self._flush_health)
        self._n = 0
        self._last = None
        self._last_n = 0
        self._ranges = 0
        self._hist = collections.deque()
        self._last_dev = None
        self._stale = float(os.environ.get("SCAN_STALE_S", "0.5"))
        self._dropped = 0

    def _cb(self, msg: LaserScan) -> None:
        # Hot path: no file I/O. Only restamp, publish, and remember last receipt.
        now = self.get_clock().now().nanoseconds * 1e-9
        dev = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self._last_dev is not None and dev < self._last_dev - 1.0:
            self._hist.clear()  # board reboot: re-estimate the offset
        self._last_dev = dev
        self._hist.append((now, now - dev))
        while self._hist and now - self._hist[0][0] > 20.0:
            self._hist.popleft()
        st = dev + min(h[1] for h in self._hist)
        if now - st > self._stale:
            self._dropped += 1  # stale backlog after a Wi-Fi stall
            return
        msg.header.stamp.sec = int(st)
        msg.header.stamp.nanosec = int((st % 1.0) * 1e9)
        self.pub.publish(msg)
        self._n += 1
        self._last = time.time()
        self._ranges = len(msg.ranges)
        if self._n == 1 or self._n % 50 == 0:
            self.get_logger().info(f"restamped {self._n} scans -> /rover/scan_sync (stale dropped {self._dropped})")

    def _flush_health(self) -> None:
        if self._last is None:
            return
        try:
            HEALTH.parent.mkdir(parents=True, exist_ok=True)
            now = time.time()
            doc = {
                "wall_t": now,
                "source": "scan_stamp",
                "n": self._n,
                "topics": {
                    "scan": {"wall_t": self._last, "n": self._ranges},
                    "scan_sync": {"wall_t": self._last, "n": self._ranges},
                },
            }
            tmp = HEALTH.with_suffix(".tmp")
            tmp.write_text(json.dumps(doc))
            tmp.replace(HEALTH)
            if self._n == self._last_n and now - self._last > 2.0:
                self.get_logger().warn(f"no new scans for {now - self._last:.1f}s (n={self._n})")
            self._last_n = self._n
        except Exception as e:
            self.get_logger().warn(f"health write failed: {e}")


def main() -> None:
    rclpy.init()
    node = ScanStamp()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""Republish /rover/scan on the NUC clock, stamped at (estimated) capture time.

The Pro S3 stamps LaserScan with its own uptime clock. Stamping on arrival is wrong over
Wi-Fi: after a stall, seconds of backlogged scans arrive in a burst all stamped "now", so
slam_toolbox pairs old scans with the current odom pose (bad matches, yaw jumps on map g)
and its 1-deep message filter overflows ("queue is full"). Instead map the board stamp to
NUC time with a min-latency clock offset over a sliding window, and drop scans that arrive
more than STALE_S late. A board reboot (stamp going backwards) resets the estimator.

/rover/scan_deskew is the mapping copy for slam_toolbox: the Pro S3 stamps a
revolution when it ends, but the bins were taken over the previous ~0.1 s while the rover moved, so each bin
is moved into the base pose at mid-revolution using the EKF odom (/odometry/filtered) and the scan is stamped
at mid-revolution (scan_deskew.py). Without odom cover for the revolution the ranges pass through unchanged,
still stamped at mid-revolution. /rover/scan_sync stays the raw ranges for obstacle checks (rover_behaviour,
explore): re-binning can leave a bin empty, and an obstacle check must never lose a return.
"""
import collections
import os
import json
import time
from pathlib import Path

import math
import sys

import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from scan_deskew import OdomHistory, deskew  # noqa: E402

HEALTH = Path("/maps/lidar/house_run/lidar_health.json")


class ScanStamp(Node):
    def __init__(self):
        super().__init__("rover_scan_stamp")
        self.pub = self.create_publisher(LaserScan, "/rover/scan_sync", 10)
        self.pub_desk = self.create_publisher(LaserScan, "/rover/scan_deskew", 10)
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
        self._odom = OdomHistory()
        self._desk_n = 0
        self._desk_miss = 0
        self.create_subscription(Odometry, "/odometry/filtered", self._odom_cb, 50)

    def _odom_cb(self, m: Odometry) -> None:
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self._odom.add(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.pose.pose.position.x, m.pose.pose.position.y, yaw)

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
        self._publish_deskew(msg, st)
        self._n += 1
        self._last = time.time()
        self._ranges = len(msg.ranges)
        if self._n == 1 or self._n % 50 == 0:
            self.get_logger().info(f"restamped {self._n} scans -> /rover/scan_sync + /rover/scan_deskew (stale dropped {self._dropped}, deskewed {self._desk_n}, no odom {self._desk_miss})")

    def _publish_deskew(self, msg: LaserScan, st: float) -> None:
        T = msg.scan_time if 0.05 < msg.scan_time < 0.3 else 0.1
        out = LaserScan()
        out.header.frame_id = msg.header.frame_id
        out.angle_min, out.angle_max, out.angle_increment = msg.angle_min, msg.angle_max, msg.angle_increment
        out.time_increment, out.scan_time = msg.time_increment, msg.scan_time
        out.range_min, out.range_max = msg.range_min, msg.range_max
        if self._odom.covers(st - T, st):
            out.ranges, tm, _ = deskew(msg.ranges, msg.angle_min, msg.angle_increment, msg.range_min, msg.range_max, st, T, self._odom.pose)
            self._desk_n += 1
        else:
            out.ranges, tm = list(msg.ranges), st - T / 2   # mid-revolution: the best single pose for an uncompensated sweep
            self._desk_miss += 1
        out.header.stamp.sec = int(tm)
        out.header.stamp.nanosec = int((tm % 1.0) * 1e9)
        self.pub_desk.publish(out)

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

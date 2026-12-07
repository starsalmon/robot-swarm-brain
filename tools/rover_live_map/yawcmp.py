import math, time, json, rclpy, sys
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
def yaw(q): return math.degrees(math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)))
rclpy.init(); n = Node("gb_yawcmp"); S = {"gz": 0.0, "tl": None, "imuq": None, "f": None, "w": None, "nimu": 0}
def oi(m):
    t = time.monotonic()
    if S["tl"] is not None: S["gz"] += math.degrees(m.angular_velocity.z) * (t - S["tl"])
    S["tl"] = t; S["imuq"] = yaw(m.orientation); S["nimu"] += 1
n.create_subscription(Imu, "/imu/data", oi, qos_profile_sensor_data)
n.create_subscription(Odometry, "/odometry/filtered", lambda m: S.__setitem__("f", yaw(m.pose.pose.orientation)), 10)
n.create_subscription(Odometry, "/rover/odom/wheel", lambda m: S.__setitem__("w", yaw(m.pose.pose.orientation)), 10)
t0 = time.monotonic(); last = 0
while time.monotonic() - t0 < float(sys.argv[1]):
    rclpy.spin_once(n, timeout_sec=0.05)
    if time.monotonic() - last > 0.5:
        last = time.monotonic()
        try: mp = json.load(open("/tmp/mpose.json"))["yaw"]
        except Exception: mp = None
        print(f"{time.monotonic()-t0:5.1f} gyroInt {S['gz']:7.1f} imuQ {S['imuq']} filt {S['f']} wheel {S['w']} map {mp} nimu {S['nimu']}", flush=True)

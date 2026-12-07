# Replay bag 2: raw EKF inputs (wheel odom original + 'gated' variant, imu stamped) + /scanB; no /tf (EKF re-run offline)
import sys, collections, rosbag2_py
from rclpy.serialization import deserialize_message, serialize_message
from rosidl_runtime_py.utilities import get_message
src, dst, GATE = sys.argv[1], sys.argv[2], float(sys.argv[3])
r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=src, storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
w = rosbag2_py.SequentialWriter(); w.open(rosbag2_py.StorageOptions(uri=dst, storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
_id=[0]
def mk(n,t): _id[0]+=1; w.create_topic(rosbag2_py.TopicMetadata(_id[0], n, t, 'cdr'))
mk('/rover/odom/wheel','nav_msgs/msg/Odometry'); mk('/rover/odom/wheel_gated','nav_msgs/msg/Odometry'); mk('/rover/imu/stamped','sensor_msgs/msg/Imu'); mk('/scanB','sensor_msgs/msg/LaserScan')
OD=get_message('nav_msgs/msg/Odometry'); LS=get_message('sensor_msgs/msg/LaserScan')
hist=collections.deque(); last_dev=None; imu_t=-1e9; ng=0
while r.has_next():
    t,data,tr=r.read_next(); rt=tr*1e-9
    if t=='/rover/imu/stamped': imu_t=rt; w.write(t,data,tr)
    elif t=='/rover/odom/wheel':
        w.write(t,data,tr); m=deserialize_message(data,OD); c=list(m.twist.covariance)
        if rt-imu_t>GATE: m.twist.twist.angular.z=0.0; c[35]=0.02; ng+=1
        else: c[35]=0.05
        m.twist.covariance=c; w.write('/rover/odom/wheel_gated',serialize_message(m),tr)
    elif t=='/rover/scan':
        m=deserialize_message(data,LS); dev=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
        if last_dev is not None and dev<last_dev-1.0: hist.clear()
        last_dev=dev; hist.append((rt,rt-dev))
        while hist and rt-hist[0][0]>20: hist.popleft()
        st=dev+min(h[1] for h in hist)
        if rt-st>0.5: continue
        m.header.stamp.sec=int(st); m.header.stamp.nanosec=int((st%1)*1e9); w.write('/scanB',serialize_message(m),tr)
print('wheel msgs gated (imu gap) ',ng)

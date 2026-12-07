import sys, math, numpy as np, rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
r=rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=sys.argv[1],storage_id='sqlite3'),rosbag2_py.ConverterOptions('',''))
types={t.name:t.type for t in r.get_all_topics_and_types()}
def yaw(q): return math.degrees(math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)))
a,b=float(sys.argv[2]),float(sys.argv[3]); t0=None; ns=0; nb=0
while r.has_next():
    t,d,tr=r.read_next(); T=tr*1e-9
    if t0 is None and t=='/rover/imu/stamped': t0=T
    if t0 is None or not (a<=T-t0<=b): continue
    if t=='/imu/data':
        m=deserialize_message(d,get_message(types[t])); s=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
        print('t+%.2f raw board_t=%.2f yaw=%.1f gz=%.2f q=(%.3f,%.3f,%.3f,%.3f)'%(T-t0,s,yaw(m.orientation),m.angular_velocity.z,m.orientation.x,m.orientation.y,m.orientation.z,m.orientation.w))
    elif t=='/rover/scan': ns+=1
    elif t=='/cmd_vel':
        m=deserialize_message(d,get_message(types[t]))
        if abs(m.angular.z)>0.001 or abs(m.linear.x)>0.001: nb+=1
print('scans in window',ns,'nonzero cmd_vel',nb)

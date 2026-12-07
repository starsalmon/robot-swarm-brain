import sys, rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
r=rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=sys.argv[1],storage_id='sqlite3'),rosbag2_py.ConverterOptions('',''))
types={t.name:t.type for t in r.get_all_topics_and_types()}
a,b=float(sys.argv[2]),float(sys.argv[3]); t0=None; last=None
while r.has_next():
    t,d,tr=r.read_next(); T=tr*1e-9
    if t0 is None and t=='/rover/imu/stamped': t0=T
    if t0 is None or not (a<=T-t0<=b) or t!='/cmd_vel': continue
    m=deserialize_message(d,get_message(types[t])); k=(round(m.linear.x,3),round(m.angular.z,3))
    if k!=last: print('t+%.2f v=%.3f w=%.3f'%(T-t0,*k)); last=k

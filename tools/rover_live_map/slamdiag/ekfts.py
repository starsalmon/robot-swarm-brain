import sys, math, numpy as np, rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
r=rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=sys.argv[1],storage_id='sqlite3'),rosbag2_py.ConverterOptions('',''))
types={t.name:t.type for t in r.get_all_topics_and_types()}
def yaw(q): return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
imu=[];ekf=[];mb=[]
while r.has_next():
    t,d,tr=r.read_next()
    if t=='/rover/imu/stamped': imu.append((tr*1e-9,yaw(deserialize_message(d,get_message(types[t])).orientation)))
    elif t=='/odometry/filtered': ekf.append((tr*1e-9,yaw(deserialize_message(d,get_message(types[t])).pose.pose.orientation)))
    elif t=='/tf':
        for x in deserialize_message(d,get_message(types[t])).transforms:
            if x.child_frame_id=='odom': mb.append((tr*1e-9,yaw(x.transform.rotation)))
imu=np.array(imu); ekf=np.array(ekf); mb=np.array(mb); t0=imu[0,0]
for a,b in ((float(x.split(':')[0]),float(x.split(':')[1])) for x in sys.argv[2:]):
    print('--- t+%d..%d'%(a,b))
    for tt in np.arange(a,b,1.0):
        T=t0+tt
        i=np.searchsorted(imu[:,0],T)-1; e=np.searchsorted(ekf[:,0],T)-1; m=np.searchsorted(mb[:,0],T)-1
        print(' t+%4.0f imu %7.1f ekf %7.1f map->odom %6.1f imu_age %.2f'%(tt,math.degrees(imu[i,1]),math.degrees(ekf[e,1]),math.degrees(mb[m,1]),T-imu[i,0]))

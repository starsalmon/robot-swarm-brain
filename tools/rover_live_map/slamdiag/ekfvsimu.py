import sys, math, numpy as np, rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
r=rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=sys.argv[1],storage_id='sqlite3'),rosbag2_py.ConverterOptions('',''))
types={t.name:t.type for t in r.get_all_topics_and_types()}
def yaw(q): return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
imu=[];ekf=[]
while r.has_next():
    t,d,tr=r.read_next()
    if t=='/rover/imu/stamped': imu.append((tr*1e-9,yaw(deserialize_message(d,get_message(types[t])).orientation)))
    elif t=='/odometry/filtered': ekf.append((tr*1e-9,yaw(deserialize_message(d,get_message(types[t])).pose.pose.orientation)))
imu=np.array(imu); ekf=np.array(ekf); t0=imu[0,0]
iu=np.unwrap(imu[:,1]); eu=np.unwrap(ekf[:,1])
iy=np.interp(ekf[:,0],imu[:,0],iu)       # latest imu yaw (held) at each ekf output
idx=np.searchsorted(imu[:,0],ekf[:,0])-1; age=ekf[:,0]-imu[np.clip(idx,0,None),0]
err=np.degrees(eu-iy); err-=err[0]
for lo,hi in ((0,0.15),(0.15,0.5),(0.5,10)):
    m=(age>=lo)&(age<hi); print(f'imu age {lo}-{hi}s: n={m.sum()} |ekf-imu| med={np.median(abs(err[m])):.1f} p95={np.percentile(abs(err[m]),95):.1f} max={abs(err[m]).max():.1f} deg')
k=np.argmax(abs(err)); print('worst at t+%.0f s: %.1f deg, imu age %.2f s'%(ekf[k,0]-t0,err[k],age[k]))

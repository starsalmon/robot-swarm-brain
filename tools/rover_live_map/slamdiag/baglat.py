import sys, numpy as np, rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
r=rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=sys.argv[1],storage_id='sqlite3'),rosbag2_py.ConverterOptions('',''))
types={t.name:t.type for t in r.get_all_topics_and_types()}
want={'/rover/scan','/rover/scan_sync','/rover/imu/stamped','/imu/data','/odometry/filtered','/rover/odom/wheel','/tf'}
d={k:[] for k in want}
while r.has_next():
    t,data,tr=r.read_next()
    if t not in want: continue
    m=deserialize_message(data,get_message(types[t]))
    if t=='/tf':
        for x in m.transforms:
            if x.child_frame_id=='base_link': d[t].append((tr*1e-9, x.header.stamp.sec+x.header.stamp.nanosec*1e-9,'ob'))
            elif x.child_frame_id=='odom': d[t].append((tr*1e-9, x.header.stamp.sec+x.header.stamp.nanosec*1e-9,'mo'))
        continue
    d[t].append((tr*1e-9, m.header.stamp.sec+m.header.stamp.nanosec*1e-9,''))
for k,v in d.items():
    if k=='/tf':
        for f in ('ob','mo'):
            a=np.array([(x[0],x[1]) for x in v if x[2]==f])
            if len(a)<2: continue
            lag=a[:,0]-a[:,1]; dt=np.diff(a[:,0])
            print(f"tf {f}: n={len(a)} rate={len(a)/(a[-1,0]-a[0,0]):.1f}Hz lag(recv-stamp) med={np.median(lag)*1e3:.0f}ms p95={np.percentile(lag,95)*1e3:.0f} max={lag.max()*1e3:.0f} gaps>0.5s={int((dt>0.5).sum())} maxgap={dt.max():.2f}")
        continue
    a=np.array([(x[0],x[1]) for x in v])
    if len(a)<2: print(k,'n',len(a)); continue
    off=a[:,0]-a[:,1]; j=off-off.min(); dt=np.diff(a[:,0]); ds=np.diff(a[:,1])
    print(f"{k}: n={len(a)} rate={len(a)/(a[-1,0]-a[0,0]):.1f}Hz recv-stamp jitter(above min) med={np.median(j)*1e3:.0f}ms p95={np.percentile(j,95)*1e3:.0f} max={j.max()*1e3:.0f} | recv gaps>0.5s={int((dt>0.5).sum())} maxgap={dt.max():.2f} | stamp gaps>0.5s={int((ds>0.5).sum())} | stampbase={a[0,1]:.1f}")

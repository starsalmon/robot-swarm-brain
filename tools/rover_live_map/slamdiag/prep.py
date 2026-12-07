# Build replay bag: /tf (no map->odom), /tf_static, /scanA (arrival restamp, as live), /scanB (board stamp mapped to NUC clock, stale dropped)
import sys, collections, rosbag2_py
from rclpy.serialization import deserialize_message, serialize_message
from rosidl_runtime_py.utilities import get_message
src, dst, STALE = sys.argv[1], sys.argv[2], float(sys.argv[3]) if len(sys.argv) > 3 else 0.5
r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=src, storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
types = {t.name: t.type for t in r.get_all_topics_and_types()}
w = rosbag2_py.SequentialWriter(); w.open(rosbag2_py.StorageOptions(uri=dst, storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
_id=[0]
def mk(name, typ, static=False):
    _id[0]+=1; w.create_topic(rosbag2_py.TopicMetadata(_id[0], name, typ, 'cdr'))
mk('/tf', 'tf2_msgs/msg/TFMessage'); mk('/scanA', 'sensor_msgs/msg/LaserScan'); mk('/scanB', 'sensor_msgs/msg/LaserScan')
hist = collections.deque(); last_dev = None; nB = nDrop = 0
TF = get_message('tf2_msgs/msg/TFMessage'); LS = get_message('sensor_msgs/msg/LaserScan')
while r.has_next():
    t, data, tr = r.read_next()
    if t == '/tf':
        m = deserialize_message(data, TF); m.transforms = [x for x in m.transforms if x.child_frame_id != 'odom']
        if m.transforms: w.write('/tf', serialize_message(m), tr)
    elif t == '/rover/scan_sync': w.write('/scanA', data, tr)
    elif t == '/rover/scan':
        m = deserialize_message(data, LS); dev = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9; rt = tr * 1e-9
        if last_dev is not None and (dev < last_dev - 1.0): hist.clear()
        last_dev = dev
        hist.append((rt, rt - dev))
        while hist and rt - hist[0][0] > 20.0: hist.popleft()
        off = min(h[1] for h in hist); st = dev + off
        if rt - st > STALE: nDrop += 1; continue
        m.header.stamp.sec = int(st); m.header.stamp.nanosec = int((st % 1) * 1e9)
        w.write('/scanB', serialize_message(m), tr); nB += 1
print('scanB kept', nB, 'dropped stale', nDrop)

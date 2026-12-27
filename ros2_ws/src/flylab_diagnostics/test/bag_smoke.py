"""Record and replay synthetic topics only, in an isolated local ROS domain."""
import json
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

os.environ.update(ROS_DOMAIN_ID='91', ROS_LOCALHOST_ONLY='1')
import rclpy
import rosbag2_py
from ament_index_python.packages import get_package_prefix
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from std_msgs.msg import String
from sensor_msgs.msg import PointCloud2

bin_dir = Path(get_package_prefix('flylab_diagnostics'))/'lib/flylab_diagnostics'
rclpy.init()
node = rclpy.create_node('bag_fixture')
status = {}


def wait(check):
    deadline = time.monotonic() + 12
    while not check():
        assert time.monotonic() < deadline, status
        rclpy.spin_once(node, timeout_sec=.05)


node.create_subscription(String, '/flylab/diagnostics/raw_status',
                         lambda m: status.update(json.loads(m.data)), 10)
static = node.create_publisher(String, '/fixture/static',
                               QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
static.publish(String(data='calibration'))
with tempfile.TemporaryDirectory() as root:
    args = ['--ros-args', '-p', 'root:='+root]
    common = subprocess.Popen([str(bin_dir/'flight_recorder'), *args, '-p', 'archive:=false'])
    children = [common]
    try:
        wait(lambda: list(Path(root).glob('*/*/session_info.json')))
        session = next(Path(root).glob('*/*/session_info.json')).parent
        info = json.loads((session/'session_info.json').read_text())
        raw_args = [str(bin_dir/'raw_recorder'), *args, '-p', 'mode:=continuous',
                    '-p', 'topics:=[/fixture/cloud,/fixture/static]', '-p', 'queue_mb:=1']
        raw = subprocess.Popen(raw_args)
        children.append(raw)
        wait(lambda: status.get('written') == 1)
        cloud = node.create_publisher(PointCloud2, '/fixture/cloud', qos_profile_sensor_data)
        wait(lambda: cloud.get_subscription_count() == 1)
        for i in range(3):
            msg = PointCloud2(data=[i, 42, 50])
            msg.header.stamp.sec = i+1
            cloud.publish(msg)
            time.sleep(.1)
        wait(lambda: status.get('written') == 4)
        raw.send_signal(signal.SIGINT)
        assert raw.wait(timeout=8) == 0
        run = session/'recorder/continuous_1'
        manifest = json.loads((run/'manifest.json').read_text())
        assert manifest['session_id'] == info['session_id'] and manifest['state'] == 'closed'
        assert manifest['written'] == 4 and not manifest['queue_dropped']
        bag = str(run/'bag')
        reader = rosbag2_py.SequentialReader()
        reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id='sqlite3'),
                    rosbag2_py.ConverterOptions('', ''))
        assert all(t.offered_qos_profiles for t in reader.get_all_topics_and_types())
        timestamps, payloads = [], []
        while reader.has_next():
            topic, data, timestamp = reader.read_next()
            timestamps.append(timestamp)
            if topic == '/fixture/static':
                assert deserialize_message(data, String).data == 'calibration'
            else:
                point = deserialize_message(data, PointCloud2)
                payloads.append((point.header.stamp.sec, list(point.data)))
        del reader
        assert len(timestamps) == 4 and timestamps == sorted(timestamps)
        assert timestamps[0] >= manifest['bag_epoch_ns']
        assert payloads == [(i+1, [i,42,50]) for i in range(3)]
        # Require reliable delivery for the oversized queue test. A lost
        # best-effort DDS fragment never reaches the recorder's queue.
        node.destroy_publisher(cloud)
        cloud = node.create_publisher(PointCloud2, '/fixture/cloud', 10)
        status.clear()
        raw = subprocess.Popen(raw_args)
        children.append(raw)
        wait(lambda: status.get('written') == 1 and status['run_directory'].endswith('continuous_2'))
        wait(lambda: cloud.get_subscription_count() == 1)
        cloud.publish(PointCloud2(data=bytes(1100000)))
        wait(lambda: status.get('queue_dropped') == 1)
        common.send_signal(signal.SIGINT)
        assert common.wait(timeout=8) == raw.wait(timeout=8) == 0
        second = json.loads((session/'recorder/continuous_2/manifest.json').read_text())
        assert second['state'] == 'partial' and second['queue_dropped'] == 1
        node.destroy_publisher(cloud)
        node.destroy_publisher(static)
        replay = []
        node.create_subscription(PointCloud2, '/fixture/cloud',
                                 lambda m: replay.append(list(m.data)), qos_profile_sensor_data)
        player = subprocess.Popen(['ros2','bag','play',bag,'--delay','1'])
        children.append(player)
        wait(lambda: len(replay) == 3)
        assert player.wait(timeout=8) == 0
        assert replay == [p[1] for p in payloads]
        print('PASS: SQLite3, timestamps, byte payloads, SIGINT, session stop, overflow, replay')
    finally:
        for p in children:
            if p.poll() is None:
                p.terminate()
                p.wait(timeout=8)
node.destroy_node()
rclpy.shutdown()

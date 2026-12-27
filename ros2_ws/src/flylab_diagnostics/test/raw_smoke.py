"""Real DDS discovery and serialized ingress in a private local ROS domain."""
import json
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

os.environ.update(ROS_DOMAIN_ID='92', ROS_LOCALHOST_ONLY='1')
import rclpy
from ament_index_python.packages import get_package_prefix
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String

bin_dir = Path(get_package_prefix('flylab_diagnostics'))/'lib/flylab_diagnostics'
rclpy.init()
node = rclpy.create_node('raw_discovery_test')
status = {}


def receive(msg):
    status.clear()
    status.update(json.loads(msg.data))


def wait(check):
    deadline = time.monotonic()+8
    while not check():
        assert time.monotonic() < deadline, status
        rclpy.spin_once(node, timeout_sec=.1)


def stream(name):
    return status.get('topics', {}).get(name, {})


node.create_subscription(String, '/flylab/diagnostics/raw_status', receive, 10)
static = node.create_publisher(String, '/fixture/static',
                               QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
static.publish(String(data='published before discovery'))
unused = node.create_publisher(String, '/fixture/unused', 10)
with tempfile.TemporaryDirectory() as root:
    processes = []
    try:
        raw = subprocess.Popen([str(bin_dir/'raw_recorder'), '--ros-args', '-p',
                                'topics:=[/fixture/cloud,/fixture/static,/fixture/cloud]'])
        processes.append(raw)
        wait(lambda: status.get('state') == 'waiting_session')
        assert static.get_subscription_count() == 0
        common = subprocess.Popen([str(bin_dir/'flight_recorder'), '--ros-args', '-p',
                                   'root:='+root, '-p', 'archive:=false'])
        processes.append(common)
        wait(lambda: stream('/fixture/static').get('messages',0) == 1)
        info = json.loads(next(Path(root).glob('*/*/session_info.json')).read_text())
        assert info['session_id'] == status['session_id']
        assert stream('/fixture/static')['durability'] == 'transient_local'
        assert stream('/fixture/cloud')['state'] == 'waiting'
        assert unused.get_subscription_count() == 0
        cloud = PointCloud2(data=[1,2,3,4])
        # Local and cross-process readers may differ by 4-byte CDR alignment.
        sizes = []
        reference = node.create_subscription(PointCloud2, '/fixture/cloud',
                                             lambda raw: sizes.append(len(raw)),
                                             qos_profile_sensor_data, raw=True)
        for i in (1,2):
            publisher = node.create_publisher(PointCloud2, '/fixture/cloud', qos_profile_sensor_data)
            wait(lambda: publisher.get_subscription_count() == 2)
            publisher.publish(cloud)
            wait(lambda: stream('/fixture/cloud')['messages'] == i and len(sizes) == i)
            s = stream('/fixture/cloud')
            assert s['serialized_bytes'] in (sum(sizes), sum((n+3)//4*4 for n in sizes)), (s, sizes)
            assert s['type'] == 'sensor_msgs/msg/PointCloud2'
            assert s['reliability'] == 'best_effort'
            assert 0 <= s['last_elapsed_ns'] <= status['elapsed_ns']
            assert s['resubscriptions'] == i-1
            node.destroy_publisher(publisher)
            wait(lambda: stream('/fixture/cloud')['state'] == 'offline')
        node.destroy_subscription(reference)
        wrong = node.create_publisher(String, '/fixture/cloud', 10)
        wait(lambda: stream('/fixture/cloud')['state'] == 'type_conflict')
        assert wrong.get_subscription_count() == 0
        common.send_signal(signal.SIGINT)
        assert common.wait(timeout=6) == 0
        assert raw.wait(timeout=6) == 0
        print('PASS: waiting, session, late publisher, static QoS, bytes, reconnect, type conflict, stop')
    finally:
        for p in processes:
            if p.poll() is None:
                p.terminate()
                p.wait(timeout=6)
node.destroy_node()
rclpy.shutdown()

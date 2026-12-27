"""Exercise bounded pre-event retention with real DDS, without writing a bag."""
import json
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

os.environ.update(ROS_DOMAIN_ID='90', ROS_LOCALHOST_ONLY='1')
import rclpy
from ament_index_python.packages import get_package_prefix
from std_msgs.msg import String

bin_dir = Path(get_package_prefix('flylab_diagnostics'))/'lib/flylab_diagnostics'
rclpy.init()
node = rclpy.create_node('buffer_fixture')
status = {}


def receive(msg):
    status.clear()
    status.update(json.loads(msg.data))


def wait(check):
    deadline = time.monotonic() + 10
    while not check():
        assert time.monotonic() < deadline, status
        rclpy.spin_once(node, timeout_sec=.05)


node.create_subscription(String, '/flylab/diagnostics/raw_status', receive, 10)
pub = node.create_publisher(String, '/fixture/stream', 10)
with tempfile.TemporaryDirectory() as root:
    common = subprocess.Popen([str(bin_dir/'flight_recorder'), '--ros-args',
                               '-p', 'root:='+root, '-p', 'archive:=false'])
    raw = subprocess.Popen([str(bin_dir/'raw_recorder'), '--ros-args',
                            '-p', 'topics:=[/fixture/stream]', '-p', 'mode:=buffer',
                            '-p', 'max_buffer_mb:=1', '-p', 'max_buffer_messages:=2',
                            '-p', 'pre_event_sec:=1.5'])
    try:
        wait(lambda: pub.get_subscription_count() == 1)
        for i in range(3):
            pub.publish(String(data='test'+str(i)))
            time.sleep(.04)
        wait(lambda: status.get('buffer', {}).get('evicted') == 1)
        b = status['buffer']
        assert b['messages'] == 2 and 0 < b['bytes'] <= b['limit_bytes'] == 1048576
        assert 0 <= b['oldest_ns'] <= b['newest_ns'] <= status['elapsed_ns']
        assert status['topics']['/fixture/stream']['buffer']['messages'] == 2
        wait(lambda: status['buffer']['expired'] == 2)
        assert status['buffer']['bytes'] == status['buffer']['messages'] == 0
        pub.publish(String(data='resume'))
        wait(lambda: status['buffer']['messages'] == 1)
        common.send_signal(signal.SIGINT)
        assert common.wait(timeout=6) == raw.wait(timeout=6) == 0
        session = next(Path(root).glob('*/*/CLOSED')).parent
        assert not (session/'recorder').exists()
        print('PASS: count bound, silence expiry, resume, session stop, no raw files')
    finally:
        for p in (raw, common):
            if p.poll() is None:
                p.terminate()
                p.wait(timeout=6)
node.destroy_node()
rclpy.shutdown()

"""Force storage guards and interrupt a disposable writer, then verify recovered bytes."""
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time

os.environ.update(ROS_DOMAIN_ID='88', ROS_LOCALHOST_ONLY='1')
import rclpy
import rosbag2_py
from ament_index_python.packages import get_package_prefix
from rclpy.serialization import deserialize_message
from std_msgs.msg import String

bin_dir = Path(get_package_prefix('flylab_diagnostics'))/'lib/flylab_diagnostics'
sys.path.insert(0, str(bin_dir))
sys.dont_write_bytecode = True
from recover_bag import inspect, recover

rclpy.init()
node = rclpy.create_node('storage_fixture')
pub = node.create_publisher(String, '/fixture/storage', 10)
status = {}
node.create_subscription(String, '/flylab/diagnostics/raw_status',
                         lambda m: status.update(json.loads(m.data)), 10)


def wait(check):
    deadline = time.monotonic()+10
    while not check():
        assert time.monotonic() < deadline, status
        rclpy.spin_once(node, timeout_sec=.05)


with tempfile.TemporaryDirectory() as tmp:
    root = Path(tmp)
    args = ['--ros-args', '-p', 'root:='+tmp]
    common = subprocess.Popen([str(bin_dir/'flight_recorder'), *args, '-p', 'archive:=false'])
    children = [common]

    def start(option):
        child = subprocess.Popen([str(bin_dir/'raw_recorder'), *args, '-p', 'mode:=continuous',
                                  '-p', 'topics:=[/fixture/storage]', '-p', option])
        children.append(child)
        return child

    try:
        wait(lambda: list(root.glob('*/*/session_info.json')))
        directory = next(root.glob('*/*/session_info.json')).parent/'recorder'
        low = start('min_free_mb:=2000000000')
        assert low.wait(timeout=10) == 1
        one = directory/'continuous_1'
        assert inspect(one) == 'low_disk_space' and not (one/'bag').exists()
        assert common.poll() is None
        limited = start('max_payload_mb:=1')
        wait(lambda: pub.get_subscription_count() == 1 and
             status.get('run_directory','').endswith('continuous_2'))
        for _ in range(3):
            pub.publish(String(data='x'*450000))
            time.sleep(.15)
        assert limited.wait(timeout=10) == 1
        info = json.loads((directory/'continuous_2/manifest.json').read_text())
        assert info['stop_reason'] == 'payload_limit' and info['state'] == 'partial'
        assert info['written'] == 2 and info['payload_bytes'] < 1048576
        raw = start('min_free_mb:=1')
        run = directory/'continuous_3'
        wait(lambda: pub.get_subscription_count() == 1 and
             status.get('run_directory','').endswith('continuous_3'))
        assert inspect(run) == 'active'
        try:
            recover(run, root)
            raise AssertionError('Recovery accepted live writer')
        except RuntimeError as e:
            assert str(e) == 'active'
        for i in range(5):
            pub.publish(String(data='sample'+str(i)))
        wait(lambda: status.get('written') == 5)
        raw.kill()
        assert raw.wait(timeout=5) == -signal.SIGKILL
        assert inspect(run) == 'interrupted' and common.poll() is None

        def original():
            return {p.name: p.read_bytes() for p in run.rglob('*') if p.is_file()}

        before = original()
        result = recover(run, root)
        assert before == original()
        reader = rosbag2_py.SequentialReader()
        reader.open(rosbag2_py.StorageOptions(uri=str(result/'bag'), storage_id='sqlite3'),
                    rosbag2_py.ConverterOptions('', ''))
        values = []
        while reader.has_next():
            values.append(deserialize_message(reader.read_next()[1], String).data)
        assert values == ['sample'+str(i) for i in range(5)], values
        print('PASS: reserve, payload cap, active lock, interrupted copy, 5 messages, originals unchanged')
    finally:
        for p in reversed(children):
            if p.poll() is None:
                p.terminate()
                p.wait(timeout=8)
node.destroy_node()
rclpy.shutdown()

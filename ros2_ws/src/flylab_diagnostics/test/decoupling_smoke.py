"""Check real DDS subscriptions and optional archive discovery without AirSim."""
import csv
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
from unittest.mock import patch

os.environ.update(ROS_DOMAIN_ID='94', ROS_LOCALHOST_ONLY='1')
import rclpy
from sensor_msgs.msg import PointCloud2
from nav_msgs.msg import Odometry

sys.dont_write_bytecode = True
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
import session_archive


def wait_for(check):
    deadline = time.monotonic() + 10
    while not check():
        assert time.monotonic() < deadline, 'DDS discovery timeout'
        time.sleep(.05)


rclpy.init()
node = rclpy.create_node('decoupling_test')
topics = ['/airsim/lidar/points_raw', '/cloud_registered', '/test/custom_cloud']
clouds = [node.create_publisher(PointCloud2, t, 10) for t in topics]
odom = node.create_publisher(Odometry, '/airsim/odom', 10)
for options, selected in [([], []), (['cloud_topics:=' + topics[2] + ',' + topics[2],
                                     'algorithm_archive:=super'], [topics[2]])]:
    with tempfile.TemporaryDirectory() as root:
        proc = subprocess.Popen(['ros2', 'launch', 'flylab_diagnostics',
                                 'flight_recorder.launch.py', 'root:=' + root,
                                 'settings:=off', *options])
        try:
            wait_for(lambda: odom.get_subscription_count() == 1)
            if selected:
                wait_for(lambda: clouds[2].get_subscription_count() == 1)
            time.sleep(.4)
            assert [p.get_subscription_count() for p in clouds] == [0, 0, len(selected)]
            for p in clouds:
                p.publish(PointCloud2(width=8, height=2))
            time.sleep(.3)
        finally:
            proc.send_signal(signal.SIGINT)
            proc.wait(timeout=10)
        wait_for(lambda: odom.get_subscription_count() == 0)
        session = next(Path(root).glob('*/*/CLOSED')).parent
        meta = json.loads((session/'session.json').read_text())
        assert meta['cloud_topics'] == selected
        assert meta['algorithm_archive'] == ('super' if selected else 'off')
        with (session/'data/sensors.csv').open() as f:
            assert [r['topic'] for r in csv.DictReader(f)] == selected
        report = json.loads((session/'summary.json').read_text())
        assert set(report['topics']) == {'/airsim/odom', '/planning/pos_cmd', *selected}
        assert not report['warnings'], report
node.destroy_node()
rclpy.shutdown()

with tempfile.TemporaryDirectory() as root:
    path = Path(root)/'123'
    path.mkdir()
    (path/'configs').mkdir()
    config = path/'test.yaml'
    config.write_text('test: true')
    params = path/'params'
    params.write_text('/**:\n  ros__parameters:\n    config_name: ' + str(config))
    (path/'cmdline').write_bytes(b'fsm_node\0--params-file\0' + bytes(params) + b'\0')
    with patch.object(session_archive, 'processes',
                      lambda extra: [('fsm_node', path)] if extra == 'fsm_node' else []):
        for mode in ('off', 'super'):
            info = dict(algorithm_archive=mode, configs={}, errors={}, processes=[])
            session_archive.observe(path, info, set(), set())
            assert len(info['configs']) == int(mode == 'super'), info
print('PASS: no default cloud subscriptions, custom topic, deduplication and opt-in archive')

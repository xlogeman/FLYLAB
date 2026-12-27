"""Verify both recorders follow the selected telemetry inputs on a private ROS domain."""
import csv
import json
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

import yaml
os.environ.update(ROS_DOMAIN_ID='83', ROS_LOCALHOST_ONLY='1')
import rclpy
import rosbag2_py
from nav_msgs.msg import Odometry
from quadrotor_msgs.msg import PositionCommand

odom_topic = '/fixture/odom'
cmd_topic = '/drone_0_planning/pos_cmd'
rclpy.init()
node = rclpy.create_node('topic_mapping_fixture')
odom = node.create_publisher(Odometry, odom_topic, 10)
cmd = node.create_publisher(PositionCommand, cmd_topic, 10)
with tempfile.TemporaryDirectory() as root:
    proc = subprocess.Popen([
        'ros2', 'launch', 'flylab_diagnostics', 'flight_recorder.launch.py',
        'profile:=super_debug', 'collision:=false', 'settings:=off', 'algorithm_archive:=off',
        'root:=' + root, 'raw_mode:=continuous', 'odom_topic:=' + odom_topic,
        'pos_cmd_topic:=' + cmd_topic])
    try:
        deadline = time.monotonic() + 15
        while min(odom.get_subscription_count(), cmd.get_subscription_count()) < 2:
            assert proc.poll() is None and time.monotonic() < deadline
            time.sleep(.05)
        cmd.publish(PositionCommand(trajectory_id=42))
        time.sleep(.1)
        sample = Odometry()
        sample.pose.pose.position.x = 3.
        odom.publish(sample)
        time.sleep(2.2)
    finally:
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
        proc.wait(timeout=20)
    session = next(Path(root).glob('*/*/CLOSED')).parent
    config = yaml.safe_load((session/'configs/effective_config.yaml').read_text())
    for data in (config, json.loads((session/'session_info.json').read_text()),
                 json.loads((session/'session.json').read_text())):
        assert data['odom_topic'] == odom_topic and data['pos_cmd_topic'] == cmd_topic
    assert config['recorder']['topics'][-2:] == [odom_topic, cmd_topic]

    def rows(name):
        with (session/(name+'.csv')).open() as stream:
            return list(csv.DictReader(stream))

    assert rows('data/commands')[0]['topic'] == cmd_topic
    assert rows('data/vehicle_state')[0]['topic'] == odom_topic
    assert rows('data/tracking')[0]['position_error_m'] == '3'
    assert {r['topic'] for r in rows('events') if r['event'] == 'SENSOR_TIMEOUT'} == {odom_topic}
    bag = session/'recorder/continuous_1/bag'
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('', ''))
    recorded = set()
    while reader.has_next():
        recorded.add(reader.read_next()[0])
    assert recorded == {odom_topic, cmd_topic}, recorded
    del reader
node.destroy_node()
rclpy.shutdown()
print('PASS: mapped inputs, tracking, timeout policy, archive and bag payload topics')

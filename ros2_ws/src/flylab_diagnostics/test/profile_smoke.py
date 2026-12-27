"""Run both raw profiles against local DDS and a simulated AirSim collision."""
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import tempfile
import threading
import time

import msgpack
import yaml

os.environ.update(ROS_DOMAIN_ID='87', ROS_LOCALHOST_ONLY='1')
import rclpy
import rosbag2_py
from rclpy.serialization import deserialize_message
from std_msgs.msg import String


def collide(server, trigger, sent):
    with server.accept()[0] as client:
        client.settimeout(4)
        decoder = msgpack.Unpacker(raw=False)
        while True:
            packet = client.recv(4096)
            assert packet
            decoder.feed(packet)
            for _, seq, method, args in decoder:
                assert method == 'simGetCollisionInfo' and args == ['PX4']
                v = dict(x_val=1, y_val=2, z_val=-3)
                hit = dict(has_collided=trigger.is_set(), object_name='wall', object_id=9,
                           impact_point=v, position=v, normal=v, penetration_depth=.02,
                           time_stamp=1000000000)
                client.sendall(msgpack.packb([1, seq, None, hit]))
                if hit['has_collided']:
                    sent.set()
                    return


def verify(root, mode):
    session = next(Path(root).glob('*/*/CLOSED')).parent
    effective = yaml.safe_load((session/'configs/effective_config.yaml').read_text())
    defaults = yaml.safe_load((Path(__file__).resolve().parents[1]/'configs/common.yaml').read_text())
    for key in ('keep_days', 'raw_keep_days', 'max_logs_mb', 'host_mount', 'host_free_mb'):
        assert effective[key] == defaults[key], key
    cfg = effective['recorder']
    assert cfg['max_payload_mb'] == defaults['recorder']['max_payload_mb']
    assert cfg['min_free_mb'] == 0  # explicit launch override
    assert cfg['mode'] == mode and cfg['topics'] == ['/fixture/data']
    run = session/'recorder'/(mode + '_1')
    manifest = json.loads((run/'manifest.json').read_text())
    assert manifest['state'] == 'closed', manifest
    assert manifest['session_id'] == json.loads((session/'session_info.json').read_text())['session_id']
    if mode == 'event':
        events = map(json.loads, (session/'events.jsonl').read_text().splitlines())
        ids = [e['event_id'] for e in events if e['type'] == 'COLLISION']
        assert len(ids) == 1 and ids == [e['event_id'] for e in manifest['capture']['events']]
        assert json.loads((session/'summary.json').read_text())['collisions'][0]['object'] == 'wall'
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(run/'bag'), storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('', ''))
    values = []
    while reader.has_next():
        topic, payload, _ = reader.read_next()
        assert topic == '/fixture/data'
        values.append(deserialize_message(payload, String).data)
    assert values == ['before', 'after'], values


rclpy.init()
node = rclpy.create_node('profile_test')
pub = node.create_publisher(String, '/fixture/data', 10)
for profile, mode in [('super_debug', 'event'), ('lidar_record', 'continuous')]:
    with tempfile.TemporaryDirectory() as root, socket.socket() as server:
        server.bind(('127.0.0.1', 0))
        server.settimeout(5)
        server.listen()
        if mode == 'event':
            trigger, sent = threading.Event(), threading.Event()
            threading.Thread(target=collide, args=(server, trigger, sent), daemon=True).start()
        proc = subprocess.Popen([
            'ros2', 'launch', 'flylab_diagnostics', 'flight_recorder.launch.py',
            'root:=' + root, 'profile:=' + profile, 'host:=127.0.0.1', 'settings:=off',
            'port:=' + str(server.getsockname()[1]), 'raw_topics:=/fixture/data',
            'pre_event_sec:=1', 'post_event_sec:=1', 'min_free_mb:=0'])
        try:
            deadline = time.monotonic() + 12
            while not pub.get_subscription_count():
                assert time.monotonic() < deadline and proc.poll() is None
                time.sleep(.05)
            # Fill the requested history window before triggering a complete capture.
            time.sleep(1.2)
            pub.publish(String(data='before'))
            time.sleep(.2)
            if mode == 'event':
                trigger.set()
                assert sent.wait(3)
            time.sleep(.25)
            pub.publish(String(data='after'))
            time.sleep(1.3)
        finally:
            proc.send_signal(signal.SIGINT)
            proc.wait(timeout=20)
        verify(root, mode)
node.destroy_node()
rclpy.shutdown()
print('PASS: profile session binding, collision event and continuous bag readback')

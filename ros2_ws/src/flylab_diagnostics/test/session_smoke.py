"""Exercise late discovery, targeted triggers, events and shutdown in an isolated domain."""
import csv
import json
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

os.environ.update(ROS_DOMAIN_ID='93', ROS_LOCALHOST_ONLY='1')
import rclpy
from ament_index_python.packages import get_package_prefix
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger

exe = Path(get_package_prefix('flylab_diagnostics'))/'lib/flylab_diagnostics/flight_recorder'
rclpy.init()
node = rclpy.create_node('session_test')


def until(check):
    deadline = time.monotonic() + 8
    while not check():
        assert time.monotonic() < deadline
        rclpy.spin_once(node, timeout_sec=.05)


with tempfile.TemporaryDirectory() as root:
    proc = subprocess.Popen([str(exe), '--ros-args', '-p', 'root:=' + root,
                             '-p', 'settings:="off"'])
    states, received = [], []
    try:
        until(lambda: list(Path(root).glob('*/*/session.json')))
        node.create_subscription(String, '/flylab/diagnostics/session',
                                 lambda m: states.append(json.loads(m.data)),
                                 QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        until(lambda: states)
        info = states[0]
        assert info['state'] == 'active'
        session = Path(info['directory'])
        assert session.parent.parent == Path(root)
        sid = info['session_id']
        assert json.loads((session/'session.json').read_text())['session_id'] == sid
        client = node.create_client(Trigger, info['trigger_service'])
        pub = node.create_publisher(String, info['event_input'], 10)
        sub = node.create_subscription(String, info['event_output'],
                                       lambda m: received.append(json.loads(m.data)), 10)
        until(lambda: pub.get_subscription_count() and node.count_publishers(info['event_output'])
              and client.service_is_ready())
        time.sleep(.2)
        start = time.monotonic_ns()
        future = client.call_async(Trigger.Request())
        until(lambda: future.done() and received)
        assert future.result().success
        assert int(future.result().message) == received[0]['event_id']
        assert start <= info['steady_origin_ns'] + received[0]['elapsed_ns'] <= time.monotonic_ns()
        pub.publish(String(data='invalid'))
        for target, kind in [('wrong', 'ALGO_TEST'), (sid, 'SESSION_STOP'), (sid, 'ALGO_TEST')]:
            pub.publish(String(data=json.dumps(dict(session_id=target, type=kind, source='fixture',
                                                   data={'text': '中文, "test"'}))))
        until(lambda: len(received) >= 2)
        assert [r['type'] for r in received] == ['MANUAL_TRIGGER', 'ALGO_TEST']
        proc.send_signal(signal.SIGTERM)
        until(lambda: states[-1]['state'] == 'closed')
    finally:
        if proc.poll() is None and (not states or states[-1]['state'] != 'closed'):
            proc.terminate()
        assert proc.wait(timeout=8) == 0
    events = [json.loads(line) for line in (session/'events.jsonl').read_text().splitlines()]
    assert [e['event_id'] for e in events] == list(range(1,len(events)+1))
    assert all(e['session_id'] == sid for e in events)
    assert events[0]['type'] == 'SESSION_START' and events[-1]['type'] == 'SESSION_STOP'
    assert events[2]['data']['text'] == '中文, "test"'
    with (session/'events.csv').open() as f:
        assert [r['event'] for r in csv.DictReader(f)] == [e['type'] for e in events]
    with (session/'data/clocks.csv').open() as f:
        assert int(next(csv.DictReader(f))['wall_ns']) > 0
    print('PASS: late subscriber, clocks, manual trigger, isolated events, shutdown')
node.destroy_node()
rclpy.shutdown()

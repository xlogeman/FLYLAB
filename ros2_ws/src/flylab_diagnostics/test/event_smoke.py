"""Exercise real manual trigger service, event filtering and bag readback."""
import json
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

os.environ.update(ROS_DOMAIN_ID='89', ROS_LOCALHOST_ONLY='1')
import rclpy
import rosbag2_py
from ament_index_python.packages import get_package_prefix
from rclpy.serialization import deserialize_message
from std_msgs.msg import String
from std_srvs.srv import Trigger

bin_dir = Path(get_package_prefix('flylab_diagnostics'))/'lib/flylab_diagnostics'
rclpy.init()
node = rclpy.create_node('event_fixture')
status = {}


def receive(msg):
    status.clear()
    status.update(json.loads(msg.data))


def wait(check):
    deadline = time.monotonic()+10
    while not check():
        assert time.monotonic() < deadline, status
        rclpy.spin_once(node, timeout_sec=.03)


def manual(client):
    future = client.call_async(Trigger.Request())
    wait(future.done)
    assert future.result().success
    return int(future.result().message)


def read(run):
    info = json.loads((run/'manifest.json').read_text())
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(run/'bag'), storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('', ''))
    values = []
    while reader.has_next():
        topic, data, stamp = reader.read_next()
        assert topic == '/fixture/data'
        elapsed = stamp - info['bag_epoch_ns']
        assert info['capture']['from_ns'] <= elapsed <= info['capture']['until_ns']
        values.append(deserialize_message(data, String).data)
    assert len(values) == info['written']
    return info, values


node.create_subscription(String, '/flylab/diagnostics/raw_status', receive, 10)
data = node.create_publisher(String, '/fixture/data', 10)
events = node.create_publisher(String, '/flylab/diagnostics/events', 10)
with tempfile.TemporaryDirectory() as root:
    args = ['--ros-args', '-p', 'root:='+root]
    common = subprocess.Popen([str(bin_dir/'flight_recorder'), *args, '-p', 'archive:=false'])
    raw = subprocess.Popen([str(bin_dir/'raw_recorder'), *args, '-p', 'mode:=event',
                            '-p', 'topics:=[/fixture/data]', '-p', 'pre_event_sec:=1.0',
                            '-p', 'post_event_sec:=1.5'])
    try:
        wait(lambda: data.get_subscription_count() and events.get_subscription_count())
        session = next(Path(root).glob('*/*/session_info.json')).parent
        identity = json.loads((session/'session_info.json').read_text())
        client = node.create_client(Trigger, identity['trigger_service'])
        wait(client.service_is_ready)
        data.publish(String(data='expired'))
        wait(lambda: status.get('buffer',{}).get('expired') == 1)
        for sid, kind in [('wrong','COLLISION'), (identity['session_id'],'IGNORED')]:
            events.publish(String(data=json.dumps(dict(version=1,session_id=sid,type=kind,
                                                       event_id=300,elapsed_ns=status['elapsed_ns']))))
        data.publish(String(data='before'))
        wait(lambda: status['buffer']['messages'] == 1)
        assert not (session/'recorder').exists()
        first = manual(client)
        time.sleep(.15)
        data.publish(String(data='middle'))
        time.sleep(.85)
        second = manual(client)
        time.sleep(.7)
        data.publish(String(data='extended'))
        wait(lambda: status.get('captures') == 1 and not status['capturing'])
        one = session/'recorder/event_1'
        info, values = read(one)
        assert info['state'] == 'closed', info
        assert values == ['before','middle','extended'], values
        assert [e['event_id'] for e in info['capture']['events']] == [first,second]
        data.publish(String(data='next'))
        time.sleep(.15)
        event = dict(version=1, session_id=identity['session_id'], type='COLLISION',
                     event_id=301, elapsed_ns=time.monotonic_ns()-identity['steady_origin_ns'])
        for _ in range(2):
            events.publish(String(data=json.dumps(event)))
        wait(lambda: status.get('captures') == 2 and status['capturing'])
        common.send_signal(signal.SIGINT)
        assert common.wait(timeout=6) == raw.wait(timeout=6) == 0
        info, values = read(session/'recorder/event_2')
        assert values == ['next'] and info['state'] == 'partial', (values,info)
        assert info['capture']['post_truncated'] and len(info['capture']['events']) == 1
        print('PASS: pre/post bag payload, overlap, filter, deduplication, separate event, early stop')
    finally:
        for proc in (raw,common):
            if proc.poll() is None:
                proc.terminate()
                proc.wait(timeout=6)
node.destroy_node()
rclpy.shutdown()

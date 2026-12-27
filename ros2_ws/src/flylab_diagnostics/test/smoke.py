"""Run after sourcing the workspace. Publishers use test-only topics."""
import csv
import json
import os
import signal
import subprocess
import tempfile
import time
from pathlib import Path

os.environ.update(ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID='97')
import rclpy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from quadrotor_msgs.msg import PositionCommand
from ament_index_python.packages import get_package_prefix

rclpy.init()
node = rclpy.create_node('recorder_smoke')
topics = ['/airsim/odom', '/planning/pos_cmd', '/airsim/lidar/points_raw', '/cloud_registered']
exe = Path(get_package_prefix('flylab_diagnostics')) / 'lib/flylab_diagnostics/flight_recorder'
with tempfile.TemporaryDirectory() as root:
    args = [str(exe), '--ros-args', '-p', 'root:=' + root]
    args.extend(['-p', 'cloud_topics:=' + ','.join(topics[2:])])
    pubs = []
    for topic, cls in zip(topics, [Odometry, PositionCommand, PointCloud2, PointCloud2]):
        target = '/recorder_test' + topic
        args.extend(['-r', topic + ':=' + target])
        pubs.append((node.create_publisher(cls, target, 10), cls()))
    proc = subprocess.Popen(args)
    try:
        deadline = time.monotonic() + 10
        while not all(p.get_subscription_count() for p, _ in pubs):
            assert time.monotonic() < deadline and proc.poll() is None
            time.sleep(.05)
        time.sleep(.2)  # Best-effort can drop the first sample right after discovery.
        for sec in [5, 6, 1]:
            for pub, msg in pubs:
                msg.header.stamp.sec = sec
                msg.header.frame_id = 'a,"b'
                pub.publish(msg)
            time.sleep(.15)
        time.sleep(2.2)  # Include a complete window with no messages.
    finally:
        proc.send_signal(signal.SIGINT)
        assert proc.wait(timeout=6) == 0
    session = next(Path(root).glob('*/*/CLOSED')).parent
    expected = json.loads(Path(__file__).with_name('csv_headers.json').read_text())
    for filename, header in expected.items():
        with (session/filename).open() as stream:
            assert stream.readline().rstrip() == header, filename

    def rows(name):
        with (session / name).open() as f:
            return list(csv.DictReader(f))
    for name, count in [('vehicle_state', 3), ('commands', 3), ('sensors', 6)]:
        data = rows('data/' + name + '.csv')
        assert len(data) == count and data[0]['frame_id'] == 'a,"b'
        assert data[-1]['source_ns'] == '1000000000'
    assert sum(r['event'] == 'STAMP_BACKWARD' for r in rows('events.csv')) == 4
    assert all(r['queue_dropped'] == '0' for r in rows('summary.csv'))
    timing = rows('data/timing.csv')
    system = rows('data/system.csv')
    assert len(system) >= 3 and len(timing) == 4 * len(system)
    for topic in topics[:2] + ['/recorder_test' + t for t in topics[2:]]:
        samples = [r for r in timing if r['topic'] == topic]
        assert sum(int(r['count']) for r in samples) == 3
        assert sum(int(r['backwards']) for r in samples) == 1
        assert any(float(r['hz']) > 0 and r['offset_p99_ms'] for r in samples)
        assert float(samples[-1]['hz']) == 0 and not samples[-1]['offset_p95_ms']
        assert float(samples[-1]['silence_ms']) > 1900
        assert float(samples[-2]['silence_ms']) < float(samples[-1]['silence_ms'])
    for r in system[:-1]:
        assert 0 <= float(r['cpu_pct']) <= 100
        assert float(r['recorder_cpu_pct']) >= 0
        assert int(r['mem_available_kib']) > 0 and int(r['recorder_rss_kib']) > 0
    print('PASS: four inputs, rollback, silence, timing, system, CSV, SIGINT drain')
node.destroy_node()
rclpy.shutdown()

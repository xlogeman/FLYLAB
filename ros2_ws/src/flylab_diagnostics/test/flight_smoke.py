"""Synthetic telemetry only. Remap all setpoints away from live endpoints."""
import csv
import json
import os
import signal
import subprocess
import tempfile
import time
from pathlib import Path

os.environ.update(ROS_DOMAIN_ID='96', ROS_LOCALHOST_ONLY='1')
import rclpy
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Odometry
from quadrotor_msgs.msg import PositionCommand
from mavros_msgs.msg import State, PositionTarget
from px4_msgs.msg import VehicleStatus, VehicleLocalPosition, VehicleAttitude, TrajectorySetpoint

rclpy.init()
node = rclpy.create_node('flight_log_test')
samples = {
    '/planning/pos_cmd': PositionCommand(trajectory_id=7),
    '/airsim/odom': Odometry(),
    '/mavros/state': State(armed=True, connected=True, mode='OFFBOARD'),
    '/mavros/local_position/pose': PoseStamped(),
    '/mavros/local_position/velocity_local': TwistStamped(),
    '/mavros/setpoint_raw/local': PositionTarget(coordinate_frame=1, type_mask=8),
    '/mavros/setpoint_raw/target_local': PositionTarget(coordinate_frame=1),
    '/fmu/out/vehicle_status': VehicleStatus(arming_state=2, nav_state=14, failsafe=True),
    '/fmu/out/vehicle_local_position': VehicleLocalPosition(x=8., xy_valid=True),
    '/fmu/out/vehicle_attitude': VehicleAttitude(q=[1., 0., 0., 0.]),
    '/fmu/in/trajectory_setpoint': TrajectorySetpoint(timestamp=1234),
}
samples['/planning/pos_cmd'].velocity.x = 2.
odom = samples['/airsim/odom']
odom.pose.pose.position.x = 3.
odom.pose.pose.position.y = 4.
exe = Path(get_package_prefix('flylab_diagnostics'))/'lib/flylab_diagnostics/flight_recorder'
with tempfile.TemporaryDirectory() as root:
    args = [str(exe), '--ros-args', '-p', 'root:=' + root]
    pubs = {}
    for topic, msg in samples.items():
        name = '/flight_log_test' + topic
        args.extend(['-r', topic + ':=' + name])
        pubs[topic] = node.create_publisher(type(msg), name, 10)
    proc = subprocess.Popen(args)
    try:
        deadline = time.monotonic() + 12
        while not all(p.get_subscription_count() for p in pubs.values()):
            assert proc.poll() is None and time.monotonic() < deadline
            time.sleep(.05)
        for topic, msg in samples.items():
            pubs[topic].publish(msg)
            if topic == '/planning/pos_cmd':
                time.sleep(.05)
        time.sleep(.3)
        pubs['/airsim/odom'].publish(odom)
        time.sleep(.2)
    finally:
        proc.send_signal(signal.SIGINT)
        assert proc.wait(timeout=6) == 0
    session = next(Path(root).glob('*/*/CLOSED')).parent
    def rows(name, count):
        with (session/'data'/(name+'.csv')).open() as f:
            data = list(csv.DictReader(f))
        assert len(data) == count, data
        assert all(None not in r and None not in r.values() for r in data), data
        return data
    state = {r['topic']: r for r in rows('px4', 2)}
    assert state['/mavros/state']['mode'] == 'OFFBOARD'
    assert state['/fmu/out/vehicle_status']['failsafe'] == '1'
    est = {r['topic']: r for r in rows('estimates', 4)}
    assert est['/fmu/out/vehicle_attitude']['qw'] == '1'
    assert est['/fmu/out/vehicle_local_position']['xy_valid'] == '1'
    sp = {r['topic']: r for r in rows('setpoints', 3)}
    assert sp['/mavros/setpoint_raw/local']['type_mask'] == '8'
    assert sp['/fmu/in/trajectory_setpoint']['source_stamp'] == '1234'
    a, b = rows('tracking', 2)
    assert a['stale'] == '0' and b['stale'] == '1'
    assert a['position_error_m'] == '5' and a['velocity_error_mps'] == '2'
    assert a['along_m'] == '3' and a['lateral_m'] == '4'
    assert a['cmd_elapsed_ns'] == rows('commands', 1)[0]['elapsed_ns']
    report = json.loads((session/'summary.json').read_text())
    assert report['tracking']['position_error_m']['rms'] == 5.
    assert report['tracking']['fresh'] == report['tracking']['stale'] == 1
    assert report['tracking']['abs_lateral_m']['max'] == 4.
    assert len(report['px4_transitions']) == 2
    assert any('failsafe=1' in w for w in report['warnings'])
    print('PASS: flight states, frames, setpoints, tracking errors and stale commands')
node.destroy_node()
rclpy.shutdown()

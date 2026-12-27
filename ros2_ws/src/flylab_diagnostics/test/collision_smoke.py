"""Launch a recorder against a loopback MessagePack-RPC fixture only."""
import csv
import json
import os
import signal
import socket
import subprocess
import tempfile
import time
from pathlib import Path

import msgpack

os.environ.update(ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID='98')
with tempfile.TemporaryDirectory() as root, socket.socket() as server:
    server.bind(('127.0.0.1', 0))
    server.settimeout(10)
    server.listen()
    proc = subprocess.Popen([
        'ros2', 'launch', 'flylab_diagnostics', 'flight_recorder.launch.py',
        'root:=' + root, 'profile:=super', 'host:=127.0.0.1',
        'port:=' + str(server.getsockname()[1])])
    try:
        for names in [['wall,"a"', 'wall,"a"', 'wall,"a"'], ['pole', None]]:
            with server.accept()[0] as client:
                client.settimeout(3)
                decoder = msgpack.Unpacker(raw=False)
                for i, name in enumerate(names):
                    request = None
                    while request is None:
                        raw = client.recv(4096)
                        assert raw
                        decoder.feed(raw)
                        request = next(decoder, None)
                    kind, seq, method, args = request
                    assert (kind, method, args) == (0, 'simGetCollisionInfo', ['PX4'])
                    v = dict(x_val=1, y_val=2, z_val=-3)
                    data = dict(has_collided=bool(name), object_name=name, object_id=9,
                                impact_point=v, position=v, normal=v, penetration_depth=.02,
                                time_stamp=1000000000 + i * 50000000)
                    client.sendall(msgpack.packb([1, seq, None, data]))
                time.sleep(.15)
    finally:
        proc.send_signal(signal.SIGINT)
        proc.wait(timeout=10)
    session = next(Path(root).glob('*/*/CLOSED')).parent
    with (session/'data/collisions.csv').open() as f:
        rows = list(csv.DictReader(f))
    assert [r['object_name'] for r in rows] == ['wall,"a"', 'pole'], rows
    assert rows[0]['impact_d'] == '-3' and rows[0]['sim_ns'] == '1000000000'
    assert rows[0]['latest_speed_mps'] == ''
    report = json.loads((session/'summary.json').read_text())
    assert report['profile'] == 'super'
    assert [r['object'] for r in report['collisions']] == ['wall,"a"', 'pole']
    assert report['collisions'][0]['latest_speed_mps'] is None
    assert report['warnings']
    events = (session/'events.csv').read_text()
    assert events.count('COLLISION_RPC_CONNECTED') == 2 and 'COLLISION_RPC_OFFLINE' in events
    print('PASS: RPC, CSV, deduplication, reconnect, shutdown')

"""Test on temporary SITL data without a running simulator."""
import json
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time
import sys

from ament_index_python.packages import get_package_prefix
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
sys.dont_write_bytecode = True
from session_archive import candidates, open_logs

exe = Path(get_package_prefix('flylab_diagnostics'))/'lib/flylab_diagnostics/flight_recorder'
with tempfile.TemporaryDirectory() as tmp:
    project = Path(tmp)
    root = project/'px4.1.15.2/build/px4_sitl_default/rootfs'
    logs = root/'log/2026-12-27'
    logs.mkdir(parents=True)
    magic = b'ULog\x01\x12\x35'
    (logs/'old.ulg').write_bytes(magic)
    os.utime(logs/'old.ulg', (1, 1))
    (root/'parameters.bson').write_bytes(b'before')
    settings = project/'settings.json'
    settings.write_text('{}')
    out = project/'sessions'
    proc = subprocess.Popen([str(exe), '--ros-args', '-p', f'root:={out}',
                             '-p', f'project:={project}', '-p', f'settings:={settings}'],
                            env=dict(os.environ, ROS_DOMAIN_ID='95', ROS_LOCALHOST_ONLY='1'))
    try:
        deadline = time.monotonic()+8
        while not list(out.glob('*/*/configs/airsim_disk*')):
            assert proc.poll() is None and time.monotonic() < deadline
            time.sleep(.05)
        (root/'parameters.bson').write_bytes(b'after')
        (logs/'bad.ulg').write_bytes(b'invalid')
        (logs/'a.ulg').write_bytes(magic)
        (logs/'b.ulg').write_bytes(magic)
        time.sleep(.3)
    finally:
        proc.send_signal(signal.SIGINT)
        assert proc.wait(timeout=8) == 0
    session = next(out.glob('*/*/CLOSED')).parent
    info = json.loads((session/'session.json').read_text())
    assert info['closed'] and info['start_ns'] < info['end_ns']
    summary = json.loads((session/'summary.json').read_text())
    assert summary['distance_m'] is None and summary['speed_mps']['mean'] is None
    assert '未启用' in (session/'summary.txt').read_text()
    assert [Path(e['path']).name for e in info['ulogs']] == ['a.ulg','b.ulg']
    assert all(e['evidence']=='mtime_only' for e in info['ulogs'])
    with (logs/'old.ulg').open('ab'):
        opened = open_logs(Path('/proc/self'))
        matches = list(candidates(root/'log', time.time_ns(), time.time_ns(), opened, opened))
        assert len(matches) == 1 and matches[0]['open_at_check']
        assert matches[0]['evidence'] == 'px4_fd'
    for key, data in [('px4_start', b'before'), ('px4_end', b'after'), ('airsim_disk', b'{}')]:
        assert next((session/'configs').glob(key+'*')).read_bytes() == data
    print('PASS: snapshots, multiple candidates, old and invalid files excluded')

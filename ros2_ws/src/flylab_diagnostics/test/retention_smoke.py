"""Run after building and sourcing the workspace. Only touches temporary logs."""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
from storage_guard import enforce, MIB


with tempfile.TemporaryDirectory() as tmp:
    root = Path(tmp)
    def fixture(index, age):
        session = root/'2026-01-01'/f'{index:06}'
        run = session/'recorder/event_1'
        run.mkdir(parents=True)
        (run/'manifest.json').write_text(json.dumps(dict(session_id='s1', state='closed')))
        (session/'session_info.json').write_text(json.dumps(dict(directory=str(session), session_id='s1')))
        (session/'.flylab-managed').write_text('v1')
        (session/'CLOSED').touch()
        stamp = time.time() - age*86400
        os.utime(session/'CLOSED', (stamp, stamp))
        return session

    if 'microsoft' in os.uname().release.lower():
        try:
            enforce(root, 20, 0, 2147483647, '/mnt/d', 30, 7)
        except RuntimeError as error:
            assert 'Host mount' in str(error)
        else:
            raise AssertionError('Missing host reserve protection')
    fresh = fixture(10, 23/24)
    due = fixture(11, 1)
    enforce(root, 20, 0, 0, '', 1, 1)
    assert (fresh/'recorder/event_1/manifest.json').exists() and not due.exists()
    expired, raw, oldest, recent = [fixture(i, a) for i, a in enumerate([31, 8, 4, 1])]
    locked, active, legacy, broken, link = [fixture(i, 40) for i in range(4, 9)]
    (locked/'KEEP').touch()
    (active/'INCOMPLETE').touch()
    (legacy/'.flylab-managed').unlink()
    (broken/'recorder/event_1/manifest.json').write_text('{}')
    (link/'other').symlink_to(locked)
    enforce(root, 20, 0, 0, '', 30, 7)
    assert not expired.exists() and raw.exists() and not (raw/'recorder').exists()
    assert all(p.exists() for p in (locked, active, legacy, broken, link))
    (oldest/'payload').write_bytes(bytes(MIB))
    enforce(root, 1, 0, 0, '', 30, 7)
    assert not raw.exists() and not oldest.exists() and recent.exists()

with tempfile.TemporaryDirectory() as tmp:
    binary = Path(subprocess.check_output(['ros2', 'pkg', 'prefix', 'flylab_diagnostics'],
                                         text=True).strip())/'lib/flylab_diagnostics/flight_recorder'
    args = [str(binary), '--ros-args', '-p', 'root:='+tmp, '-p', 'max_logs_mb:=1',
            '-p', 'archive:=false']
    root = Path(tmp)
    # Verify the direct executable also applies the one-day compiled defaults.
    due = fixture(12, 1)
    fresh = fixture(13, 23/24)
    with subprocess.Popen(args) as process:
        try:
            for _ in range(100):
                marker = next(root.glob('*/*/INCOMPLETE'), None)
                if marker and (marker.parent/'session_info.json').exists():
                    break
                assert process.poll() is None
                time.sleep(.05)
            else:
                raise AssertionError('Recorder failed to open a new session')
            assert not due.exists() and (fresh/'recorder/event_1').exists()
            (root/'unmanaged').write_bytes(bytes(MIB))
            assert process.wait(timeout=8) == 1
            assert (marker.parent/'CLOSED').exists() and (root/'unmanaged').exists()
        finally:
            if process.poll() is None:
                process.terminate()
    assert subprocess.run(args, timeout=5).returncode == 1
    assert not list(root.glob('*/*/INCOMPLETE'))
    print('PASS: retention, protected sessions, quota shutdown and preflight')

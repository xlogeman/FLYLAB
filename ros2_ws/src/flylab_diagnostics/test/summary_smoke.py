"""Known data, including a time reset, a long gap and an invalid speed."""
import json
from pathlib import Path
import sys
import tempfile

sys.dont_write_bytecode = True
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
from summarize import generate

with tempfile.TemporaryDirectory() as tmp:
    root = Path(tmp)
    data = root/'data'
    data.mkdir()
    (root/'CLOSED').touch()
    (root/'events.csv').write_text('elapsed_ns,event,topic\n2000000000,SESSION_STOP,all\n')
    (data/'vehicle_state.csv').write_text(
        'elapsed_ns,topic,source_ns,receive_ros_ns,x,y,z,vx,vy,vz\n'
        '0,odom,100000000,110000000,0,0,0,3,4,0\n'
        '100000000,odom,200000000,220000000,3,4,0,nan,0,0\n'
        '200000000,odom,100000000,130000000,100,0,0,0,0,0\n'
        '1800000000,odom,1700000000,1740000000,200,0,0,0,0,0\n')
    (data/'timing.csv').write_text(
        'topic,window_ns,count,backwards,missing_stamp,max_interval_ms,silence_ms\n'
        'odom,1500000000,3,1,0,100,1300\nodom,500000000,1,0,0,1600,200\n')
    d = generate(root)
    assert d['distance_m'] == 5 and d['skipped_segments'] == 2
    assert d['speed_mps']['count'] == 3 and d['speed_mps']['max'] == 5
    assert d['topics']['odom']['hz'] == 2 and d['duration_s'] == 2
    assert d['topics']['odom']['offset_ms']['p95'] == 40
    assert d['warnings'] and d == json.loads((root/'summary.json').read_text())
    assert generate(root) == d
    print('PASS: distance, gaps, reset, nonfinite speed, percentiles, repeatability')

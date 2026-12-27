"""Check the installed registry and exercise extension points with a test double."""
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
from unittest.mock import patch

from ament_index_python.packages import get_package_prefix
from flylab_archive_adapters import load, names

sys.dont_write_bytecode = True
sys.path.insert(0, str(Path(get_package_prefix('flylab_diagnostics'))/'lib/flylab_diagnostics'))
import session_archive

assert 'super' in names() and load('super').PROCESS == 'fsm_node'
assert load('off') is None
for invalid in ('_private', '../super', 'os.path', ''):
    try:
        load(invalid)
    except ValueError:
        continue
    raise AssertionError(invalid)

with tempfile.TemporaryDirectory() as tmp:
    session = Path(tmp)
    (session/'configs').mkdir()
    proc = session/'123'
    (proc/'cwd').mkdir(parents=True)
    config = proc/'cwd'/'example.yaml'
    config.write_text('fixture: true')
    adapter = SimpleNamespace(PROCESS='fixture', config_paths=lambda p: [Path('example.yaml')])
    info = dict(algorithm_archive='fixture', configs={}, errors={}, processes=[])
    with patch.object(session_archive, 'load_adapter', return_value=adapter), \
            patch.object(session_archive, 'processes', return_value=[('fixture', proc)]):
        session_archive.observe(session, info, set(), set())
        key, = info['configs']
        assert (session/'configs'/key).read_bytes() == config.read_bytes()
        assert info['configs'][key]['source'] == str(config)
        config.unlink()
        session_archive.observe(session, info, set(), set())
        assert str(proc) in info['errors']
print('PASS: installed registry, adapter discovery, relative paths and failure isolation')

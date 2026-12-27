"""Run in a sourced ROS workspace. Each fixture has its own ROS process."""
from pathlib import Path
import subprocess
import sys
import tempfile

package = Path(__file__).resolve().parents[1]
workspace = package.parents[1]
tests = sorted((package/'test').glob('*smoke.py'))
commands = [(p.name, [sys.executable, str(p)]) for p in tests]
commands.append(('ring_buffer', ['ctest', '--test-dir', str(workspace/'build'/package.name),
                                 '--no-tests=error', '--output-on-failure']))
failed = []
for name, command in commands:
    with tempfile.TemporaryFile() as log:
        result = subprocess.run(command, cwd=workspace, stdout=log, stderr=subprocess.STDOUT)
        if result.returncode:
            log.seek(0)
            print(log.read().decode(errors='replace')[-1600:])
            failed.append(name)
        print(name, result.returncode, flush=True)
if failed:
    sys.exit('Failed: ' + ', '.join(failed))

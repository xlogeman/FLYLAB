"""Optional SUPER launch-parameter discovery. No planner imports required."""
from pathlib import Path

import yaml

PROCESS = 'fsm_node'


def config_paths(proc):
    args = (proc/'cmdline').read_bytes().decode(errors='replace').split('\0')
    for flag, path in zip(args, args[1:]):
        if flag != '--params-file':
            continue
        params = yaml.safe_load(Path(path).read_text())
        if not isinstance(params, dict):
            continue
        for block in params.values():
            if not isinstance(block, dict):
                continue
            values = block.get('ros__parameters')
            config = values.get('config_name') if isinstance(values, dict) else None
            if isinstance(config, str) and Path(config).suffix in ('.yaml', '.yml'):
                yield Path(config)

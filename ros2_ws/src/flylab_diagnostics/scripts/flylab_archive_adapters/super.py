"""SUPER 规划器配置发现: 从 fsm_node 的 cmdline 里找 --params-file, 再挖其 ros__parameters
.config_name 指向的规划 yaml (相对路径按进程 cwd 解析)。不 import 任何规划器代码。"""
from pathlib import Path

import yaml

PROCESS = 'fsm_node'


def config_paths(proc):
    args = (proc/'cmdline').read_bytes().decode(errors='replace').split('\0')
    for flag, path in zip(args, args[1:]):
        if flag != '--params-file':
            continue
        params_path = Path(path)
        if not params_path.is_absolute():
            params_path = proc/'cwd'/params_path
        params = yaml.safe_load(params_path.read_text())
        if not isinstance(params, dict):
            continue
        for block in params.values():
            if not isinstance(block, dict):
                continue
            values = block.get('ros__parameters')
            config = values.get('config_name') if isinstance(values, dict) else None
            if isinstance(config, str) and Path(config).suffix in ('.yaml', '.yml'):
                yield Path(config)

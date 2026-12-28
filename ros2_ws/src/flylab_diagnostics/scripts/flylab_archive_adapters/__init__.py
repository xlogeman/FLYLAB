"""归档适配器注册表: 按文件名发现已安装的适配器, 加载时才 import (未启用的算法零导入)。
适配器契约: 模块级 PROCESS (进程 comm 名) + config_paths(proc) (产出该进程的配置文件路径)。"""
from functools import lru_cache
from importlib import import_module
from pathlib import Path
import re


@lru_cache(maxsize=1)
def names():
    return tuple(sorted(p.stem for p in Path(__file__).parent.glob('*.py')
                        if p.stem != 'off' and re.fullmatch(r'[a-z][a-z0-9_]*', p.stem)))


@lru_cache(maxsize=None)
def load(name):
    if name == 'off':
        return None
    if name not in names():
        raise ValueError(f'Unknown algorithm_archive {name!r}. Available: off, {", ".join(names())}')
    adapter = import_module(f'{__name__}.{name}')
    process = getattr(adapter, 'PROCESS', None)
    if not isinstance(process, str) or not process or not callable(getattr(adapter, 'config_paths', None)):
        raise ValueError(f'Invalid archive adapter {name}: expected PROCESS and config_paths(proc)')
    return adapter

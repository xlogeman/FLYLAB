"""Discover trusted, installed archive adapters without importing inactive ones."""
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

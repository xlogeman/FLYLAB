"""Compile shared ROS parameter defaults from the launch configuration."""
import json
from pathlib import Path
import sys
import yaml

config = yaml.safe_load(Path(sys.argv[1]).read_text())
raw = config.pop('recorder')
# Raw launch can be disabled. Direct execution uses monitor and requires topics.
for key in ('mode', 'topics'):
    raw.pop(key)
# AirSim RPC target consumed by the launch file, not recorder parameters.
for key in ('host', 'port'):
    config.pop(key)
assert not config.keys() & raw.keys()
config.update(raw)
config['cloud_topics'] = ','.join(config['cloud_topics']) or 'off'
lines = ['#pragma once', '#include <vector>', '#include <string>', 'namespace defaults {']
for key, value in config.items():
    if isinstance(value, list):
        values = ', '.join(map(json.dumps, value))
        lines.append(f'inline const std::vector<std::string> {key}{{{values}}};')
    else:
        lines.append(f'inline constexpr auto {key} = {json.dumps(value)};')
Path(sys.argv[2]).write_text('\n'.join(lines + ['}', '']))

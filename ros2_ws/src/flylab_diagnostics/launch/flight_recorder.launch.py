import math
import os
from pathlib import Path

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from rclpy.validate_topic_name import validate_topic_name


CONFIGS = Path(__file__).parent.parent / 'configs'
INHERIT = '<profile>'
KEYS = ('collision', 'vehicle', 'host', 'port', 'root', 'archive', 'cloud_topics',
        'algorithm_archive', 'project', 'settings', 'cmd_stale_ms')


def load_yaml(path):
    cfg = yaml.safe_load(path.read_text(encoding='utf-8'))
    if not isinstance(cfg, dict) or set(cfg).difference(KEYS):
        raise ValueError(f'Invalid or unknown settings in {path}')
    return cfg


def resolve(profile, overrides):
    cfg = load_yaml(CONFIGS / 'common.yaml')
    cfg.update(load_yaml(CONFIGS / 'profiles' / (profile + '.yaml')))
    cfg.update(overrides)
    for key in ('archive', 'collision'):
        value = str(cfg[key]).lower()
        if value not in ('true', 'false', '1', '0'):
            raise ValueError(f'{key} must be true or false')
        cfg[key] = value in ('true', '1')
    for key in ('root', 'project', 'vehicle', 'host', 'settings'):
        if not isinstance(cfg[key], str) or not cfg[key].strip():
            raise ValueError(f'{key} must be a nonempty string')
    if cfg['host'] == 'auto':
        cfg['host'] = os.getenv('PX4_SIM_HOST_ADDR') or '127.0.0.1'
    cfg['port'] = int(str(cfg['port']))
    if not 1 <= cfg['port'] <= 65535:
        raise ValueError('port must be 1..65535')
    cfg['cmd_stale_ms'] = float(str(cfg['cmd_stale_ms']))
    if not math.isfinite(cfg['cmd_stale_ms']) or cfg['cmd_stale_ms'] <= 0:
        raise ValueError('cmd_stale_ms must be finite and positive')
    if cfg['algorithm_archive'] not in ('off', 'super'):
        raise ValueError('algorithm_archive must be off or super')
    topics = cfg['cloud_topics']
    if isinstance(topics, str):
        topics = [] if topics == 'off' else topics.split(',')
    if not isinstance(topics, list) or any(not isinstance(t, str) for t in topics):
        raise ValueError('cloud_topics must be a list or comma-separated topics')
    topics = list(dict.fromkeys(t.strip() for t in topics))
    for topic in topics:
        if topic == 'off':
            raise ValueError('Use cloud_topics:=off without additional topics')
        validate_topic_name(topic)
    cfg['cloud_topics'] = ','.join(topics) or 'off'
    return cfg


def start(context):
    profile = LaunchConfiguration('profile').perform(context)
    values = {key: LaunchConfiguration(key).perform(context) for key in KEYS}
    cfg = resolve(profile, {k: v for k, v in values.items() if v != INHERIT})
    topic = '/flylab/diagnostics/collision_' + str(os.getpid())
    host, port = cfg.pop('host'), str(cfg.pop('port'))
    actions = [LogInfo(msg=f"Profile {profile} | clouds {cfg['cloud_topics']} | collision {cfg['collision']}")]
    if cfg['collision']:
        actions.append(Node(package='flylab_diagnostics', executable='collision_reader.py',
                            output='screen', arguments=[topic, host, port, cfg['vehicle']]))
    params = {k: ParameterValue(v, value_type=str) if isinstance(v, str) else v
              for k, v in cfg.items()}
    params['collision_topic'] = topic
    actions.append(Node(package='flylab_diagnostics', executable='flight_recorder',
                        output='screen', parameters=[params],
                        additional_env={'FLYLAB_LOG_PROFILE': profile,
                                        'FLYLAB_LOG_HOST': host, 'FLYLAB_LOG_PORT': port}))
    return actions


def generate_launch_description():
    profiles = sorted(p.stem for p in (CONFIGS/'profiles').glob('*.yaml'))
    return LaunchDescription([
        DeclareLaunchArgument('profile', default_value='default', choices=profiles,
                              description='super enables collision polling unless overridden'),
        *[DeclareLaunchArgument(key, default_value=INHERIT,
                                description='Override profile setting ' + key) for key in KEYS],
        OpaqueFunction(function=start),
    ])

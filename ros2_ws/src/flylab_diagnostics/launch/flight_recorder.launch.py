# flight_recorder.launch.py —— 诊断链路一键启动: 配置解析校验 → collision_reader / raw_recorder / flight_recorder
#
# 配置叠加: configs/common.yaml ← configs/profiles/<profile>.yaml ← launch 参数 ('<profile>' 占位=继承 profile 值)。
# 所有键在此统一类型转换与校验 (resolve/validate_recorder), C++ 节点侧不再重复; raw_recorder 参数
# 除随节点下发给, 还经 FLYLAB_RAW_CONFIG 等环境变量转给 flight_recorder → session_archive 复写进
# effective_config.yaml, 保证归档记录与实际运行配置一致。
import json
import math
import uuid
import os
from pathlib import Path

import yaml
from flylab_archive_adapters import load as load_adapter
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from rclpy.validate_topic_name import validate_topic_name


CONFIGS = Path(__file__).parent.parent / 'configs'
INHERIT = '<profile>'
KEYS = ('collision', 'vehicle', 'host', 'port', 'root', 'archive', 'cloud_topics',
        'odom_topic', 'pos_cmd_topic', 'algorithm_archive', 'project', 'settings', 'cmd_stale_ms', 'max_logs_mb',
        'host_mount', 'host_free_mb', 'keep_days', 'raw_keep_days')
RAW = dict(raw_mode='mode', raw_topics='topics')
RAW.update({k: k for k in ('triggers', 'pre_event_sec', 'post_event_sec', 'queue_mb',
                           'max_buffer_mb', 'max_topic_mb', 'max_buffer_messages',
                           'min_free_mb', 'max_payload_mb')})


def validate_recorder(raw):
    if raw['mode'] not in ('off', 'monitor', 'buffer', 'continuous', 'event'):
        raise ValueError('Invalid raw_mode')
    for key in ('topics', 'triggers'):
        items = raw[key]
        if isinstance(items, str):
            items = items.split(',')
        if not isinstance(items, list) or any(not isinstance(t, str) or not t.strip() for t in items):
            raise ValueError(f'Invalid recorder {key}')
        raw[key] = list(dict.fromkeys(t.strip() for t in items))
    if raw['mode'] != 'off' and not raw['topics']:
        raise ValueError('Set raw_topics when enabling the recorder')
    for topic in raw['topics']:
        validate_topic_name(topic)
        if topic.lstrip('/') in ('flylab/diagnostics/session', 'flylab/diagnostics/raw_status'):
            raise ValueError('Cannot record recorder control topics')
    if not raw['triggers'] or 'SESSION_STOP' in raw['triggers']:
        raise ValueError('Invalid triggers')
    raw['pre_event_sec'] = float(str(raw['pre_event_sec']))
    raw['post_event_sec'] = float(str(raw['post_event_sec']))
    if not 1e-9 <= raw['pre_event_sec'] < 9e9 or not 0 <= raw['post_event_sec'] <= 86400:
        raise ValueError('Invalid recorder window')
    for key in ('queue_mb', 'max_buffer_mb', 'max_topic_mb', 'max_buffer_messages',
                'min_free_mb', 'max_payload_mb'):
        raw[key] = int(str(raw[key]))
        minimum = 1 if key in ('queue_mb', 'max_buffer_mb', 'max_buffer_messages') else 0
        if not minimum <= raw[key] <= 2147483647:
            raise ValueError(f'Invalid {key}')


def load_yaml(path):
    cfg = yaml.safe_load(path.read_text(encoding='utf-8'))
    if not isinstance(cfg, dict) or set(cfg).difference(KEYS + ('recorder',)):
        raise ValueError(f'Invalid or unknown settings in {path}')
    raw = cfg.get('recorder', {})
    if not isinstance(raw, dict) or set(raw).difference(RAW.values()):
        raise ValueError(f'Invalid recorder settings in {path}')
    return cfg


def resolve(profile, overrides):
    cfg = load_yaml(CONFIGS / 'common.yaml')
    selected = load_yaml(CONFIGS / 'profiles' / (profile + '.yaml'))
    cfg['recorder'].update(selected.pop('recorder', {}))
    cfg.update(selected)
    for key, value in overrides.items():
        if key in RAW:
            cfg['recorder'][RAW[key]] = value
        else:
            cfg[key] = value
    inputs = {}
    for key in ('odom_topic', 'pos_cmd_topic'):
        topic = cfg[key]
        if not isinstance(topic, str) or not topic.strip():
            raise ValueError(f'Invalid {key}')
        validate_topic_name(topic)
        inputs['@' + key] = topic   # recorder.topics 里可用 @odom_topic/@pos_cmd_topic 引用
    if cfg['odom_topic'] == cfg['pos_cmd_topic']:
        raise ValueError('odom_topic and pos_cmd_topic must differ')
    raw = cfg['recorder']
    if isinstance(raw['topics'], list):
        raw['topics'] = [inputs.get(t, t) if isinstance(t, str) else t for t in raw['topics']]
    validate_recorder(raw)
    for key in ('max_logs_mb', 'host_free_mb', 'keep_days', 'raw_keep_days'):
        cfg[key] = int(str(cfg[key]))
        if not (1 if key == 'max_logs_mb' else 0) <= cfg[key] <= 2147483647:
            raise ValueError(f'Invalid {key}')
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
    load_adapter(cfg['algorithm_archive'])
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
    values = {key: LaunchConfiguration(key).perform(context) for key in (*KEYS, *RAW)}
    cfg = resolve(profile, {k: v for k, v in values.items() if v != INHERIT})
    topic = '/flylab/diagnostics/collision_' + str(os.getpid())   # 按进程隔离, 防多实例串扰
    host, port = cfg.pop('host'), str(cfg.pop('port'))
    actions = [LogInfo(msg=f"Profile {profile} | clouds {cfg['cloud_topics']} | collision {cfg['collision']}")]
    if cfg['collision']:
        actions.append(Node(package='flylab_diagnostics', executable='collision_reader.py',
                            output='screen', arguments=[topic, host, port, cfg['vehicle']]))
    raw = cfg.pop('recorder')
    params = {k: ParameterValue(v, value_type=str) if isinstance(v, str) else v
              for k, v in cfg.items()}
    params['min_free_mb'] = raw['min_free_mb']
    params['collision_topic'] = topic
    if raw['mode'] != 'off':
        # 预生成 session_id: launch 期就定死, raw_recorder 与 flight_recorder 绑同一会话
        params['session_id'] = 's' + uuid.uuid4().hex
        raw_params = {k: v for k, v in raw.items() if k not in ('topics', 'triggers')}
        raw_params.update(root=params['root'], session_id=params['session_id'])
        actions.append(Node(package='flylab_diagnostics', executable='raw_recorder',
                            output='screen', parameters=[raw_params], sigterm_timeout='15',
                            ros_arguments=['-p', 'topics:=' + json.dumps(raw['topics']),
                                           '-p', 'triggers:=' + json.dumps(raw['triggers'])]))
    actions.append(Node(package='flylab_diagnostics', executable='flight_recorder',
                        output='screen', parameters=[params],
                        on_exit=[Shutdown(reason='flight_recorder exited')],
                        additional_env={'FLYLAB_LOG_PROFILE': profile,
                                        'FLYLAB_RAW_CONFIG': json.dumps(raw),
                                        'FLYLAB_STORAGE_CONFIG': json.dumps({
                                            k: cfg[k] for k in ('max_logs_mb', 'host_mount',
                                                                'host_free_mb', 'keep_days', 'raw_keep_days')}),
                                        'FLYLAB_LOG_HOST': host, 'FLYLAB_LOG_PORT': port}))
    return actions


def generate_launch_description():
    profiles = sorted(p.stem for p in (CONFIGS/'profiles').glob('*.yaml'))
    return LaunchDescription([
        DeclareLaunchArgument('profile', default_value='default', choices=profiles,
                              description='super and super_debug enable collision polling'),
        *[DeclareLaunchArgument(key, default_value=INHERIT,
                                description='Override profile setting ' + key) for key in (*KEYS, *RAW)],
        OpaqueFunction(function=start),
    ])

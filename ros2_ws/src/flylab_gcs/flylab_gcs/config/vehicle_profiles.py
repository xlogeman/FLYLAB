"""Resolve one SITL profile per teleop session, without falling back to Iris."""
import math
from pathlib import Path
import re

from ament_index_python.packages import get_package_share_directory
from ament_index_python.packages import PackageNotFoundError
import yaml

from .registry import PX4_MODELS


FIELDS = ('hover_thrust', 'thrust_span', 'tilt_deg', 'so3_kp_xy', 'so3_kv_xy',
          'so3_kp_z', 'so3_kv_z', 'so3_accel')


def resolve_target(px4_target, airsim_model):
    targets = {model['target'] for model in PX4_MODELS}
    detected = None
    if airsim_model:
        match = re.search(r'X(\d+)', airsim_model, re.I)
        if airsim_model.lower() in ('default', 'iris', 'none_iris'):
            detected = 'none_iris'
        elif match:
            detected = next((t for t in targets if t.endswith('x' + match[1])), None)
        if not detected:
            raise ValueError(f'无法识别 AirSim 机型 {airsim_model}')
    if px4_target and detected and px4_target != detected:
        raise ValueError(f'PX4 {px4_target} 与 AirSim {airsim_model} 不一致')
    target = px4_target or detected
    if target not in targets:
        raise ValueError(f'没有可用的机型标识 {target}')
    return target


def load_profile(target, directory=None):
    if directory is None:
        try:
            share = get_package_share_directory('flylab_control')
        except PackageNotFoundError as exc:
            raise ValueError('找不到 flylab_control 配置包') from exc
        directory = Path(share) / 'configs' / 'vehicle_profiles'
    path = directory / f'{target}.yaml'
    try:
        params = yaml.safe_load(path.read_text(encoding='utf-8'))['teleop_node']['ros__parameters']
    except (yaml.YAMLError, KeyError, TypeError) as exc:
        raise ValueError(f'{path.name} 格式错误') from exc
    if not isinstance(params, dict) or params.get('vehicle_profile') != target:
        raise ValueError(f'{path.name} 机型标识不匹配')
    # Older local profiles may still contain independent SO(3) limits.
    params.pop('so3_v_xy', None)
    params.pop('so3_v_z', None)
    if set(params) != set(FIELDS) | {'vehicle_profile'}:
        raise ValueError(f'{path.name} 字段不匹配 {set(params) ^ (set(FIELDS) | {"vehicle_profile"})}')
    for key in FIELDS:
        value = params[key]
        if type(value) not in (float, int) or not math.isfinite(value) or value <= 0:
            raise ValueError(f'{path.name} 参数 {key} 必须是有限正数')
    hover, span = params['hover_thrust'], params['thrust_span']
    if hover <= span or hover + span > 1 or params['tilt_deg'] >= 90:
        raise ValueError(f'{path.name} 推力范围或倾角无效')
    return params


def profile_args(params):
    # Pass the validated snapshot. ROS double parameters require decimal literals.
    args = ['-p', 'vehicle_profile:=' + params['vehicle_profile']]
    for key in FIELDS:
        args.extend(['-p', f'{key}:={float(params[key])}'])
    return args

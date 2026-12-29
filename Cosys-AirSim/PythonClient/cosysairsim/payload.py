"""BeimingSim 载荷 v1 协议编解码 (响应解码/槽位归一化/capabilities 校验)。
零 RPC/ROS/UI 依赖, 可离线单测。"""

import json
import math


class PayloadProtocolError(ValueError):
    """响应格式非法或协议版本不兼容 (与服务端约定不符)。"""


class PayloadError(RuntimeError):
    """响应本身合法 (v1 结构完整) 但业务层拒绝执行, 携带 error_code 供上层分支。"""

    def __init__(self, response):
        self.response = response
        self.error_code = response['error_code']
        super().__init__(response['message'] or self.error_code)


def encode_values(values):
    """属性/动作参数编码: 前置校验仅接受标量字典 (bool/int/float/str)。
    紧凑 JSON (allow_nan=False, nan 会抛错而非发出非法载荷)。"""
    if not isinstance(values, dict) or any(
            not isinstance(key, str) or type(value) not in (bool, int, float, str)
            for key, value in values.items()):
        raise TypeError('Expected a dict of string keys and scalar payload values')
    return json.dumps(values, ensure_ascii=False, allow_nan=False, separators=(',', ':'))


def _object(raw):
    """解码文本或字节响应, 兼容旧服务端直接回 JSON 的情况 (如旧 status RPC)。"""
    try:
        reply = json.loads(raw)
    except (TypeError, ValueError) as exc:
        raise PayloadProtocolError('Invalid payload response JSON') from exc
    if not isinstance(reply, dict):
        raise PayloadProtocolError('Expected a payload JSON object')
    return reply


def decode_response(raw):
    """按 v1 响应结构 (protocol_version/success/error_code/message/data) 严格
    校验, 协议不符抛 PayloadProtocolError; success=False 抛 PayloadError。
    success 与 error_code 做一致性检查 (成功当且仅当 error_code=='OK')。"""
    reply = _object(raw)
    if (type(reply.get('protocol_version')) is not int
            or reply['protocol_version'] != 1
            or type(reply.get('success')) is not bool
            or not isinstance(reply.get('error_code'), str)
            or not reply['error_code']
            or reply['success'] != (reply['error_code'] == 'OK')
            or not isinstance(reply.get('message'), str)
            or not isinstance(reply.get('data'), dict)):
        raise PayloadProtocolError('Expected a BeimingSim payload v1 response')
    if not reply['success']:
        raise PayloadError(reply)
    return reply['data']


def parse_payload_slots(raw):
    """槽位列表归一化: 校验必填字段并给旧服务端缺失字段补默认值
    (未挂载槽位统一填 type='none'/空串; 已挂载缺字段填 'unknown'/空串),
    不丢弃服务端附加字段、不改变槽位顺序 (panel 按序展示)。"""
    slots = _object(raw).get('slots')
    if not isinstance(slots, list):
        raise PayloadProtocolError('Expected a payload slots array')
    for index, slot in enumerate(slots):
        if (not isinstance(slot, dict) or type(slot.get('mounted')) is not bool
                or not isinstance(slot.get('name'), str) or not slot['name']):
            raise PayloadProtocolError(f'Invalid payload slot at index {index}')
        if not slot['mounted']:
            slot.update(type='none', device_id='', display_name='', instance_id='', state='none')
        else:
            for key in ('device_id', 'display_name', 'instance_id', 'type', 'state'):
                value = slot.setdefault(key, 'unknown' if key in ('type', 'state') else '')
                if not isinstance(value, str):
                    raise PayloadProtocolError(f'Invalid slots[{index}].{key}')
    return slots


def _number(value):
    """仅接受真数值 (bool 是 int 子类, 需 type 精确排除)。"""
    return type(value) is int or (type(value) is float and math.isfinite(value))


def _valid_default(kind, value):
    """默认值类型须与字段类型匹配; int32 额外要求范围内且无小数位。"""
    if kind == 'bool':
        return type(value) is bool
    if kind == 'string':
        return isinstance(value, str)
    if kind == 'int32':
        return _number(value) and -(2**31) <= value < 2**31 and value == int(value)
    return kind == 'double' and _number(value)


def _check_fields(fields, path, *, properties=False):
    """字段描述通用校验 (类型/默认值/unit/min/max), properties=True 额外
    要求 writable 标志; min/max 边界仅数值类型 (double/int32) 支持且须
    包含默认值 (default < min 或 > max 即非法)。"""
    if not isinstance(fields, dict):
        raise PayloadProtocolError(f'Expected an object at {path}')
    for name, field in fields.items():
        label = f'{path}.{name}'
        if not name or not isinstance(field, dict):
            raise PayloadProtocolError(f'Invalid field at {label}')
        kind, default = field.get('type'), field.get('default')
        if not _valid_default(kind, default):
            raise PayloadProtocolError(f'Invalid type or default at {label}')
        if properties and type(field.get('writable')) is not bool:
            raise PayloadProtocolError(f'Invalid writable flag at {label}')
        if 'unit' in field and not isinstance(field['unit'], str):
            raise PayloadProtocolError(f'Invalid unit at {label}')
        for bound in ('min', 'max'):
            if bound not in field:
                continue
            limit = field[bound]
            if (kind not in ('double', 'int32') or not _number(limit)
                    or (bound == 'min' and default < limit)
                    or (bound == 'max' and default > limit)):
                raise PayloadProtocolError(f'Invalid {bound} at {label}')


def validate_capabilities(data):
    """capabilities 描述校验: properties 与 actions 均须为对象, actions 的
    parameters 走字段通用校验; 校验通过原样返回 (保留服务端附加元数据)。"""
    _check_fields(data.get('properties'), 'properties', properties=True)
    actions = data.get('actions')
    if not isinstance(actions, dict):
        raise PayloadProtocolError('Expected an actions object')
    for name, action in actions.items():
        if not name or not isinstance(action, dict):
            raise PayloadProtocolError(f'Invalid action at actions.{name}')
        _check_fields(action.get('parameters'), f'actions.{name}.parameters')
    return data

"""BeimingSim payload v1 codecs. No RPC, ROS or UI dependencies."""

import json
import math


class PayloadProtocolError(ValueError):
    """Malformed response or incompatible BeimingSim protocol."""


class PayloadError(RuntimeError):
    """A valid v1 response rejected the operation."""

    def __init__(self, response):
        self.response = response
        self.error_code = response['error_code']
        super().__init__(response['message'] or self.error_code)


def encode_values(values):
    if not isinstance(values, dict) or any(
            not isinstance(key, str) or type(value) not in (bool, int, float, str)
            for key, value in values.items()):
        raise TypeError('Expected a dict of string keys and scalar payload values')
    return json.dumps(values, ensure_ascii=False, allow_nan=False, separators=(',', ':'))


def _object(raw):
    """Decode both text and byte replies, including legacy status JSON."""
    try:
        reply = json.loads(raw)
    except (TypeError, ValueError) as exc:
        raise PayloadProtocolError('Invalid payload response JSON') from exc
    if not isinstance(reply, dict):
        raise PayloadProtocolError('Expected a payload JSON object')
    return reply


def decode_response(raw):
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
    """Normalize optional metadata without dropping extra fields or changing slot order."""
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
    return type(value) is int or (type(value) is float and math.isfinite(value))


def _valid_default(kind, value):
    if kind == 'bool':
        return type(value) is bool
    if kind == 'string':
        return isinstance(value, str)
    if kind == 'int32':
        return _number(value) and -(2**31) <= value < 2**31 and value == int(value)
    return kind == 'double' and _number(value)


def _check_fields(fields, path, *, properties=False):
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
    """Validate v1 descriptors while preserving additional server metadata."""
    _check_fields(data.get('properties'), 'properties', properties=True)
    actions = data.get('actions')
    if not isinstance(actions, dict):
        raise PayloadProtocolError('Expected an actions object')
    for name, action in actions.items():
        if not name or not isinstance(action, dict):
            raise PayloadProtocolError(f'Invalid action at actions.{name}')
        _check_fields(action.get('parameters'), f'actions.{name}.parameters')
    return data

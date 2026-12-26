"""BeimingSim simGetPayloadStatus 返回 JSON 解析 (不依赖 asset 网格体名)。"""
import json


def parse_payload_slots(raw):
    """兼容新旧服务端: 原始字段全部透传, 扩展字段缺省时补默认值
    (type/device_id/display_name/instance_id/state, 见 payload_panel 模块头 JSON 契约)。"""
    slots = json.loads(raw).get('slots', [])
    for slot in slots:
        if not slot.get('mounted'):
            slot.update(type='none', device_id='', display_name='', instance_id='', state='none')
        else:
            slot.setdefault('instance_id', '')
            slot.setdefault('state', 'unknown')
            slot.setdefault('type', 'unknown')
            slot.setdefault('device_id', '')
            slot.setdefault('display_name', '')
    return slots

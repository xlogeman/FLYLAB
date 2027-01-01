"""设备数据订阅。属性订阅包含首次能力查询和后续属性轮询。"""

# 型号可显式设为 False，覆盖所属类别的订阅。未知设备只读槽位状态。
DEVICE_PROPERTIES = {'flashlight': True}
TYPE_PROPERTIES = {'light': True, 'gun': True}   # gun: 弹药遥测 + 面板门控


FAST_POLL_STATES = {'gun': {'active'}}

def needs_fast_poll(slot):
    states = FAST_POLL_STATES.get(slot.get('type'), ())
    return bool(slot.get('mounted')) and slot.get('state') in states


def resolve_entry(slot, by_device, by_type, default):
    """数据订阅和面板共用匹配顺序，各自独立注册。"""
    device = slot.get('device_id')
    if device in by_device:
        return by_device[device]
    return by_type.get(slot.get('type'), default)


def needs_properties(slot):
    return resolve_entry(slot, DEVICE_PROPERTIES, TYPE_PROPERTIES, False)

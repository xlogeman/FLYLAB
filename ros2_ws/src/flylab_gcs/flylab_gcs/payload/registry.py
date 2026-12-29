"""注册设备面板类；同一型号在不同槽位各自实例化。"""
from .devices.default import DefaultPanel

DEVICE_PANELS = {}
TYPE_PANELS = {}


def resolve_panel(slot):
    return (DEVICE_PANELS.get(slot.get('device_id'))
            or TYPE_PANELS.get(slot.get('type'))
            or DefaultPanel)

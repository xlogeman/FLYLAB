"""注册设备面板类；同一型号在不同槽位各自实例化。"""
from .devices.default import DefaultPanel
from .devices.flashlight import FlashlightPanel
from .devices.light import LightPanel
from .subscriptions import resolve_entry

DEVICE_PANELS = {'flashlight': FlashlightPanel}
TYPE_PANELS = {'light': LightPanel}


def resolve_panel(slot):
    return resolve_entry(slot, DEVICE_PANELS, TYPE_PANELS, DefaultPanel)

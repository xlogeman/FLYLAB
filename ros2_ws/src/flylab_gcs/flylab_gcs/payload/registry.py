"""注册设备面板类；同一型号在不同槽位各自实例化。"""
from .devices.default import DefaultPanel
from .devices.ak47 import Ak47Panel
from .devices.gun import GunPanel
from .devices.flashlight import FlashlightPanel
from .devices.light import LightPanel
from .subscriptions import resolve_entry

DEVICE_PANELS = {'flashlight': FlashlightPanel, 'ak47': Ak47Panel}
TYPE_PANELS = {'light': LightPanel, 'gun': GunPanel}


def resolve_panel(slot):
    return resolve_entry(slot, DEVICE_PANELS, TYPE_PANELS, DefaultPanel)

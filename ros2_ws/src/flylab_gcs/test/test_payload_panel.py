"""离屏测试，不连接仿真器。"""
import os
import unittest
from unittest.mock import patch

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
from PyQt5.QtCore import QObject, pyqtSignal
from PyQt5.QtWidgets import QApplication, QPushButton, QSlider

from flylab_gcs.payload.devices.ak47 import Ak47Panel
from flylab_gcs.payload.devices.gun import GunPanel
from flylab_gcs.payload.devices.base import DevicePanel
from flylab_gcs.payload.devices.default import DefaultPanel
from flylab_gcs.payload.panel import PayloadPanel
from flylab_gcs.payload.registry import DEVICE_PANELS, TYPE_PANELS, resolve_panel
from flylab_gcs.payload.subscriptions import needs_properties


class Service(QObject):
    status = pyqtSignal(object)
    finished = pyqtSignal(str)
    action_finished = pyqtSignal(str, str)

    def start(self):
        self.requests = []
        self.actions = []
        self.stopped = False

    def stop(self):
        self.stopped = True

    def detach(self, name):
        self.requests.append(name)

    def execute_action(self, instance, action, params=None):
        self.actions.append((instance, action, params))


class SamplePanel(DevicePanel):
    def __init__(self, parent):
        super().__init__(parent)
        self.slider = QSlider()
        self.content.addWidget(self.slider)
        self.actions.addWidget(QPushButton('开关'))
        self.disposed = False

    def update_status(self, slot):
        self.state = slot.get('state')

    def dispose(self):
        self.disposed = True


class ModelPanel(SamplePanel):
    pass


LEFT, RIGHT = 'socket_left', 'socket_right'


def mounted(name=LEFT, **fields):
    return dict(dict(name=name, mounted=True, type='sample', device_id='model',
                     instance_id=name, display_name='测试设备'), **fields)


class GunRegistryTests(unittest.TestCase):
    def test_model_and_category(self):
        slot = mounted(type='gun', device_id='ak47')
        self.assertIs(resolve_panel(slot), Ak47Panel)
        self.assertTrue(issubclass(Ak47Panel, GunPanel))
        # gun 类别订阅弹药遥测，供面板做空仓门控。
        self.assertTrue(needs_properties(slot))
        self.assertIs(resolve_panel(dict(slot, device_id='other')), GunPanel)


class PayloadTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        for registry, entries in [(DEVICE_PANELS, {'model': ModelPanel, 'ak47': GunPanel}),
                                  (TYPE_PANELS, {'sample': SamplePanel, 'gun': GunPanel})]:
            ctx = patch.dict(registry, entries, clear=True)
            ctx.start()
            self.addCleanup(ctx.stop)
        self.service = Service()
        self.panel = PayloadPanel(None, '', 0, service=self.service)
        self.panel.show()
        self.send = self.service.status.emit
        self.left = self.panel._slots[LEFT]

    def tearDown(self):
        self.panel.stop()
        self.panel.close()
        self.panel.deleteLater()
        self.app.processEvents()

    def test_resolution_and_default_layout(self):
        self.send([mounted()])
        self.assertIs(type(self.left.device), ModelPanel)
        self.send([mounted(device_id='other')])
        self.assertIs(type(self.left.device), SamplePanel)
        self.send([mounted(device_id='', type='unknown', display_name='Camera' * 25)])
        self.panel.resize(155, 140)
        self.app.processEvents()
        self.assertIsInstance(self.left.device, DefaultPanel)
        self.assertTrue(self.left.device.isHidden())
        self.assertTrue(self.left.device.action_bar.isHidden())
        self.assertIn('…', self.left.header.label.text())
        self.assertEqual(self.left.detach_button.geometry().bottomRight(),
                         self.left.rect().bottomRight())

    def test_header_alignment_across_states(self):
        self.panel.resize(220, 240)
        starts = set()
        for slots, mark, name in [
            ([mounted(LEFT), mounted(RIGHT)], '●', '测试设备'),
            (None, '--', '离线'),
            ([dict(name=k, mounted=False) for k in (LEFT, RIGHT)], '○', '空挂'),
        ]:
            self.send(slots)
            self.app.processEvents()
            for key, side in ((LEFT, '左侧'), (RIGHT, '右侧')):
                h = self.panel._slots[key].header
                self.assertEqual((h.side.text(), h.mark.text(), h.label.text()), (side, mark, name))
                for a, b in ((h.side, h.mark), (h.mark, h.label)):
                    self.assertEqual(b.x() - a.x() - a.width(), h.spacing())
                starts.add(h.label.x())
        self.assertEqual(len(starts), 1)

    def test_poll_reconnect_and_replace(self):
        self.send([mounted()])
        d = self.left.device
        d.slider.setValue(37)
        self.send(None)
        self.assertFalse(d.slider.isEnabled())
        self.assertFalse(d.action_bar.isEnabled())
        self.assertFalse(self.left.detach_button.isEnabled())
        self.send([mounted(state='active')])
        self.assertIs(d, self.left.device)
        self.assertTrue(d.slider.isEnabled())
        self.assertEqual((d.slider.value(), d.state), (37, 'active'))
        self.send([mounted(instance_id='new')])
        self.assertTrue(d.disposed)
        self.assertIsNot(self.left.device, d)
        self.send([dict(name=LEFT, mounted=False)])
        self.assertIsNone(self.left.device)
        self.assertFalse(self.left.detach_button.isEnabled())

    def test_reorder_and_detach(self):
        self.send([mounted(), mounted(RIGHT)])
        right = self.panel._slots[RIGHT]
        d = self.left.device
        self.assertIsNot(d, right.device)
        self.send([mounted(RIGHT), mounted()])
        self.assertIs(self.panel._slots[LEFT].device, d)
        self.left.detach_button.click()
        self.send([mounted(), mounted(RIGHT)])
        self.left.detach_button.click()
        self.assertTrue(right.detach_button.isEnabled())
        self.assertEqual(self.service.requests, [LEFT])
        self.send([mounted(RIGHT)])
        self.assertTrue(d.disposed)
        self.send([mounted()])
        self.assertFalse(self.panel._slots[LEFT].detach_button.isEnabled())
        self.service.finished.emit(LEFT)
        self.send([mounted()])
        self.assertTrue(self.panel._slots[LEFT].detach_button.isEnabled())

    def test_action_round_trip(self):
        self.send([mounted(type='gun', device_id='ak47')])
        d = self.left.device
        self.assertIsInstance(d, GunPanel)
        # 手动同步在线态与弹药，脱离假 service 的属性通道。
        d.update_properties({'ammo': 30}, {'properties': {'ammo': {
            'type': 'int32', 'default': 30, 'min': 0, 'max': 30, 'writable': False}}})
        self.app.processEvents()
        self.assertTrue(d.fire.isEnabled())
        d.fire.click()
        self.assertEqual(self.service.actions, [(LEFT, 'fire', {})])
        self.assertFalse(d.fire.isEnabled())     # 在途禁用
        d.fire.click()                            # 在途重复点击被拦截
        self.assertEqual(len(self.service.actions), 1)
        self.service.action_finished.emit(LEFT, 'fire')
        self.assertTrue(d.fire.isEnabled())
        self.assertTrue(d.reload_button.isEnabled())
        # 换实例后旧实例的收尾不转发，新实例的收尾正常释放。
        self.send([mounted(instance_id='new', type='gun', device_id='ak47')])
        new = self.left.device
        self.assertIsNot(new, d)
        new._pending.add('reload')
        self.service.action_finished.emit(LEFT, 'reload')
        self.assertIn('reload', new._pending)
        self.service.action_finished.emit('new', 'reload')
        self.assertNotIn('reload', new._pending)

    def test_stop(self):
        self.send([mounted()])
        d = self.left.device
        self.panel.stop()
        self.send([mounted()])
        self.assertTrue(d.disposed and self.service.stopped)
        self.assertIsNone(self.left.device)

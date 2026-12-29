"""真实面板与通信服务，使用内存中的模拟 AirSim。"""
import os
import unittest
from unittest.mock import Mock

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
from PyQt5.QtWidgets import QApplication

from flylab_gcs.payload.panel import PayloadPanel
from flylab_gcs.payload.service import PayloadService


class FlashlightTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        self.service = PayloadService(Mock(), '', 0, None)
        self.service.start = Mock()
        self.panel = PayloadPanel(None, '', 0, service=self.service)
        self.client = Mock()
        self.state = {key: dict(enabled=True, intensity=3000, outer_cone_angle=16,
                                temperature=5500) for key in ('left', 'right')}
        self.client.simGetPayloadSlots.side_effect = lambda vehicle: [
            dict(name='socket_' + key, instance_id=key, mounted=True,
                 device_id='flashlight', display_name='手电筒') for key in self.state]
        self.client.simGetPayloadProperties.side_effect = lambda v, k: self.state[k].copy()
        self.write = self.client.simSetPayloadProperties
        self.write.side_effect = lambda v, k, data: self.state[k].update(data)
        self.refresh()
        self.panel.resize(155, 235)
        self.panel.show()
        self.app.processEvents()
        self.device = self.panel._slots['socket_left'].device

    def refresh(self):
        self.service.status.emit(self.service._snapshot(self.client))

    def tearDown(self):
        self.panel.stop()
        self.panel.close()
        self.panel.deleteLater()

    def test_controls(self):
        d = self.device
        self.assertTrue(d.power.isChecked())
        self.assertLessEqual(self.panel.width(), 155)
        old = self.service._snapshot(self.client)
        d.power.click()
        self.service.status.emit(old)
        self.assertFalse(d.power.isChecked())
        self.refresh()
        self.write.assert_called_once_with('PX4', 'left', {'enabled': False})
        self.assertTrue(self.state['right']['enabled'])
        for key, value in [('intensity', 4500), ('temperature', 3100), ('outer_cone_angle', 24)]:
            slider, label = d.sliders[key]
            slider.setSliderDown(True)
            slider.setValue(value)
            self.refresh()
            self.assertEqual(slider.value(), value)
            slider.setSliderDown(False)
            self.refresh()
            self.assertEqual(self.state['left'][key], value)
        self.assertEqual(self.write.call_count, 4)

    def test_recovery(self):
        self.write.side_effect = RuntimeError()
        self.device.power.click()
        self.refresh()
        self.assertTrue(self.device.power.isChecked())
        read = self.client.simGetPayloadProperties
        original = read.side_effect
        read.side_effect = RuntimeError()
        self.refresh()
        self.assertFalse(self.device.power.isEnabled())
        self.assertTrue(self.panel._slots['socket_left'].detach_button.isEnabled())
        read.side_effect = original
        self.refresh()
        self.assertTrue(self.device.power.isEnabled())
        self.service.status.emit(None)
        self.assertFalse(self.device.power.isEnabled())
        self.refresh()
        self.assertTrue(self.device.power.isEnabled())

    def test_removed_before_write(self):
        self.device.power.click()
        del self.state['left']
        self.refresh()
        self.write.assert_not_called()

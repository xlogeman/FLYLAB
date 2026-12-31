"""真实面板与通信服务，使用内存中的模拟 AirSim。"""
import os
import unittest
from unittest.mock import Mock

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
from PyQt5.QtCore import Qt
from PyQt5.QtTest import QSignalSpy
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
        self.caps = self.client.simGetPayloadCapabilities
        self.caps.side_effect = self.capabilities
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

    @staticmethod
    def capabilities(vehicle, instance):
        def number(default, low, high, unit):
            return dict(type='double', default=default, min=low, max=high, unit=unit, writable=True)
        return dict(actions={}, properties=dict(
            enabled=dict(type='bool', default=True, writable=True),
            intensity=number(3000, 0, 10000, 'lm'),
            outer_cone_angle=number(16, 1, 80, 'deg'),
            temperature=number(5500, 1000, 12000, 'K')))

    def refresh(self):
        self.service.status.emit(self.service._snapshot(self.client))

    def tearDown(self):
        self.panel.stop()
        self.panel.close()
        self.panel.deleteLater()

    def test_controls(self):
        d = self.device
        self.assertTrue(d.power.isChecked())
        self.assertEqual(d.power.text(), '开启')
        detach = self.panel._slots['socket_left'].detach_button
        power_pos = d.power.mapToGlobal(d.power.rect().topLeft())
        detach_pos = detach.mapToGlobal(detach.rect().topLeft())
        self.assertEqual(power_pos.x(), detach_pos.x())
        self.assertLessEqual(power_pos.y() + d.power.height(), detach_pos.y())
        self.assertEqual(len({label.x() for _, label in d.sliders.values()}), 1)
        for slider, label in d.sliders.values():
            self.assertTrue(label.alignment() & Qt.AlignLeft)
            self.assertLess(label.mapToGlobal(label.rect().topRight()).x(), power_pos.x())
        self.assertLessEqual(self.panel.width(), 155)
        old = self.service._snapshot(self.client)
        d.power.click()
        self.service.status.emit(old)
        self.assertFalse(d.power.isChecked())
        self.assertEqual(d.power.text(), '关闭')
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

    def test_light_without_temperature_or_cone(self):
        self.client.simGetPayloadSlots.side_effect = lambda vehicle: [
            dict(name='socket_new', instance_id='new', mounted=True,
                 device_id='sample_light', type='light', display_name='测试灯')]
        self.state['new'] = dict(enabled=False, intensity=700)
        caps = self.capabilities('PX4', 'new')
        fields = caps['properties']
        del fields['temperature'], fields['outer_cone_angle']
        fields['intensity']['writable'] = False
        self.caps.side_effect = [caps]
        self.refresh()
        device = self.panel._slots['socket_new'].device
        self.assertEqual(set(device.sliders), {'intensity'})
        device.update_properties(self.state['left'], self.capabilities('PX4', 'left'))
        self.assertEqual(set(device.sliders), {'intensity'})
        device.update_properties(self.state['new'], caps)
        slider, label = device.sliders['intensity']
        self.assertFalse(slider.isEnabled())
        self.assertEqual(label.text(), '700 lm')
        device.power.click()
        self.refresh()
        self.write.assert_called_once_with('PX4', 'new', {'enabled': True})

    def test_no_power_property(self):
        caps = self.capabilities('PX4', 'left')
        del caps['properties']['enabled']
        data = self.state['left'].copy()
        del data['enabled']
        self.device.update_properties(data, caps)
        self.assertTrue(self.device.power.isHidden())
        self.assertTrue(self.device.sliders['temperature'][0].isEnabled())

    def test_live_drag(self):
        sent = QSignalSpy(self.device.properties_requested)
        for key in self.device.fields:
            slider, _ = self.device.sliders[key]
            slider.setSliderDown(True)
            for value in (slider.value() + 2, slider.value() + 4):
                slider.setValue(value - 1)
                slider.setValue(value)
                self.assertTrue(sent.wait(500))
                self.refresh()
                self.assertEqual(self.state['left'][key], value)
            slider.setValue(value + 1)
            slider.setSliderDown(False)
            self.refresh()
            self.assertEqual(self.state['left'][key], value + 1)
        self.assertEqual(len(sent), 9)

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

    def test_capabilities_per_instance(self):
        self.refresh()
        self.assertEqual(self.caps.call_count, 2)
        del self.state['left']
        self.refresh()
        self.assertNotIn('left', self.service._capabilities)
        caps = self.capabilities('PX4', 'new')
        fields = caps['properties']
        fields['intensity'].update(min=50, max=30000, unit='cd')
        fields['temperature']['writable'] = fields['enabled']['writable'] = False
        self.caps.side_effect = [caps]
        self.state['new'] = dict(self.state['right'], intensity=25000)
        self.refresh()
        self.caps.assert_called_with('PX4', 'new')
        device = self.panel._slots['socket_new'].device
        slider, label = device.sliders['intensity']
        self.assertEqual((slider.minimum(), slider.maximum()), (50, 30000))
        self.assertEqual(label.text(), '25000 cd')
        self.assertFalse(device.power.isEnabled())
        self.assertFalse(device.sliders['temperature'][0].isEnabled())
        self.assertTrue(slider.isEnabled())
        right = self.panel._slots['socket_right'].device
        self.assertEqual(right.sliders['intensity'][0].maximum(), 10000)
        self.write.assert_not_called()
        slider.setSliderDown(True)
        slider.setValue(28000)
        slider.setSliderDown(False)
        self.refresh()
        self.write.assert_called_once_with('PX4', 'new', {'intensity': 28000})

    def test_capability_retry(self):
        self.service._capabilities.clear()
        self.caps.side_effect = [RuntimeError(), self.capabilities('PX4', 'right'),
                                 self.capabilities('PX4', 'left')]
        self.refresh()
        self.assertFalse(self.device.isEnabled())
        self.assertTrue(self.panel._slots['socket_right'].device.isEnabled())
        self.refresh()
        self.assertTrue(self.device.isEnabled())
        self.write.assert_not_called()

    def test_inflight_edit_only_blocks_own_properties(self):
        right = self.panel._slots['socket_right'].device
        self.state['right']['intensity'] = 6200
        get_slots = self.client.simGetPayloadSlots
        original = get_slots.side_effect

        def edit_during_query(vehicle):
            self.device.power.click()
            return original(vehicle)

        get_slots.side_effect = edit_during_query
        self.refresh()
        get_slots.side_effect = original
        self.write.assert_not_called()
        self.assertFalse(self.device.power.isChecked())
        self.assertEqual(right.sliders['intensity'][0].value(), 6200)
        self.refresh()
        self.assertFalse(self.state['left']['enabled'])
        right.power.click()
        self.device.power.click()
        slots = self.service._snapshot(self.client)
        self.assertEqual({s['instance_id']: s['_revision'] for s in slots},
                         {'left': 2, 'right': 1})
        self.service.status.emit(slots)
        self.assertTrue(self.device.power.isChecked())
        self.assertFalse(right.power.isChecked())

    def test_stale_properties_do_not_block_slot_removal(self):
        del self.state['right']
        old = self.service._snapshot(self.client)
        self.device.power.click()
        self.service.status.emit(old)
        self.assertNotIn('socket_right', self.panel._slots)
        self.assertFalse(self.device.power.isChecked())

    def test_removed_before_write(self):
        self.device.power.click()
        del self.state['left']
        self.refresh()
        self.write.assert_not_called()
        self.assertNotIn('left', self.panel._revisions)
        self.assertNotIn('left', self.service._revisions)

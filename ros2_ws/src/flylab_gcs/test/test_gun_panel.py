"""枪械面板与动作链路，使用内存中的模拟 AirSim。"""
import os
import unittest
from unittest.mock import Mock, patch

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
from PyQt5.QtWidgets import QApplication

from flylab_gcs.payload import service as service_module
from flylab_gcs.payload.devices.ak47 import Ak47Panel
from flylab_gcs.payload.panel import PayloadPanel
from flylab_gcs.payload.service import PayloadService


def capabilities(vehicle, instance):
    return dict(actions={}, properties=dict(
        ammo=dict(type='int32', default=30, min=0, max=30, writable=False)))


class GunTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        self.service = PayloadService(Mock(), '', 0, None)
        self.service.start = Mock()
        self.panel = PayloadPanel(None, '', 0, service=self.service)
        self.client = Mock()
        self.client.simGetPayloadCapabilities.side_effect = capabilities
        self.ammo = {'left': 30, 'right': 30}
        self.calls = []
        self.client.simGetPayloadSlots.side_effect = lambda vehicle: [
            dict(name='socket_' + key, instance_id=key, mounted=True,
                 device_id='ak47', type='gun', display_name='AK-47') for key in self.ammo]
        self.client.simGetPayloadProperties.side_effect = lambda v, k: {'ammo': self.ammo[k]}
        self.client.simExecutePayloadAction.side_effect = self._act
        # _execute/_snapshot 经 service._connect() 建客户端，注入模拟实现。
        patcher = patch.object(service_module.airsim, 'MultirotorClient',
                               return_value=self.client)
        patcher.start()
        self.addCleanup(patcher.stop)
        self.refresh()
        self.panel.resize(155, 160)
        self.panel.show()
        self.app.processEvents()
        self.device = self.panel._slots['socket_left'].device

    def _act(self, vehicle, instance, action, params=None):
        self.calls.append((instance, action, params))
        if action == 'fire':
            if self.ammo[instance] <= 0:
                raise service_module.airsim.PayloadError(
                    dict(error_code='DEVICE_BUSY', message='空仓'))
            self.ammo[instance] -= 1
        elif action == 'reload':
            self.ammo[instance] = 30
        return {}

    def refresh(self):
        self.service.status.emit(self.service._snapshot(self.client))

    def tearDown(self):
        self.panel.stop()
        self.panel.close()
        self.panel.deleteLater()
        self.app.processEvents()

    def test_ammo_display_and_type_panel(self):
        self.assertIsInstance(self.device, Ak47Panel)
        self.assertEqual(self.device.ammo_label.text(), '弹药 30/30')
        self.assertTrue(self.device.fire.isEnabled())
        self.assertTrue(self.device.reload_button.isEnabled())

    def test_fire_and_reload_round_trip(self):
        # 动作走独立线程，这里直接调用同步执行体，避免测试依赖调度时序。
        self.service._execute('left', 'fire', {})
        self.assertEqual(self.calls, [('left', 'fire', {})])
        self.assertEqual(self.ammo['left'], 29)
        self.refresh()
        self.assertEqual(self.device.ammo_label.text(), '弹药 29/30')
        self.service._execute('left', 'reload', {})
        self.assertEqual(self.ammo['left'], 30)
        self.refresh()
        self.assertEqual(self.device.ammo_label.text(), '弹药 30/30')

    def test_pending_buttons(self):
        d = self.device
        self.service.execute_action = Mock()
        d.fire.click()
        self.service.execute_action.assert_called_once_with('left', 'fire', {})
        self.assertFalse(d.fire.isEnabled())      # 在途禁用
        self.assertTrue(d.reload_button.isEnabled())
        d.fire.click()                            # 在途重复点击被拦截
        self.service.execute_action.assert_called_once()
        self.service.action_finished.emit('left', 'fire')
        self.assertTrue(d.fire.isEnabled())
        self.service.execute_action.reset_mock()
        d.reload_button.click()
        self.service.execute_action.assert_called_once_with('left', 'reload', {})
        self.assertFalse(d.reload_button.isEnabled())
        self.service.action_finished.emit('left', 'reload')
        self.assertTrue(d.reload_button.isEnabled())

    def test_empty_magazine(self):
        self.ammo['left'] = 0
        self.refresh()
        d = self.device
        self.assertEqual(d.ammo_label.text(), '弹药 0/30')
        self.assertFalse(d.fire.isEnabled())      # 本地空仓门控
        # 绕过 UI 强发仍被服务端拒绝，日志记录 DEVICE_BUSY。
        self.service._execute('left', 'fire', {})
        self.service.log.warning.assert_called()
        self.assertEqual(self.ammo['left'], 0)
        # 换弹走 UI 请求路径，回填后恢复开火。
        self.service.execute_action = Mock()
        d.reload_button.click()
        self.service.execute_action.assert_called_once_with('left', 'reload', {})
        self.ammo['left'] = 30
        self.service.action_finished.emit('left', 'reload')
        self.refresh()
        self.assertTrue(d.fire.isEnabled())

    def test_transport_failure_still_finishes(self):
        done = []
        self.service.action_finished.connect(lambda i, a: done.append((i, a)))
        self.client.simExecutePayloadAction.side_effect = RuntimeError('down')
        self.service._execute('left', 'fire', {})
        self.service.log.error.assert_called()
        self.assertEqual(done, [('left', 'fire')])   # 失败也发收尾, 面板释放按钮

    def test_offline(self):
        self.service.status.emit(None)
        self.assertFalse(self.device.fire.isEnabled())
        self.assertFalse(self.device.reload_button.isEnabled())

    def test_gun_without_ammo_telemetry(self):
        # 未声明 ammo 的枪械: 标签占位，按钮不做本地门控，交给服务端把关。
        def caps(vehicle, instance):
            c = capabilities(vehicle, instance)
            if instance == 'left':
                del c['properties']['ammo']
            return c
        self.client.simGetPayloadCapabilities.side_effect = caps
        self.client.simGetPayloadProperties.side_effect = lambda v, k: {}
        self.service._capabilities.clear()
        self.refresh()
        d = self.device
        self.assertEqual(d.ammo_label.text(), '弹药 --')
        self.assertTrue(d.fire.isEnabled())
        self.assertTrue(d.reload_button.isEnabled())

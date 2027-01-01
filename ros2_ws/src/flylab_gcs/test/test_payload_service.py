"""仅用模拟 RPC 测试数据订阅，不创建应用或设备面板。"""
import time
import unittest
from unittest.mock import Mock, patch

from flylab_gcs.payload import service as service_module
from flylab_gcs.payload.service import PayloadService
from flylab_gcs.payload.subscriptions import DEVICE_PROPERTIES, TYPE_PROPERTIES


class SubscriptionTests(unittest.TestCase):
    @patch.dict(DEVICE_PROPERTIES, {'passive': False}, clear=True)
    @patch.dict(TYPE_PROPERTIES, {'sensor': True}, clear=True)
    def test_subscription_without_panel(self):
        service = PayloadService(Mock(), '', 0, None)
        client = Mock()
        client.simGetPayloadSlots.return_value = [
            dict(mounted=True, instance_id='a', device_id='probe', type='sensor'),
            dict(mounted=True, instance_id='b', device_id='passive', type='sensor'),
            dict(mounted=True, instance_id='c', device_id='unknown', type='other'),
        ]
        client.simGetPayloadProperties.return_value = {'value': 42}
        active, passive, unknown = service._snapshot(client)
        client.simGetPayloadCapabilities.assert_called_once_with('PX4', 'a')
        client.simGetPayloadProperties.assert_called_once_with('PX4', 'a')
        self.assertEqual(active['_properties'], {'value': 42})
        for slot in (passive, unknown):
            self.assertNotIn('_properties', slot)
            self.assertNotIn('_capabilities', slot)


class FastPollTests(unittest.TestCase):
    def test_needs_fast_poll(self):
        needs = PayloadService._needs_fast_poll
        self.assertFalse(needs(None))
        self.assertFalse(needs([]))
        # 枪械连射 (active) 触发快速轮询；idle、灯具 active、旧服务端
        # 缺 state 字段均不触发。
        self.assertTrue(needs([dict(mounted=True, instance_id='a',
                                    type='gun', state='active')]))
        self.assertFalse(needs([dict(mounted=True, instance_id='a',
                                     type='gun', state='idle')]))
        self.assertFalse(needs([dict(mounted=True, instance_id='a',
                                     type='light', state='active')]))
        self.assertFalse(needs([dict(mounted=True, instance_id='a', type='gun')]))

    def test_registered_poll_state(self):
        from unittest.mock import patch
        from flylab_gcs.payload.subscriptions import FAST_POLL_STATES

        slot = dict(type='sensor', state='sampling', mounted=True)
        with patch.dict(FAST_POLL_STATES, sensor={'sampling'}):
            self.assertTrue(PayloadService._needs_fast_poll([{}, slot]))
            slot['mounted'] = False
            self.assertFalse(PayloadService._needs_fast_poll([slot]))

    def test_action_boosts_polling(self):
        service = PayloadService(Mock(), '', 0, None)
        client = Mock()
        client.simExecutePayloadAction.return_value = {}
        with patch.object(service_module.airsim, 'MultirotorClient',
                          return_value=client):
            service._execute('a', 'fire', {})
        client.simExecutePayloadAction.assert_called_once_with('PX4', 'a', 'fire', {})
        self.assertGreater(service._boost_until, time.monotonic())

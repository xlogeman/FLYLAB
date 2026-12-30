"""仅用模拟 RPC 测试数据订阅，不创建应用或设备面板。"""
import unittest
from unittest.mock import Mock, patch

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

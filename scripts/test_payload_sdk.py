"""载荷 SDK 离线单测 (mock RPC, 共 6 项: 读写编解码/非法参数/业务错误/
坏响应/旧服务端与超时)。运行: python3 scripts/test_payload_sdk.py, 无需 UE 或 ROS。"""
import json
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'Cosys-AirSim/PythonClient'))
import cosysairsim as sdk
from msgpackrpc.error import RPCError, TimeoutError


def reply(data, code='OK'):
    # 构造合法 v1 响应 JSON (与服务端 protocol_version=1 约定一致)
    return json.dumps(dict(protocol_version=1, success=code == 'OK',
                           error_code=code, message='', data=data))


class PayloadTests(unittest.TestCase):
    def setUp(self):
        # 跳过 __init__ 直接造裸实例, 只 mock 底层 RPC 不建真实连接
        self.api = sdk.MultirotorClient.__new__(sdk.MultirotorClient)
        self.api.client = Mock()
        self.call = self.api.client.call
        self.target = ('PX4', 'a' * 32)

    def test_reads(self):
        caps = {'properties': {}, 'actions': {}}
        self.call.return_value = reply(caps).encode()
        self.assertEqual(self.api.simGetPayloadCapabilities(*self.target), caps)
        self.call.assert_called_once_with('simGetPayloadCapabilities', *self.target)
        self.call.return_value = reply({'sample': 1})
        self.assertEqual(self.api.simGetPayloadProperties(*self.target), {'sample': 1})
        self.call.assert_called_with('simGetPayloadProperties', *self.target)

    def test_writes(self):
        self.call.return_value = reply({})
        values = {'name': '样例', 'active': False, 'sample': 3, 'ratio': 0.2}
        self.assertEqual(self.api.simSetPayloadProperties(*self.target, values), {})
        self.assertEqual(self.call.call_args.args[:-1], ('simSetPayloadProperties', *self.target))
        self.assertEqual(json.loads(self.call.call_args.args[-1]), values)
        self.api.simExecutePayloadAction(*self.target, 'record')
        self.call.assert_called_with('simExecutePayloadAction', *self.target, 'record', '{}')
        self.api.simExecutePayloadAction(*self.target, 'record', {'sample': 2})
        self.call.assert_called_with('simExecutePayloadAction', *self.target, 'record', '{"sample":2}')

    def test_bad_arguments(self):
        for values in (None, [], {1: 'x'}, {'x': []}, {'x': float('nan')}):
            with self.assertRaises((ValueError, TypeError)):
                self.api.simSetPayloadProperties(*self.target, values)
        self.call.assert_not_called()

    def test_business_errors(self):
        for code in ('STALE_INSTANCE', 'UNSUPPORTED_PROPERTY', 'UNSUPPORTED_ACTION'):
            self.call.return_value = reply({}, code)
            with self.assertRaises(sdk.PayloadError) as caught:
                self.api.simExecutePayloadAction(*self.target, 'record')
            self.assertEqual(caught.exception.error_code, code)
        self.assertEqual(self.call.call_count, 3)

    def test_bad_response(self):
        for raw in ('broken', '[]', '{}', reply({}), reply([]),
                    reply({}).replace('"protocol_version": 1', '"protocol_version": 2')):
            self.call.return_value = raw
            with self.assertRaises(sdk.PayloadProtocolError):
                self.api.simGetPayloadCapabilities(*self.target)

    def test_old_server_and_timeout(self):
        self.call.return_value = '{"slots":[]}'
        self.assertEqual(self.api.simGetPayloadSlots('PX4'), [])
        self.call.assert_called_once_with('simGetPayloadSlots', 'PX4')
        for error in (RPCError('no such method'), TimeoutError('timeout')):
            self.call.side_effect = error
            with self.assertRaises(type(error)):
                self.api.simExecutePayloadAction(*self.target, 'record')
        self.assertEqual(self.call.call_count, 3)


if __name__ == '__main__':
    unittest.main()

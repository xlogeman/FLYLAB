"""外设面板后台 RPC 服务: 1s 轮询槽位状态 + 一次性分离线程, 均经 Qt 信号
投递回 GUI 线程 (面板只做展示)。"""
import threading
import time

from PyQt5.QtCore import QObject, pyqtSignal

from .subscriptions import needs_properties

# 独立安装 cosysairsim 时直接 import, 否则回退仓库内 PythonClient
try:
    import cosysairsim as airsim
except ImportError:
    import sys
    sys.path.insert(0, '/root/flylab/Cosys-AirSim/PythonClient')
    import cosysairsim as airsim

VEHICLE = 'PX4'          # 与 vehicle_control 同一目标机
POLL_INTERVAL = 1.0      # 轮询周期 (s)
FAST_POLL_INTERVAL = 0.1  # 连射/动作收尾后的快速轮询周期 (s)
BOOST_SECONDS = 1.5      # 动作收尾后快速轮询的持续时间 (s)
RPC_TIMEOUT = 2.0        # 客户端短超时, 断连快速失败


class PayloadService(QObject):
    status = pyqtSignal(object)   # 槽位列表 (在线) / None (离线), panel 据此切换占位显示
    finished = pyqtSignal(str)    # 分离 RPC 收尾 (无论成败), panel 释放该槽位在途标记
    action_finished = pyqtSignal(str, str)  # (instance, action) 动作 RPC 收尾, panel 释放在途按钮

    def __init__(self, log, host, port, parent):
        super().__init__(parent)
        self.log = log
        self.host, self.port = host, int(port)
        self._stopped = threading.Event()
        self._wake = threading.Event()
        self._lock = threading.Lock()
        self._writes = {}
        self._revisions = {}
        self._read_errors = set()
        self._capabilities = {}
        self._boost_until = 0.0   # 动作收尾后的快速轮询截止时刻 (monotonic)

    def start(self):
        threading.Thread(target=self._run, daemon=True).start()

    def detach(self, name):
        # 已停止后不再受理分离 (轮询线程已退, 分离结果也无 GUI 可投递)
        if not self._stopped.is_set():
            threading.Thread(target=self._detach, args=(name,), daemon=True).start()

    def execute_action(self, instance, action, params=None):
        # 动作是一次性操作, 与分离同样走一次性线程, 完成后发 action_finished
        if not self._stopped.is_set():
            threading.Thread(target=self._execute, args=(instance, action, params), daemon=True).start()

    def stop(self):
        # 置位 Event 即通知轮询线程退出 (含等待中), 线程自身收尾关闭连接
        self._stopped.set()
        self._wake.set()

    def write_properties(self, instance, changes, revision):
        with self._lock:
            self._writes.setdefault(instance, {}).update(changes)
            self._revisions[instance] = revision
            self._wake.set()

    @staticmethod
    def _needs_fast_poll(slots):
        # 枪械连射期间设备工作状态为 active (旧服务端无 state 字段则退回
        # 动作收尾加速)，用短周期轮询让弹药遥测接近实时；灯具等其他设备
        # 的 active 不触发，避免常态加速。
        if not slots:
            return False
        return any(s.get('mounted') and s.get('type') == 'gun'
                   and s.get('state') == 'active' for s in slots)

    def _snapshot(self, client):
        # 单一线程串行写入和回读。先核对实例，已换装的请求直接丢弃。
        with self._lock:
            self._wake.clear()
            writes, self._writes = self._writes, {}
            # 版本与本轮写入一起截取，RPC 期间新增的编辑归下一轮。
            revisions = self._revisions.copy()
        slots = client.simGetPayloadSlots(VEHICLE)
        mounted = {s.get('instance_id') for s in slots if s.get('mounted')}
        with self._lock:
            for instance in revisions.keys() - mounted:
                if instance not in self._writes:
                    del self._revisions[instance]
        for instance in self._capabilities.keys() - mounted:
            del self._capabilities[instance]
        failed = set()
        for slot in slots:
            instance = slot.get('instance_id')
            slot['_revision'] = revisions.get(instance, 0)
            if (not slot.get('mounted') or not instance
                    or not needs_properties(slot)):
                continue
            # 能力在同一次挂载期间固定。查询失败时不缓存，下轮重试。
            try:
                if instance not in self._capabilities:
                    self._capabilities[instance] = client.simGetPayloadCapabilities(VEHICLE, instance)
                slot['_capabilities'] = self._capabilities[instance]
            except Exception as exc:
                failed.add(instance)
                if instance not in self._read_errors:
                    self.log.warning(f'外设 {instance} 能力查询失败: {exc}')
                continue
            if instance in writes and not self._stopped.is_set():
                try:
                    client.simSetPayloadProperties(VEHICLE, instance, writes[instance])
                except Exception as exc:
                    self.log.warning(f'外设 {instance} 写入失败，重新读取实际值: {exc}')
            try:
                slot['_properties'] = client.simGetPayloadProperties(VEHICLE, instance)
            except Exception as exc:
                failed.add(instance)
                if instance not in self._read_errors:
                    self.log.warning(f'外设 {instance} 属性查询失败: {exc}')
        self._read_errors = failed
        return slots

    def _run(self):
        online = False   # 仅记录状态跳变时刻, 避免每秒重复打连接/断连日志
        while not self._stopped.is_set():
            client = None
            try:
                client = self._connect()
                while not self._stopped.is_set():
                    start = time.monotonic()
                    slots = self._snapshot(client)
                    if self._stopped.is_set():   # 停止后不再发信号 (GUI 可能已销毁)
                        return
                    self.status.emit(slots)
                    if not online:
                        self.log.info(f'外设面板: 已连接 AirSim {self.host}:{self.port}')
                        online = True
                    # 连射中或动作收尾后用短周期刷新遥测，其余按正常周期；
                    # Event.wait 保证 stop() 可即刻唤醒退出
                    fast = (time.monotonic() < self._boost_until
                            or self._needs_fast_poll(slots))
                    interval = FAST_POLL_INTERVAL if fast else POLL_INTERVAL
                    self._wake.wait(max(0, interval - (time.monotonic() - start)))
            except Exception as exc:
                self._capabilities.clear()
                with self._lock:
                    self._writes.clear()
                if self._stopped.is_set():
                    return
                self.status.emit(None)   # 离线态: panel 槽位块常驻, 数据行 '--' 占位
                if online:
                    self.log.warning(f'外设面板: 状态查询失败: {exc}')
                    online = False
                self._stopped.wait(POLL_INTERVAL)   # 断连后按整周期重试, 不密集重连
            finally:
                # 每次 RPC 会话 (含失败) 后关闭底层 msgpackrpc 连接防泄漏
                if client is not None:
                    client.client.close()

    def _connect(self):
        return airsim.MultirotorClient(ip=self.host, port=self.port, timeout_value=RPC_TIMEOUT)

    def _execute(self, instance, action, params):
        # 一次性线程: 业务拒绝 (空仓开火等) 经 PayloadError 按错误码记日志,
        # 传输异常单独报错; 无论成败都发 action_finished 让面板释放在途按钮
        client = None
        try:
            client = self._connect()
            client.simExecutePayloadAction(VEHICLE, instance, action, params or {})
            self.log.info(f'外设 {instance}: 动作 {action} 已执行')
        except airsim.PayloadError as exc:
            self.log.warning(f'外设 {instance}: 动作 {action} 被拒绝 ({exc.error_code})')
        except Exception as exc:
            self.log.error(f'外设 {instance}: 动作 {action} 请求失败: {exc}')
        finally:
            # 动作收尾后短暂加速轮询并提前唤醒，让弹药等遥测尽快反映
            # 本次动作 (单发/连发结束后立即回读，不等下一秒)。
            self._boost_until = time.monotonic() + BOOST_SECONDS
            self._wake.set()
            self.action_finished.emit(instance, action)
            if client is not None:
                client.client.close()

    def _detach(self, name):
        # 一次性线程: 按 simDetachPayload 返回值区分已分离/未分离 (原实现
        # 仅打"命令已送达"); 无论成败都发 finished 让 panel 释放在途标记
        client = None
        try:
            client = self._connect()
            if client.simDetachPayload(VEHICLE, name):
                self.log.info(f'外设面板: {name} 已分离')
            else:
                self.log.warning(f'外设面板: {name} 未分离')
        except Exception as exc:
            self.log.error(f'外设面板: {name} 分离请求失败: {exc}')
        finally:
            self.finished.emit(name)
            if client is not None:
                client.client.close()

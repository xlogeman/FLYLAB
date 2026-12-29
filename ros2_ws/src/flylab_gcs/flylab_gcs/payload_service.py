"""外设面板后台 RPC 服务: 1s 轮询槽位状态 + 一次性分离线程, 均经 Qt 信号
投递回 GUI 线程 (payload_panel 只做展示)。"""
import threading
import time

from PyQt5.QtCore import QObject, pyqtSignal

# 独立安装 cosysairsim 时直接 import, 否则回退仓库内 PythonClient
try:
    import cosysairsim as airsim
except ImportError:
    import sys
    sys.path.insert(0, '/root/flylab/Cosys-AirSim/PythonClient')
    import cosysairsim as airsim

VEHICLE = 'PX4'          # 与 vehicle_control 同一目标机
POLL_INTERVAL = 1.0      # 轮询周期 (s)
RPC_TIMEOUT = 2.0        # 客户端短超时, 断连快速失败


class PayloadService(QObject):
    status = pyqtSignal(object)   # 槽位列表 (在线) / None (离线), panel 据此切换占位显示
    finished = pyqtSignal(str)    # 分离 RPC 收尾 (无论成败), panel 释放该槽位在途标记

    def __init__(self, log, host, port, parent):
        super().__init__(parent)
        self.log = log
        self.host, self.port = host, int(port)
        self._stopped = threading.Event()

    def start(self):
        threading.Thread(target=self._run, daemon=True).start()

    def detach(self, name):
        # 已停止后不再受理分离 (轮询线程已退, 分离结果也无 GUI 可投递)
        if not self._stopped.is_set():
            threading.Thread(target=self._detach, args=(name,), daemon=True).start()

    def stop(self):
        # 置位 Event 即通知轮询线程退出 (含等待中), 线程自身收尾关闭连接
        self._stopped.set()

    def _run(self):
        online = False   # 仅记录状态跳变时刻, 避免每秒重复打连接/断连日志
        while not self._stopped.is_set():
            client = None
            try:
                client = self._connect()
                while not self._stopped.is_set():
                    start = time.monotonic()
                    slots = client.simGetPayloadSlots(VEHICLE)
                    if self._stopped.is_set():   # 停止后不再发信号 (GUI 可能已销毁)
                        return
                    self.status.emit(slots)
                    if not online:
                        self.log.info(f'外设面板: 已连接 AirSim {self.host}:{self.port}')
                        online = True
                    # 剩余间隔用 Event.wait 睡眠, stop() 可即刻唤醒退出
                    self._stopped.wait(max(0, POLL_INTERVAL - (time.monotonic() - start)))
            except Exception as exc:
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

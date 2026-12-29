"""Independent polling and one-shot RPC sessions."""
import threading
import time

from PyQt5.QtCore import QObject, pyqtSignal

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
    status = pyqtSignal(object)
    finished = pyqtSignal(str)

    def __init__(self, log, host, port, parent):
        super().__init__(parent)
        self.log = log
        self.host, self.port = host, int(port)
        self._stopped = threading.Event()

    def start(self):
        threading.Thread(target=self._run, daemon=True).start()

    def detach(self, name):
        if not self._stopped.is_set():
            threading.Thread(target=self._detach, args=(name,), daemon=True).start()

    def stop(self):
        self._stopped.set()

    def _run(self):
        online = False
        while not self._stopped.is_set():
            client = None
            try:
                client = self._connect()
                while not self._stopped.is_set():
                    start = time.monotonic()
                    slots = client.simGetPayloadSlots(VEHICLE)
                    if self._stopped.is_set():
                        return
                    self.status.emit(slots)
                    if not online:
                        self.log.info(f'外设面板: 已连接 AirSim {self.host}:{self.port}')
                        online = True
                    self._stopped.wait(max(0, POLL_INTERVAL - (time.monotonic() - start)))
            except Exception as exc:
                self.status.emit(None)
                if online:
                    self.log.warning(f'外设面板: 状态查询失败: {exc}')
                    online = False
                self._stopped.wait(POLL_INTERVAL)
            finally:
                if client is not None:
                    client.client.close()

    def _connect(self):
        return airsim.MultirotorClient(ip=self.host, port=self.port, timeout_value=RPC_TIMEOUT)

    def _detach(self, name):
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

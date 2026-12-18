#!/usr/bin/env python3
"""云台专用 RPC 线程 —— 连接生命周期与循环节拍。

独立连接的 rationale (与拉图分离, 姿态跟随重下发不占抓取往返) 见
gimbal_controller 模块 docstring。本线程只管: 等抓取线程探针确认连通
后才建 RPC 连接、每拍驱动控制律 (driver.tick)、连接级异常退避 1s 重连;
云台/FOV/设备轮询的业务全在 driver (GimbalController) 与其 probe 里。

与视频抓取 (camera_grabber.Grabber) 的耦合面: 抓取线程经
driver.is_connected() (set_connected 镜像) 与 driver.camera_snapshot()
(源切换镜像) 同步状态, 本线程只读。
"""
import threading
import time

try:
    import cosysairsim as airsim
except ImportError:
    import sys
    sys.path.insert(0, '/root/flylab/Cosys-AirSim/PythonClient')
    import cosysairsim as airsim

# 云台线程循环节拍: 摇杆步进/回中动画的推进频率 (下发频率仍由
# GIMBAL_HOLD_HZ 节流; RPC 与拉图分离, 姿态跟随重下发不占抓取往返)
GIMBAL_LOOP_HZ = 50


class GimbalRpc(threading.Thread):
    """云台 RPC 后台线程 (独立 AirSim 连接, 驱动 GimbalController 控制律)。

    driver: GimbalController, 需提供
      is_connected()     -> bool (抓取线程探针结果镜像)
      camera_snapshot()  -> (相机名, 是否 AirSim 源)
      tick(client, cam)  -> 每拍控制律 (跟随/下发/FOV 对齐/设备轮询)
    """

    def __init__(self, log, host, port, driver):
        super().__init__(daemon=True, name='gimbal-rpc')
        self.log = log
        self.host, self.port = host, int(port)
        self._driver = driver
        self.running = True

    def stop(self):
        self.running = False

    def run(self):
        client = None
        while self.running:
            try:
                if not self._driver.is_connected():
                    # 抓取线程的探针确认连通后才建连接, 避免与探针重复
                    time.sleep(0.2)
                    continue
                cam, airsim_src = self._driver.camera_snapshot()
                if not airsim_src:
                    time.sleep(0.05)
                    continue
                if client is None:
                    client = airsim.VehicleClient(
                        ip=self.host, port=self.port, timeout_value=3.0)
                t_start = time.monotonic()
                self._driver.tick(client, cam)
                time.sleep(max(0.0, 1.0 / GIMBAL_LOOP_HZ
                               - (time.monotonic() - t_start)))
            except Exception as e:
                self.log(f'云台线程: 连接中断: {e}，1 秒后重连...')
                client = None
                time.sleep(1.0)

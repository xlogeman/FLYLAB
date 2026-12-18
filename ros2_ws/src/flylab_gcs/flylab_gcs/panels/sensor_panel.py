#!/usr/bin/env python3
"""传感链路生命周期 (MainWindow 的功能域 mixin)。

常驻传感层 (flylab_flight/sensors.launch.py) 随地面站自动拉起并后台常驻,
无手动启停入口 (无 UI 按钮, 关闭地面站时随进程组兜底回收):
- 进程异常退出 (UE 未就绪超过连接重试窗口等) 5s 后自动重启, 日志 30s 限频;
- 心跳监视 (sensor_monitor.py): 每路数据首次到达时记一条日志 (链路自检
  "通没通"看这里), 持续等待也只记一次;
- 飞行链路启动时自动确保传感层在运行 (见 flight_panel._on_flight_action)。
"""
import time


class SensorPanelMixin:
    """MainWindow 的传感链路功能域 (self.* 为主窗口属性)。"""

    def _start_sensor_layer(self):
        """拉起传感层 (已在运行则忽略); 清空心跳日志表等首次数据重新上报。"""
        if self.sensor_proc.is_running():
            return
        self.sensor_auto = True
        self._sensor_exit_t = None
        self._sensor_logged.clear()
        self._sensor_wait_logged.clear()
        # 输出接管进日志框 (连接重试/时钟基准锁定等自检信息上屏)
        self.sensor_proc.start(['ros2', 'launch', 'flylab_flight',
                                'sensors.launch.py'], capture_output=True)

    def _check_sensor_alive(self):
        """轮询 (主循环 33ms): 进程异常退出 5s 后自动重启 + 心跳日志上报。"""
        proc = self.sensor_proc
        if self.sensor_auto and proc.exited() is not None:
            if self._sensor_exit_t is None:
                self._sensor_exit_t = time.monotonic()
                now = time.monotonic()
                if now - self._sensor_restart_log_t >= 30.0:
                    self._sensor_restart_log_t = now
                    self.log.error(f'传感链路进程退出 (退出码 '
                                   f'{proc.proc.returncode}), 5s 后自动重启')
            elif time.monotonic() - self._sensor_exit_t >= 5.0:
                self._sensor_exit_t = None
                proc.clear()
                self._start_sensor_layer()
        self._report_sensor_heartbeat()

    def _report_sensor_heartbeat(self):
        """心跳日志: 每路数据首次到达/持续等待各记一条 (去重, 不刷屏)。"""
        running = self.sensor_proc.is_running()
        for name, age in self.sensor_mon.ages().items():
            if age is None:
                if running and name not in self._sensor_wait_logged:
                    # 每轮启动只记一次等待 (该路传感器被 launch 参数关闭时
                    # 永不收到数据, 不重复刷屏)
                    self._sensor_wait_logged.add(name)
                    self.log.info(f'传感链路: {name} 数据等待中 '
                                  '(UE 未上线或该路传感器被关闭?)')
            elif name not in self._sensor_logged:
                self._sensor_logged.add(name)
                self._sensor_wait_logged.discard(name)
                self.log.info(f'传感链路: {name} 数据已上线')

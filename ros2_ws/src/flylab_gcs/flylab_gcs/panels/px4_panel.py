#!/usr/bin/env python3
"""PX4 SITL 工具按钮面板 (MainWindow 的功能域 mixin)。

一键自动判型启停: 点击按钮按 AirSim 当前机型启动对应 airframe ——
机型来自云台热换装轮询采纳的 simGetVehicleConfig (见 gimbal_controller),
BP_X<数字> 按 x<数字> 后缀匹配注册表 (BP_X300 → none_fucker_coax_x300),
default / 未同步 / 未知机型回退 none_iris; 再点运行中即停。
机型注册表见 config.registry.PX4_MODELS。
样式常量 _TOOL_BTN_STYLE 定义在 main_window (ui_style.TOOL_BTN_STYLE)。
"""
import re

from PyQt5.QtWidgets import QToolButton

from .. import config


class Px4PanelMixin:
    """MainWindow 的 PX4 SITL 功能域 (self.* 为主窗口属性)。"""

    # ---------- PX4 SITL (工具栏按钮: 点击自动判型启停) ----------

    def _build_px4_button(self):
        """PX4 SITL 工具按钮: 点击自动判型启动 (AirSim 机型 → airframe),
        再点即停。机型由云台轮询维护, 无需人工下拉选择。"""
        self.px4_btn = QToolButton()
        self.px4_btn.setText('PX4 SITL')
        self.px4_btn.setStyleSheet(self._TOOL_BTN_STYLE)
        self.px4_btn.setToolTip(
            '点击自动判型启动: 按 AirSim 当前机型 (BP_X050/X100/X300 → '
            '对应 coax 机型; default/未同步/未知 → none_iris), 再点停止')
        self.px4_btn.clicked.connect(self._on_px4_clicked)
        return self.px4_btn

    def _detect_airframe(self, airsim_model=None):
        """AirSim 机型标识 → PX4 airframe (config.PX4_MODELS 注册表项)。
        BP_X<数字> 从 target 的 x<数字> 后缀匹配 (coax 机型命名统一为
        none_fucker_coax_x050/x100/x300); default / 未同步 (None, AirSim
        未连上或未采纳) / 无法匹配的未知机型均回退 none_iris。
        返回 (注册表项, 判型依据描述, 供日志)。"""
        if airsim_model is None:
            airsim_model = self.camera_tab.grabber.get_vehicle_model()
        fallback = next(m for m in config.PX4_MODELS
                        if m['target'] == 'none_iris')
        if not airsim_model:
            return fallback, '未同步到 AirSim 机型 (回退默认)'
        m = re.search(r'X(\d+)', airsim_model)
        if m:
            num = m.group(1)
            for model in config.PX4_MODELS:
                if model['target'].endswith(f'x{num}'):
                    return model, f'AirSim 机型 {airsim_model}'
        return fallback, f'未知机型 {airsim_model} (回退默认)'

    def _on_px4_clicked(self):
        """按钮点击: 运行中 → 停止; 未运行 → 自动判型启动。"""
        if self.px4.is_running():
            self._stop_px4()
            return
        model, basis = self._detect_airframe()
        self.px4_model = model
        self._start_px4()
        if self.px4.is_running():
            self.log.info(f'PX4 SITL 自动判型启动: {basis} → {model["name"]}')

    def _start_px4(self):
        """拉起 PX4 SITL (进程组回收/输出接管见 processes.ManagedProcess)。
        run-px4.sh 内部 make 已编译时秒级启动, 未编译则需等编译完成。"""
        if self.px4.is_running():
            return
        model = self.px4_model
        if model is None:
            return
        if not self.px4.start(['bash', config.PX4_SCRIPT, model['target']],
                              capture_output=True):
            self._reset_px4_btn()           # 启动失败 (脚本缺失等)
            return
        self.px4_btn.setText(f'PX4: {model["name"]}')
        self._set_btn_on(self.px4_btn, True)   # 机型运行中 → 按钮点亮

    def _stop_px4(self):
        """停止 PX4 SITL: SIGTERM 整个进程组 (make → px4 整棵树), 超时 SIGKILL。"""
        title = self.px4_model['name'] if self.px4_model else ''
        self.px4.stop()
        self._reset_px4_btn()
        if title:
            self.log.info(f'PX4 SITL 已停止: {title}')

    def _reset_px4_btn(self):
        """按钮复位为空闲态: 文案回 "PX4 SITL", 清除运行中机型 ——
        启动/停止/崩溃后按钮不再标记机型 (下次点击重新判型)。"""
        self.px4_model = None
        self.px4_btn.setText('PX4 SITL')
        self._set_btn_on(self.px4_btn, False)   # 停止/崩溃/失败 → 熄灭

    def _check_px4_alive(self):
        """轮询: PX4 进程异常退出 (崩溃/自爆) 则复位按钮, 用户可重新点起。"""
        rc = self.px4.exited()
        if rc is not None and self.px4_model is not None:
            self.log.error(f'PX4 SITL 进程退出 (退出码 {rc}), 请重新点击启动')
            self.px4.clear()
            self._reset_px4_btn()

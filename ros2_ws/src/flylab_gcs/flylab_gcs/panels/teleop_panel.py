#!/usr/bin/env python3
"""手动遥控面板 (MainWindow 的功能域 mixin) —— teleop_node 的界面侧。

offboard 接管之二 (与视觉反控互斥, 门控表在 takeover_panel.py):
工具栏 接管控制 → 手动遥控 勾选后 teleop_node 接管 offboard, 右栏双摇杆
(或游戏手柄) 出归一化 Twist, 节点换算机体系 FRD 速度 + 偏航角速率。

航向跟随外环也在本模块: 云台面板"跟随"开关开启后 25Hz P 律把云台偏航
误差折算成偏航角速率并入遥控量 (内环是 teleop_node/PX4 的偏航角速率
闭环); 游戏手柄经 GamepadReader 线程注入双摇杆 (set_external), 与鼠标
拖动走同一条 changed 信号下发链路, 统一出口 _teleop_publish 防覆盖。
菜单项 (逻辑 QAction + 显示项) 构造也在本模块 (_build_teleop_menu_item),
由接管控制按钮 (_build_takeover_button) 组装。
"""
import time

from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtWidgets import QActionGroup, QMenu
from PyQt5.QtWidgets import QGroupBox, QHBoxLayout, QLabel, QPushButton, \
    QSlider, QVBoxLayout

from .. import config
from ..config.vehicle_profiles import load_profile, profile_args, resolve_target
from ..gamepad import GamepadReader
from ..teleop_pad import VirtualJoystick
from .takeover_panel import make_action_pair


class TeleopPanelMixin:
    """MainWindow 的手动遥控功能域 (self.* 为主窗口属性)。"""

    # ---------- 接管控制菜单里的"手动遥控"项 ----------

    def _build_teleop_menu_item(self, menu):
        """接管控制菜单的手动遥控项 (逻辑 QAction + 菜单显示项),
        勾选/弹起联动启停流程 _on_teleop_toggle。"""
        logic, disp = make_action_pair(
            menu, '手动遥控',
            '启则御机, 摇杆控速, 复点则还权')
        logic.toggled.connect(self._on_teleop_toggle)
        return logic, disp

    # ---------- 右栏摇杆遥控板 ----------

    def _build_teleop_panel(self):
        """右栏摇杆遥控板: 只放双摇杆 (开关在工具栏 接管控制 菜单)。
        同时启动航向跟随外环定时器 (云台偏航误差 → 偏航角速率并入遥控量)。"""
        box = QGroupBox('手动遥控')
        box.setToolTip('自工具栏「接管控制」入「手动遥控」')
        lay = QVBoxLayout(box)
        lay.setContentsMargins(6, 4, 6, 6)
        # 双摇杆 (同真实遥控器): 左 = 升降/偏航, 右 = 平移 (力度=偏离圆心距离);
        # 各自右侧竖排限速滑杆 (样式同相机面板的视场/变焦: 标签+滑杆+读数)
        pads = QHBoxLayout()
        self._teleop_widgets = []

        def limit_slider_v(label, vmin, vmax, step, default, tip):
            """竖排限速滑杆: 拖动即按 [v_xy, v_z] 约定下发对应分量,
            上推 = 提速。返回 (滑杆, 竖排版式)。"""
            name = QLabel(label)
            name.setStyleSheet('font-size: 11px;')
            s = QSlider(Qt.Vertical)
            s.setRange(int(round(vmin * 10)), int(round(vmax * 10)))
            s.setSingleStep(int(round(step * 10)))
            s.setPageStep(int(round(step * 10)))
            s.setValue(int(round(default * 10)))
            s.setMinimumHeight(96)
            s.setToolTip(tip)
            val = QLabel(f'{default:.1f} m/s')
            val.setStyleSheet('font-size: 11px; color: #2d8a3e;')
            val.setAlignment(Qt.AlignHCenter)
            s.valueChanged.connect(lambda v: val.setText(f'{v / 10.0:.1f} m/s'))
            col = QVBoxLayout()
            col.setSpacing(2)
            col.addWidget(name, 0, Qt.AlignHCenter)
            col.addWidget(s, 1, Qt.AlignHCenter)
            col.addWidget(val, 0, Qt.AlignHCenter)
            return s, col

        def joy_group(title, cb, side_col=None):
            g = QGroupBox(title)
            row = QHBoxLayout(g)
            row.setContentsMargins(4, 2, 4, 4)
            joy = VirtualJoystick()
            joy.changed.connect(cb)
            row.addWidget(joy, alignment=Qt.AlignHCenter)
            self._teleop_widgets.append(joy)
            if side_col is not None:
                row.addLayout(side_col)   # 限速滑杆竖排于摇杆右侧
            return joy, g

        self._teleop_v_z_slider, z_col = limit_slider_v(
            '升降', config.TELEOP_V_Z_MIN, config.TELEOP_V_Z_MAX,
            config.TELEOP_V_STEP, config.TELEOP_V_Z_DEFAULT,
            '升降限速: 摇杆拉到底的最大升降速度')
        self._teleop_v_xy_slider, xy_col = limit_slider_v(
            '平移', config.TELEOP_V_XY_MIN, config.TELEOP_V_XY_MAX,
            config.TELEOP_V_STEP, config.TELEOP_V_XY_DEFAULT,
            '平移限速: 摇杆拉到底的最大平移速度')
        self._teleop_joy_l, g_l = joy_group(
            '高度 / 偏航',
            # 左摇杆: x 右拖=右转(右+, w 轴左转+ 取反), y 上拖=升
            lambda x, y: (self._teleop_axis('w', -x), self._teleop_axis('z', y)),
            side_col=z_col)
        self._teleop_joy_r, g_r = joy_group(
            '平移 (机头方向)',
            # 右摇杆: x 右拖=右移, y 上拖=前进
            lambda x, y: (self._teleop_axis('y', x), self._teleop_axis('x', y)),
            side_col=xy_col)
        pads.addWidget(g_l)
        pads.addWidget(g_r)
        lay.addLayout(pads)
        # 拖动即发布 (松手也发一次收尾); 值域钳制在节点侧再做一层。
        # 竖滑杆上推 = 提速
        for s in (self._teleop_v_xy_slider, self._teleop_v_z_slider):
            s.sliderMoved.connect(lambda _v: self._publish_v_limit())
            s.sliderReleased.connect(self._publish_v_limit)
        # 启动即发布当前滑杆值 (latched): 后启动的遥控节点一接入即生效,
        # 不必等用户拖动 —— 覆盖节点参数默认值, 界面所见即节点所用
        QTimer.singleShot(0, self._publish_v_limit)
        # 游戏手柄接管: 打开后手柄双摇杆驱动界面摇杆 (画面旋钮联动, 与鼠标
        # 拖动同一条下发链路), 可直观看操控力度; 与鼠标拖动互抢, 后动者生效
        gp_row = QHBoxLayout()
        self._gamepad_btn = QPushButton('手柄控制')
        self._gamepad_btn.setCheckable(True)
        self._gamepad_btn.setToolTip('以手柄之双杆驭屏上摇杆')
        self._gamepad_btn.setStyleSheet(
            'QPushButton:checked { background-color: #2d8a3e; color: white; }')
        self._gamepad_status = QLabel('未检测手柄')
        self._gamepad_status.setStyleSheet('color: #888; font-size: 11px;')
        gp_row.addWidget(self._gamepad_btn)
        gp_row.addWidget(self._gamepad_status, 1)
        # 安全模式: 勾选启用 CBF 安全滤波 —— 滤波器内嵌 offboard 执行层
        # (CbfOffboardClient), 遥控/视觉降落/追踪反控的全部速度指令统一过
        # 防碰撞偏转; 同时拉起障碍降采样节点 cbf_pc_selector
        self._safety_btn = QPushButton('安全模式')
        self._safety_btn.setCheckable(True)
        self._safety_btn.setToolTip('启则避障之滤御遥控/降/反控诸途; '
                                    '未得雷达之云则不得启, 控权尽还则自罢')
        self._safety_btn.setStyleSheet(
            'QPushButton:checked { background-color: #2d8a3e; color: white; }')
        self._safety_btn.toggled.connect(self._on_safety_toggle)
        # 开启检测定时器: 拉起点云链路后轮询首帧障碍点云 (见 _on_safety_toggle)
        self._safety_detect_timer = QTimer(self)
        self._safety_detect_timer.setInterval(250)
        self._safety_detect_timer.timeout.connect(self._safety_detect_tick)
        self._safety_detect_deadline = 0.0
        gp_row.addWidget(self._safety_btn)
        self._mode_btn = QPushButton('速度控制')
        self._mode_btn.setEnabled(False)
        self._mode_btn.setToolTip(
            '关闭安全模式，回中悬停后切换。姿态模式松杆不刹车、不定高。'
            'SO(3) 使用机型配置。滑杆仅用于速度模式。')
        self._profile_info = ''
        menu = QMenu(self._mode_btn)
        self._mode_btn.setMenu(menu)
        group = QActionGroup(menu)
        group.setExclusive(True)
        self._mode_actions = {}
        for key, label in [('velocity', '速度控制'), ('attitude', '姿态控制'),
                           ('so3', 'SO(3) 控制')]:
            action = menu.addAction(label)
            action.setCheckable(True)
            action.setData(key)
            group.addAction(action)
            self._mode_actions[key] = action
        self._mode_actions['velocity'].setChecked(True)
        group.triggered.connect(self._request_mode)
        gp_row.addWidget(self._mode_btn)
        self._stick_groups = (g_l, g_r)
        self._mode_pending = None
        self._mode_since = 0.0
        self._mode_feedback = ''
        self._safety_allowed = False
        # 启动即发布按钮初始状态 (latched, 默认关): 覆盖开关话题上可能残留
        # 的旧 latched 值 —— 面板所见即节点所用, 与限速滑杆启动同步同理
        QTimer.singleShot(0, lambda: self.node.publish_cbf_enable(
            self._safety_btn.isChecked()))
        lay.addLayout(gp_row)
        self._gamepad = GamepadReader()
        self._gamepad.stick.connect(self._on_gamepad_stick)
        self._gamepad.plugged.connect(self._on_gamepad_plugged)
        self._gamepad.failed.connect(self._on_gamepad_failed)
        self._gamepad_btn.toggled.connect(self._on_gamepad_toggle)
        for w in self._teleop_widgets:   # 默认置灰, 接管后解锁
            w.setEnabled(False)
        # 航向跟随外环 (云台面板"跟随"开关, 见 camera_widget): 25Hz P 律,
        # 指令并入 _teleop_publish 的 w 轴; _teleop_live 标记遥控接管中
        self._follow_cmd = 0.0
        self._teleop_live = False
        self._follow_timer = QTimer(self)
        self._follow_timer.timeout.connect(self._follow_tick)
        self._follow_timer.start(int(round(1000.0 / config.GIMBAL_FOLLOW_HZ)))
        return box

    def _request_mode(self, action):
        # 菜单选择只发送请求，勾选和按钮文字以节点反馈为准。
        current = self._mode_feedback.partition(':')[0] or 'velocity'
        self._mode_actions[current].setChecked(True)
        target = action.data()
        if target == current or not self._mode_btn.isEnabled():
            return
        commands = {'velocity': config.TELEOP_VELOCITY_CMD,
                    'attitude': config.TELEOP_ATTITUDE_CMD,
                    'so3': config.TELEOP_SO3_CMD}
        if target not in commands or self._safety_btn.isChecked():
            return
        self._mode_pending = target
        self._mode_since = time.monotonic()
        self._mode_btn.setEnabled(False)
        self._safety_btn.setEnabled(False)
        self.node.publish_cmd(commands[target])

    def _show_mode(self, mode):
        action = self._mode_actions[mode]
        action.setChecked(True)
        self._mode_btn.setText(action.text())
        attitude = mode == 'attitude'
        color = {'attitude': '#bd570c', 'so3': '#176ab5'}.get(mode)
        self._mode_btn.setStyleSheet(
            f'QPushButton {{ background-color: {color}; color: white; }}' if color else '')
        left, right = self._stick_groups
        left.setTitle('推力 / 偏航' if attitude else '高度 / 偏航')
        right.setTitle('俯仰 / 横滚' if attitude else '平移 (机头方向)')
        for slider in (self._teleop_v_z_slider, self._teleop_v_xy_slider):
            slider.setEnabled(mode == 'velocity')
        self._safety_btn.setEnabled(self._safety_allowed and mode == 'velocity')

    def _sync_mode(self):
        feedback, received = self.node.teleop_mode
        now = time.monotonic()
        if received < self._mode_since or now - received > 1.0:
            self._mode_btn.setEnabled(False)
            if now - self._mode_since > 1.0 and self._mode_pending != 'velocity':
                self.log.error('遥控模式反馈超时，已请求恢复速度控制')
                self.node.publish_cmd(config.TELEOP_VELOCITY_CMD)
                self._mode_pending = 'velocity'
            return
        mode = feedback.partition(':')[0]
        if mode not in self._mode_actions:
            self._mode_btn.setEnabled(False)
            return
        attitude = mode == 'attitude'
        if self._mode_pending is not None and self._mode_pending != mode:
            if now - self._mode_since < 0.5:
                return
            self.log.error('控制模式未切换，请检查摇杆和飞控状态')
        self._mode_pending = None
        if feedback != self._mode_feedback:
            self._mode_feedback = feedback
            self._show_mode(mode)
            reason = feedback.partition(':')[2]
            if reason:
                self.log.error(reason)
            elif mode == 'so3':
                self.log.info(f'SO(3) 已开启，回中制动定点。{self._profile_info}')
            elif attitude:
                self.log.info('姿态控制已开启，松杆不刹车、不定高')
            else:
                self.log.info('速度控制已开启')
        self._safety_btn.setEnabled(self._safety_allowed and mode == 'velocity')
        self._mode_btn.setEnabled(not self._safety_btn.isChecked())

    def _follow_tick(self):
        """航向跟随外环 (GIMBAL_FOLLOW_HZ, 界面定时器): 误差 = 反卷后的
        云台偏航 (视线世界方位 − 航向, 右+), 死区外按 P 律折算偏航角速率,
        归一化后并入遥控量 angular.z (符号取反: teleop 左转+)。内环是
        teleop_node/PX4 的偏航角速率闭环。未接管遥控 / 数据过期发零
        (跟随开关本身只在接管中可开, 这里兜底复位残留指令)。
        用户打偏航杆转机头: 持续上报活动标记 (云台线程锚点随实测航向
        平移, 相机偏航临时刚性), 外环同时让位 —— 锚点平移滞后测量一拍,
        不让位会在快转时有小幅反向指令互搏。"""
        user_yaw = (self._teleop_live and abs(self._teleop_axes.get('w', 0.0))
                    > config.GIMBAL_FOLLOW_USER_YAW_DEADBAND)
        self.camera_tab.grabber.note_user_yaw(user_yaw)
        cmd = 0.0
        if self._teleop_live and not user_yaw:
            err = self.camera_tab.grabber.get_follow_error()
            if err is not None and abs(err) > config.GIMBAL_FOLLOW_DEADBAND_DEG:
                rate = min(abs(err) * config.GIMBAL_FOLLOW_KP,
                           config.GIMBAL_FOLLOW_YAW_RATE_DEG_S)
                cmd = -(rate / config.GIMBAL_FOLLOW_YAW_RATE_DEG_S) \
                    * (1.0 if err > 0 else -1.0)
        if self._teleop_live:
            self._sync_mode()
        # 定期重发，区分长按和地面站断连。
        if self._teleop_live or cmd != self._follow_cmd:
            self._follow_cmd = cmd
            self._teleop_publish()

    def _teleop_axis(self, key, val):
        """更新单轴归一化量并立即下发 (摇杆拖动中实时跟手)。"""
        if not self.teleop_act.isChecked():
            return
        self._teleop_axes[key] = val
        self._teleop_publish()

    def _teleop_publish(self):
        """合并下发遥控量: 双摇杆四轴 + 航向跟随偏航指令 (取和夹紧),
        统一出口防止两个输入源互相覆盖。"""
        a, f = self._teleop_axes, self._follow_cmd
        w = max(-1.0, min(1.0, a['w'] + f))
        self.node.publish_teleop_twist(a['x'], a['y'], a['z'], w)

    def _publish_v_limit(self):
        """按滑杆当前值下发速度上限 ([v_xy, v_z], m/s, latched)。"""
        self.node.publish_teleop_v_limit(
            self._teleop_v_xy_slider.value() / 10.0,
            self._teleop_v_z_slider.value() / 10.0)

    def _teleop_clear_axes(self):
        """界面侧全部回中 (交还/复位时调用), 防止残留遥控量。
        摇杆 reset 会经 changed 信号回写各轴, 最后统一发零。"""
        self._follow_cmd = 0.0
        self._teleop_joy_l.reset()
        self._teleop_joy_r.reset()
        for key in self._teleop_axes:
            self._teleop_axes[key] = 0.0
        self.node.publish_teleop_twist(0.0, 0.0, 0.0, 0.0)

    # ---------- 安全模式 (CBF 滤波开关) ----------

    def _on_safety_toggle(self, on):
        """安全模式开关: 开启先拉起雷达+降采样链路并确认收到障碍点云, 收到
        才下发 cbf_enable=True; 超时未收到即判定无激光雷达, 自动弹起不开。
        滤波器本体已内嵌 teleop_node (composite_cbf/cbf_filter), 这里只负责:
        发布 latched 开关 (/flylab/cbf_enable) + 拉起/回收 cbf_pc_selector。"""
        if not on:
            self._safety_detect_timer.stop()
            self.log.info('安全模式: 关闭 (指令直通)')
            QTimer.singleShot(500, self.safety_proc.stop)   # 留订阅方收尾
            return
        if self.safety_proc.exited() is not None:
            self.safety_proc.clear()
        self.safety_proc.start(list(config.CBF_PC_SELECTOR_CMD),
                               capture_output=True)
        self._safety_detect_deadline = \
            time.monotonic() + config.CBF_PC_DETECT_TIMEOUT
        self._safety_detect_timer.start()
        self.log.info('安全模式: 等待激光雷达点云 ...')

    def _safety_detect_tick(self):
        """安全模式开启检测轮询: 收到新鲜障碍点云才下发 cbf_enable=True;
        超时未收到 / 链路进程提前退出则判定无激光雷达, 弹起按钮不开。"""
        rc = self.safety_proc.exited()
        if rc is not None:
            self._finish_safety_detect(False)
            self.log.error(f'安全模式: 未开启 (雷达链路进程退出, 退出码 {rc})')
            return
        age = self.node.get_cbf_pc_age()
        if age is not None and age <= 2.0:
            self._finish_safety_detect(True)
            # 确认可开启后才收敛限速 (升限速常忘回调, CBF 机动包线按
            # 10m/s 内标定, 限速越低修正越保守): 滑杆联动 + 立即下发,
            # 检测失败则界面保持原值
            self._teleop_v_xy_slider.setValue(
                int(round(config.TELEOP_V_XY_SAFE * 10)))
            self._publish_v_limit()
            self.node.publish_cbf_enable(True)
            self.log.info(f'安全模式: 开启 (平移限速已自动设为 '
                          f'{config.TELEOP_V_XY_SAFE:.1f} m/s, '
                          'CBF 防碰撞偏转生效, 障碍数据不可用时自动直通)')
            return
        if time.monotonic() >= self._safety_detect_deadline:
            self._finish_safety_detect(False)
            self.log.error('安全模式: 未开启 (未收到激光雷达点云, '
                           '检查 UE 端 Lidar1 与 AirSim RPC)')

    def _finish_safety_detect(self, ok):
        """收尾检测定时器; 失败时静默弹起按钮 (不走 toggled 链路, 此时
        cbf_enable 尚未下发过 True, 无需再发 False) 并回收点云链路。"""
        self._safety_detect_timer.stop()
        if not ok:
            self._safety_btn.blockSignals(True)
            self._safety_btn.setChecked(False)
            self._safety_btn.blockSignals(False)
            QTimer.singleShot(500, self.safety_proc.stop)

    def _update_safety_gate(self, control_active):
        """安全模式按钮门控与联动取消 (主窗口门控轮询调用): 仅任一 offboard
        控制功能 (手动遥控/视觉反控/目标追踪反控/航线飞行) 运行中可开,
        空闲置灰; 控制全部结束时自动弹起取消 (setChecked(False) 触发
        _on_safety_toggle(False) → 发布 cbf_enable=False + 回收
        cbf_pc_selector), 防止滤波开关脱离控制上下文残留生效。"""
        self._safety_allowed = control_active
        self._safety_btn.setEnabled(control_active and self._mode_actions['velocity'].isChecked()
                                    and self._mode_pending is None)
        if not control_active and self._safety_btn.isChecked():
            self._safety_btn.setChecked(False)

    # ---------- 游戏手柄输入 (gamepad.py 线程 → 双摇杆联动) ----------

    @staticmethod
    def _gamepad_status_style(color):
        return f'color: {color}; font-size: 11px;'

    def _on_gamepad_toggle(self, on):
        """手柄开关: 控制读取线程生命周期 (连接检测随之启停)。"""
        if on:
            self._gamepad.start()
        else:
            self._gamepad.stop()
            self._gamepad_status.setText('未检测手柄')
            self._gamepad_status.setStyleSheet(
                self._gamepad_status_style('#888'))

    def _on_gamepad_stick(self, lx, ly, rx, ry):
        """手柄量 → 双摇杆 set_external: 画面旋钮联动 + 走 changed 信号
        同一条下发链路 (与鼠标拖动一致)。仅遥控接管中 (engaged) 生效。"""
        if not self._teleop_live:
            return
        self._teleop_joy_l.set_external(lx, ly)
        self._teleop_joy_r.set_external(rx, ry)

    def _on_gamepad_plugged(self, ok, name):
        """连接状态 → 面板标签 (绿=已连, 灰=未连)。"""
        if ok:
            self._gamepad_status.setText(f'已连接: {name}' if name else '已连接')
            self._gamepad_status.setStyleSheet(
                self._gamepad_status_style('#2d8a3e'))
        else:
            self._gamepad_status.setText('未检测手柄 (usbipd 直通?)')
            self._gamepad_status.setStyleSheet(
                self._gamepad_status_style('#888'))

    def _on_gamepad_failed(self, msg):
        """线程初始化失败: 只报一次 (线程已退出), 开关弹起防假开。"""
        self.log.error(msg)
        if self._gamepad_btn.isChecked():
            self._gamepad_btn.setChecked(False)   # 触发 toggle(False) → stop

    # ---------- 接管启停与状态联动 ----------

    def _teleop_profile_args(self):
        model = self.camera_tab.grabber.get_vehicle_model()
        try:
            target = resolve_target(self._px4_target(), model)
            p = load_profile(target)
        except (ValueError, OSError, OverflowError) as exc:
            self._profile_info = ''
            self.log.error(f'机型配置异常，仅开放速度控制。{exc}')
            args = ['-p', 'vehicle_profile:=velocity_only']
        else:
            self._profile_info = (
                f"{target} 悬停推力 {p['hover_thrust']}，姿态推力幅度 ±{p['thrust_span']}，"
                f"倾角 {p['tilt_deg']}°，水平/升降 {p['so3_v_xy']}/{p['so3_v_z']} m/s，"
                f"加速度 {p['so3_accel']} m/s²，水平/垂直 Kp {p['so3_kp_xy']}/{p['so3_kp_z']}，"
                f"Kv {p['so3_kv_xy']}/{p['so3_kv_z']}")
            self.log.info('遥控机型配置 ' + self._profile_info)
            args = profile_args(p)
        for key in ('attitude', 'so3'):
            self._mode_actions[key].setEnabled(bool(self._profile_info))
        return args

    def _on_teleop_toggle(self):
        if self.teleop_act.isChecked():
            # 遥控接管优先 (防炸机出口): 先取消反控, 节点交还 offboard
            # 后遥控再接管
            if self.landing_act.isChecked():
                self.landing_act.setChecked(False)
            if self.gimbal_act.isChecked():
                self._cancel_track_takeover()   # 目标追踪反控交还 offboard
            # 避障链路跟踪器同样走 offboard, 与遥控互斥, 先整链路退出
            # (并行运行的建图/定位链路不写 offboard, 不受影响)
            planners = [s['link']['name'] for s in self._flight_runs.values()
                        if s['link'].get('need_link')]
            for n in planners:
                self._stop_flight(n)
            if planners:
                self.log.info('手动遥控接管, 已自动退出避障链路')
            # 链路参数跟随工具栏所选链路 (mavros / uxrce)
            link = self._selected_link() or 'mavros'
            cmd = [*config.TELEOP_CMD, '-p', f'link:={link}', *self._teleop_profile_args()]
            self.teleop_proc.start(cmd, capture_output=True)
            # 等节点完成 DDS 发现 + 收到飞控状态后再发接管指令 (重发多次, 节点幂等)
            QTimer.singleShot(1000, lambda: self._send_teleop_start(6))
        else:
            self.node.publish_cmd(config.TELEOP_STOP_CMD)
            self._teleop_clear_axes()
            self._set_teleop_controls_enabled(False)
            self.takeover_btn.setText('接管控制: 交还中 ...')
            QTimer.singleShot(1500, self.teleop_proc.stop)   # 留时间走完交还流程

    def _send_teleop_start(self, retries_left):
        if not self.teleop_act.isChecked():
            return
        rc = self.teleop_proc.exited()
        if rc is not None:
            self.log.error(f'遥控节点进程启动失败 (退出码 {rc}), '
                           f'检查编译: colcon build --packages-select flylab_vision')
            self.teleop_proc.clear()
            self._teleop_reset()
            return
        self.node.publish_cmd(config.TELEOP_START_CMD)
        if retries_left > 0:
            QTimer.singleShot(500, lambda: self._send_teleop_start(retries_left - 1))

    def _check_teleop_status(self):
        """遥控节点状态事件: engaged=接管成功 (解锁摇杆), idle/failed/error=
        已结束 (菜单项弹起 + 回收进程)。状态带序号, 只处理新事件。"""
        status, seq = self.node.get_teleop_status()
        if seq == self._last_teleop_seq:
            return
        self._last_teleop_seq = seq
        if not status:
            return
        if status == 'engaged':
            self.takeover_btn.setText('接管控制: 遥控中')
            self._set_teleop_controls_enabled(True)
        elif status == 'engaging':
            self.takeover_btn.setText('接管控制: 接管中 ...')
        elif status == 'releasing':
            self.takeover_btn.setText('接管控制: 交还中 ...')
        else:   # idle / failed / error:*
            if status.startswith('error:') or status == 'failed':
                self.log.error(f'手动遥控: {status}')
            self.teleop_proc.stop()
            self.teleop_proc.clear()
            self._teleop_reset()

    def _teleop_reset(self):
        """菜单项/摇杆复位为空闲态 (异常或流程结束调用)。"""
        self._teleop_clear_axes()
        self._set_teleop_controls_enabled(False)
        self.teleop_act.setChecked(False)
        # 目标追踪反控中开遥控抢回时, 遥控复位不能覆盖反控按钮文字
        self.takeover_btn.setText(
            '接管控制: 目标追踪' if self.gimbal_act.isChecked()
            else '接管控制')

    def _set_teleop_controls_enabled(self, enabled):
        for w in self._teleop_widgets:
            w.setEnabled(enabled)
        self._mode_pending = None
        self._mode_since = time.monotonic()
        self._mode_feedback = ''
        self._mode_btn.setEnabled(False)
        self._show_mode('velocity')
        self._teleop_live = enabled   # 跟随外环只在接管成功 (engaged) 后工作
        if not enabled:
            # 交还/复位只退 UI 来源的跟随; 算法来源 (反控请求) 不受
            # 遥控生命周期影响, 由算法自己退或 gimbal_cmd 心跳超时退
            self.camera_tab.grabber.clear_ui_follow()

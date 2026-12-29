#!/usr/bin/env python3
"""输入源视图控件 —— 三类输入源统一到一个工具按钮：

  - UE 相机: AirSim RPC (left_cam / front_cam / depth_cam ...)
  - 本机摄像头: local:/dev/videoX
  - 视频文件: 菜单选"打开视频文件..."弹出文件对话框 (mp4 等, 循环播放)

源选择是 QToolButton (弹出菜单), 由主窗口放进顶部 QToolBar:
地面站把它当工具栏第一项, 独立调试窗口仍在画面上方横排。
后续新工具按钮直接往 QToolBar 右侧加即可。

布局两种模式：
默认上下排列 (camera_view 独立窗口用)
side_panel=True 左右排列: 画面在左, 云台/状态在右, 外部可用
add_side_widget() 往右栏插工具按钮 (ground_station 用)

云台面板: AirSim 相机源可用, 摇杆连续转动视角 (偏转量=角速度) + 回中,
经 simSetCameraPose 实现, 仅影响画面不影响飞机姿态。
数字变焦是显示层中心裁切, 本机摄像头/视频文件源也可用 (滚轮/双击/滑杆)。

职责分层 (本控件 = 画面/云台/刷新编排):
  source_manager.py  源管理: 源清单/后台扫描/自动选源/菜单/文件对话框
  playback_bar.py    播放控制条: 文件源 播放/进度/倍速/时长
"""
from PyQt5.QtCore import Qt, QTimer, pyqtSignal
from PyQt5.QtWidgets import (QFrame, QGridLayout, QGroupBox, QHBoxLayout,
                           QLabel, QPushButton, QScrollArea, QSlider,
                           QVBoxLayout, QWidget)

from . import config
from .camera_grabber import (FILE_PREFIX, IMAGE_PREFIX, LOCAL_PREFIX,
                           Grabber)
from .camera_sources import colorize_depth
from .control_styles import CONTROL_BUTTON, bold_panel_title
from .playback_bar import PlaybackBar
from .source_manager import SourceManager
from .teleop_pad import VirtualJoystick
from .video_label import VideoLabel


class CameraViewWidget(QWidget):
    # 连接纪元 (0->1) 会话重置: 全体拉图 worker 断过再连上 (切机型/UE
    # 重启) 触发, main_window 据此清空旧飞机残留的界面状态
    session_reset = pyqtSignal()
    # 机型变更 (旧机型, 新机型): 云台热换装轮询察觉 model 变化后采纳
    # 新配置时触发 (见 gimbal_controller.model_change_hook), main_window
    # 据此自动断开 PX4 SITL 与通信链路
    model_change = pyqtSignal(str, str)

    def __init__(self, log, host, port, side_panel=False, parent=None):
        super().__init__(parent)
        self.log = log
        self.grabber = Grabber(log, host, port)
        # 会话重置钩子先挂再启动 (emit 跨线程投递, 主窗口 connect 后才消费)
        self.grabber.session_hook = self.session_reset.emit
        # 机型变更钩子同上 (云台线程 emit, 跨线程投递到 GUI 线程)
        self.grabber.gimbal.model_change_hook = self.model_change.emit
        self.grabber.start()
        # 无源提示状态: 自动选源无任何可用源时画面提示 "没有视频源",
        # 帧到来即清除 (_refresh)
        self._no_source = False

        # 视频源管理 (源按钮/扫描/自动选源/菜单/文件对话框, 见
        # source_manager): 切源回调先清屏再换抓取源, 无源时画面提示
        self.src_mgr = SourceManager(self.grabber, self._switch_source,
                                     log, parent=self)
        self.src_mgr.no_source.connect(self._on_no_source)
        self.src_btn = self.src_mgr.button   # 主窗口放工具栏用 (别名)

        self.video = VideoLabel()
        # 数字变焦: 滚轮放大缩小 / 双击复位 / 变焦后拖动平移 (裁切在
        # 抓取层做, 见 grabber)
        self.video.zoom_step.connect(self._on_zoom_step)
        self.video.zoom_reset.connect(
            lambda: self.grabber.set_zoom(1.0))
        self.video.pan_moved.connect(self.grabber.set_pan_delta)
        self.status = QLabel('未连接')
        self.status.setStyleSheet('color: #666; padding: 2px;')
        self.status.setWordWrap(True)

        # 视频文件播放控制条 (见 playback_bar): 横排在画面下方。
        # 非文件源自动置灰。
        self.playback = PlaybackBar(self.grabber)
        self._build_gimbal(in_group=side_panel)

        if side_panel:                       # 左画面+控制条 / 右栏 (地面站)
            # 源选择按钮由主窗口放进顶部工具栏, 这里只排画面/右栏
            outer = QHBoxLayout(self)
            left = QVBoxLayout()
            self._left_layout = left   # 供 add_bottom_widget 往画面下方插控件
            left.addWidget(self.video, stretch=1)
            left.addWidget(self.playback)
            # 宽度比例 7:3: 左画面 (含日志框) 占大头, 右功能区窄栏
            outer.addLayout(left, stretch=7)
            line = QFrame()                  # 画面区与功能区之间的竖分隔线
            line.setFrameShape(QFrame.VLine)
            line.setFrameShadow(QFrame.Sunken)
            outer.addWidget(line)
            # 右栏套 QScrollArea: 窗口拉小时出滚动条, 避免组件互相挤压
            body = QWidget()
            panel = QVBoxLayout(body)
            panel.setContentsMargins(0, 0, 0, 0)
            scroll = QScrollArea()
            scroll.setWidgetResizable(True)   # body 随视口伸缩, 宽时组件撑满
            scroll.setFrameShape(QFrame.NoFrame)
            scroll.setVerticalScrollBarPolicy(Qt.ScrollBarAsNeeded)
            scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAsNeeded)
            scroll.setWidget(body)
            outer.addWidget(scroll, stretch=3)
            # 云台分组框不直接入栏: 主窗口单独往右栏插入
            gimbal_box = QGroupBox('云台')
            bold_panel_title(gimbal_box)
            gim_lay = QVBoxLayout(gimbal_box)
            gim_lay.setContentsMargins(6, 4, 6, 6)
            gim_lay.addWidget(self.gimbal)
            self.gimbal_box = gimbal_box
            self._panel = panel
            self._panel_stretch_index = panel.count()
            panel.addStretch(1)
            panel.addWidget(self.status)
        else:                                # 上下排列 (独立调试窗口)
            layout = QVBoxLayout(self)
            row = QHBoxLayout()
            row.addWidget(QLabel('输入源:'))
            row.addWidget(self.src_btn)
            row.addStretch(1)
            layout.addLayout(row)
            layout.addWidget(self.video)
            layout.addWidget(self.playback)
            layout.addWidget(self.gimbal)
            layout.addWidget(self.status)

        self.timer = QTimer(self)
        self.timer.timeout.connect(self._refresh)
        self.timer.start(33)

    def add_side_widget(self, w):
        """往右侧栏插一个控件 (位于弹性空白之前)。仅 side_panel 模式有效。"""
        if hasattr(self, '_panel'):
            self._panel.insertWidget(self._panel_stretch_index, w)
            self._panel_stretch_index += 1

    def add_bottom_widget(self, w):
        """往画面下方插一个控件 (与画面同宽)。仅 side_panel 模式有效。"""
        if hasattr(self, '_left_layout'):
            self._left_layout.addWidget(w)

    def _build_gimbal(self, in_group=False):
        """云台控制面板: 摇杆连续转动 (偏转量=角速度) + 回中 + 角度读数
        (限位卡住标红)。云台本体/视场仅 AirSim 相机源可用; 数字变焦为
        显示层裁切与源无关。in_group=True 时不再重复标题。"""
        self._gimbal_locked = False   # 视觉反控进行中锁定云台 (见 set_gimbal_locked)
        self._angle_red = {'yaw': False, 'pitch': False}   # 各轴读数标红缓存

        self._joy = VirtualJoystick()
        self._joy.setToolTip(
            '曳之则台转, 愈离中愈疾, 弛手乃止')
        self._joy.changed.connect(self._on_gimbal_joy)

        btn_center = QPushButton('回中')
        btn_center.setFixedWidth(40)
        btn_center.setStyleSheet(CONTROL_BUTTON)
        btn_center.setToolTip('使台归中, 曳杆可止之')
        btn_center.clicked.connect(self.grabber.gimbal_reset)
        self._btn_center = btn_center

        btn_stab = QPushButton('稳定')
        btn_stab.setFixedWidth(40)
        btn_stab.setCheckable(True)
        btn_stab.setChecked(self.grabber.get_gimbal_stab())
        btn_stab.setStyleSheet(CONTROL_BUTTON)
        btn_stab.setToolTip(
            '启则俯仰横滚不随机身而动, 偏航随其首; 阙则刚附机身')
        btn_stab.toggled.connect(self.grabber.set_gimbal_stab)
        self._btn_stab = btn_stab

        btn_follow = QPushButton('跟随')
        btn_follow.setFixedWidth(40)
        btn_follow.setCheckable(True)
        btn_follow.setEnabled(False)   # 可用性由接管控制门控刷新 (遥控接管中=强制开+锁定/云台跟随中=可点开关)
        btn_follow.setStyleSheet(CONTROL_BUTTON)
        btn_follow.setToolTip(
            '遥控则恒启而锁之, 追踪反控则听君启闭')
        btn_follow.toggled.connect(self._on_follow_toggle)
        self.btn_follow = btn_follow
        self._follow_avail = False
        self._follow_applied = None   # 最近一次落地按钮状态时的语义模式 (模式切换后强制重落地)
        # 跟随按钮语义模式: 'teleop'=手动遥控 (走抓取器反卷+遥控 offboard
        # 通道) / 'track'=目标追踪反控 (开关经 track_follow_cb 下发追踪节点)
        self._follow_mode = 'teleop'
        self._track_follow_cb = None   # node.publish_track_follow (界面注入)

        self.gimbal = QWidget()
        g = QGridLayout(self.gimbal)
        g.setContentsMargins(0, 0, 0, 0)
        title = QLabel('云台:')
        # 航向/俯仰读数独立成标签: 各轴被限位卡住时只红自己的读数
        self._gimbal_labels = {}
        for axis, name in (('yaw', '航向'), ('pitch', '俯仰')):
            lab = QLabel(f'{name} +0°')
            lab.setStyleSheet('color: #444; font-family: monospace;')
            lab.setToolTip(
                f'{name}: 触界则赤')
            self._gimbal_labels[axis] = lab
        # 云台本体 (摇杆/按钮/读数) 独立成子面板: AirSim 门控只置灰它和
        # 视场, 变焦与源无关 (见 _apply_gimbal_enabled)
        core = QWidget()
        cg = QGridLayout(core)
        cg.setContentsMargins(0, 0, 0, 0)
        if not in_group:
            g.addWidget(title, 0, 0, 1, 3)
        cg.addWidget(self._joy, 0, 0, alignment=Qt.AlignHCenter)
        side = QVBoxLayout()
        side.addWidget(btn_center)
        side.addWidget(btn_stab)
        side.addWidget(btn_follow)
        side.addStretch(1)
        cg.addLayout(side, 0, 1)
        angles = QHBoxLayout()
        angles.setSpacing(10)
        angles.addWidget(self._gimbal_labels['yaw'])
        angles.addWidget(self._gimbal_labels['pitch'])
        angles.addStretch(1)
        cg.addLayout(angles, 1, 0, 1, 2)
        g.addWidget(core, 1, 0, 2, 1)

        # 视场角滑杆 (竖排): 经 simSetCameraFov 实时调整 UE 相机 FOV,
        # 本机/文件源随云台整体置灰。上=广角, 下=拉近
        fov_col = QVBoxLayout()
        fov_col.setSpacing(2)
        fov_title = QLabel('视场')
        fov_title.setAlignment(Qt.AlignHCenter)
        self.fov_slider = QSlider(Qt.Vertical)
        self.fov_slider.setRange(int(config.GIMBAL_FOV_MIN_DEG),
                                 int(config.GIMBAL_FOV_MAX_DEG))
        self.fov_slider.setValue(int(config.GIMBAL_FOV_DEFAULT_DEG))
        self.fov_slider.setMinimumHeight(96)
        self.fov_slider.setToolTip('视场之广, 引之即变')
        self.fov_slider.valueChanged.connect(self._on_fov_slider)
        self.fov_value = QLabel()
        self.fov_value.setStyleSheet('color: #444; font-family: monospace;')
        self.fov_value.setAlignment(Qt.AlignHCenter)
        fov_col.addWidget(fov_title)
        # 滑杆宽度固定, 布局默认靠左放 —— 显式居中, 与上下文字同轴线
        fov_col.addWidget(self.fov_slider, stretch=1, alignment=Qt.AlignHCenter)
        fov_col.addWidget(self.fov_value)
        self._fov_widget = QWidget()   # 独立子面板: 随云台本体一起门控
        fw = QHBoxLayout(self._fov_widget)
        fw.setContentsMargins(0, 0, 0, 0)
        fw.addLayout(fov_col)
        g.addWidget(self._fov_widget, 1, 1, 2, 1)   # 云台本体右侧同高

        # 数字变焦滑杆 (视场滑杆右侧): 显示层中心裁切, 与 FOV 相互独立,
        # 且与源无关 —— 本机摄像头/视频文件同样可拖动;
        # 滑杆整数值 = 倍数×100 (分辨率 0.01)
        zoom_col = QVBoxLayout()
        zoom_col.setSpacing(2)
        zoom_title = QLabel('变焦')
        zoom_title.setAlignment(Qt.AlignHCenter)
        self.zoom_slider = QSlider(Qt.Vertical)
        self.zoom_slider.setRange(int(config.DISPLAY_ZOOM_MIN * 100),
                                  int(config.DISPLAY_ZOOM_MAX * 100))
        self.zoom_slider.setValue(int(config.DISPLAY_ZOOM_MIN * 100))
        self.zoom_slider.setMinimumHeight(96)
        self.zoom_slider.setToolTip('焦可放, 剪影而大; 滚轮双击可复, 曳画可移')
        self.zoom_slider.valueChanged.connect(self._on_zoom_slider)
        self.zoom_value = QLabel()
        self.zoom_value.setStyleSheet('color: #444; font-family: monospace;')
        self.zoom_value.setAlignment(Qt.AlignHCenter)
        zoom_col.addWidget(zoom_title)
        zoom_col.addWidget(self.zoom_slider, stretch=1, alignment=Qt.AlignHCenter)
        zoom_col.addWidget(self.zoom_value)
        self._zoom_widget = QWidget()  # 独立子面板: 不随 AirSim 门控, 仅反控锁定时禁用
        zw = QHBoxLayout(self._zoom_widget)
        zw.setContentsMargins(0, 0, 0, 0)
        zw.addLayout(zoom_col)
        g.addWidget(self._zoom_widget, 1, 2, 2, 1)   # 视场滑杆右侧同高
        self._zoom_sync_label(self.zoom_slider.value() / 100.0)

    def _on_gimbal_joy(self, x, y):
        """云台摇杆偏转 → 角速度 (x=偏航右+, y=俯仰上+), 回中即停。
        航向跟随中偏航分量由抓取线程改写世界方位锚点带动机头。"""
        rate = config.GIMBAL_JOY_RATE_DEG_S
        self.grabber.gimbal_set_rate(x * rate, y * rate)

    def _on_follow_toggle(self, on):
        """跟随开关 → 按当前模式分发: teleop 走抓取线程 (方位锚点快照/
        冻结由其处理); track 经 track_follow_cb 下发追踪节点 (offboard
        单写者 —— 反控中偏航指令由算法注入, 开关只门控其机头跟随)。"""
        if self._follow_mode == 'track':
            if self._track_follow_cb is not None:
                self._track_follow_cb(bool(on))
            return
        self.grabber.set_follow(on)

    def set_follow_available(self, ok):
        """跟随按钮可用性 (接管控制 33ms 轮询门控): 手动遥控接管中, 或
        目标追踪反控中 (开关机头跟随)。不随云台面板锁定置灰, 可用性
        完全由本标志决定。
        - 手动遥控 (teleop) 可用: 跟随默认开启且锁定不可点 —— 航向跟随
          是遥控跟拍的固有行为, 不留开关; 退出接管自动关闭 (勾选弹起经
          toggled 走 grabber.set_follow(False))
        - 目标追踪反控 (track) 可用: 保持可点, 用户可开关机头跟随"""
        if ok == self._follow_avail and self._follow_applied == self._follow_mode:
            return
        self._follow_avail = ok
        self._follow_applied = self._follow_mode
        if ok and self._follow_mode == 'teleop':
            if not self.btn_follow.isChecked():
                self.btn_follow.setChecked(True)   # toggled → grabber.set_follow(True)
            self.btn_follow.setEnabled(False)
        elif ok:
            self.btn_follow.setEnabled(True)
        else:
            if self._follow_mode == 'track':
                # 反控中可用性丢失 (AirSim 重连/云台缺失): 只禁用不弹回 ——
                # 此时弹回会经 toggled 下发 latched False, 之后可用性恢复
                # 无人补发, 机头跟随再也起不来 ("跟随有时不启动"根因);
                # 勾选状态保留, 恢复后按钮直接可点
                self.btn_follow.setEnabled(False)
            else:
                if self.btn_follow.isChecked():
                    self.btn_follow.setChecked(False)  # 退出接管自动关闭 (toggled 分发)
                self.btn_follow.setEnabled(False)

    def set_track_follow_cb(self, cb):
        """注入反控机头跟随开关的发布通道 (node.publish_track_follow)。"""
        self._track_follow_cb = cb

    def set_follow_mode(self, mode):
        """切换跟随按钮语义 ('teleop'|'track', 接管控制门控调用):
        进入 track 时按钮勾选复位为开 (机头跟随默认开, 与节点默认一致),
        并立即下发 True 兜底 —— 节点的开关跨反控会话保持, 上次关掉后
        重新反控须复位同步; 切换后立即按新语义重落地可用性 (teleop=
        默认开+锁定, track=可点), 不等下一轮 33ms 轮询。"""
        if mode == self._follow_mode:
            # 快速重开 (停止→再点 < 一个轮询周期) 时模式来不及切回 teleop:
            # 按钮为开则补发 True 兜底, 保证 latched 开关与按钮一致 (节点侧幂等)
            if mode == 'track' and self.btn_follow.isChecked() \
                    and self._track_follow_cb is not None:
                self._track_follow_cb(True)
            return
        self._follow_mode = mode
        if mode == 'track':
            self.btn_follow.blockSignals(True)
            self.btn_follow.setChecked(True)
            self.btn_follow.blockSignals(False)
            if self._track_follow_cb is not None:
                self._track_follow_cb(True)
        self._follow_applied = None
        self.set_follow_available(self._follow_avail)

    def _on_fov_slider(self, value):
        """视场滑杆变化 → 下发 FOV (拖动中实时跟手, 节流靠抓取帧率)。
        界面同步回写滑杆时已 blockSignals, 不会误触发本槽。"""
        self._fov_sync_label(value)
        self.grabber.set_fov(float(value))

    def _fov_sync_label(self, value):
        self.fov_value.setText(f'{value}°')

    def _on_zoom_step(self, step):
        """滚轮变焦: 每档 ±DISPLAY_ZOOM_STEP, 夹在 1.0~DISPLAY_ZOOM_MAX。
        滑杆由 _refresh 同步回写 (blockSignals 不回环)。"""
        z = self.grabber.get_zoom() + step * config.DISPLAY_ZOOM_STEP
        self.grabber.set_zoom(z)

    def _on_zoom_slider(self, value):
        """变焦滑杆变化 → 下发 (滑杆整数 = 倍数×100)。界面同步回写时已
        blockSignals, 不会误触发本槽。"""
        z = value / 100.0
        self._zoom_sync_label(z)
        self.grabber.set_zoom(z)

    def _zoom_sync_label(self, z):
        self.zoom_value.setText(f'×{z:g}')

    def set_gimbal_locked(self, locked):
        """锁定/解锁云台面板 (视觉反控进行中锁定, 防止反控时转动视角)。
        锁定立即生效 (含变焦滑杆); 解锁交给 _refresh 按可用性恢复。"""
        if self._gimbal_locked == locked:
            return
        self._gimbal_locked = locked
        if locked:
            self._apply_gimbal_enabled()

    def _apply_gimbal_enabled(self):
        """云台面板门控拆分置灰: 云台本体 + 视场仅 AirSim 源且 RPC 已连通
        可用 (反控/云台跟随锁定期间强制置灰); 数字变焦是显示层中心裁切,
        与源无关, 本机摄像头/视频文件也可拖动, 仅反控锁定时一并禁用
        (变焦会改变转发给算法的显示帧, 反控对帧中作动需要画面稳定)。
        云台本体按子控件逐个置灰而非整面板禁用 —— "跟随"按钮不随锁定
        置灰, 可用性由接管门控独立决定 (set_follow_available)。"""
        ok = (not self._gimbal_locked
              and self.grabber.get_gimbal() is not None
              and self.grabber.airsim_connected())
        self._joy.setEnabled(ok)
        self._btn_center.setEnabled(ok)
        self._btn_stab.setEnabled(ok)
        # "跟随"按钮完全不在此维护: 可用性/锁定由接管轮询独立决定
        # (set_follow_available 按语义落地, teleop=默认开+锁定) —— 这里
        # 若按 _follow_avail 重设会把 teleop 锁定改回可点
        self._fov_widget.setEnabled(ok)
        self._zoom_widget.setEnabled(not self._gimbal_locked)

    def _update_gimbal_limit(self):
        """到限位提示: 被限位卡住时只红对应轴的读数, 恢复可动即清红。
        拒绝状态由 grabber 会话内判定, 样式只在变化时更新。"""
        blocked = self.grabber.get_gimbal_blocked()
        red = {'yaw': blocked['yaw+'] or blocked['yaw-'],
               'pitch': blocked['pitch+'] or blocked['pitch-']}
        for axis, hit in red.items():
            if hit == self._angle_red[axis]:
                continue
            self._angle_red[axis] = hit
            self._gimbal_labels[axis].setStyleSheet(
                'color: #d9534f; font-weight: bold; font-family: monospace;'
                if hit else 'color: #444; font-family: monospace;')

    # ---------- 切源与无源提示 (源管理器回调, GUI 线程) ----------

    def _switch_source(self, name):
        """切换抓取源并立即清屏: 新源暂时无帧时不残留上一源定格画面。"""
        self._no_source = False   # 换了源, "没有视频源" 提示不再适用
        self.video.clear_frame()
        self.grabber.set_camera(name)

    def _on_no_source(self):
        """自动选源无任何可用源 (源管理器通知): 画面明确提示。"""
        self._no_source = True
        self.video.set_waiting('没有视频源 (未发现 UE 相机 / 本机摄像头)')

    def keyPressEvent(self, ev):          # 空格 = 播放/暂停 (仅文件源)
        if ev.key() == Qt.Key_Space and self.playback.is_active():
            self.playback.toggle_play()
        else:
            super().keyPressEvent(ev)

    def _refresh(self):
        self.playback.refresh()
        gim = self.grabber.get_gimbal()
        # 云台本体/视场仅 AirSim 源且 RPC 已连通可用; 变焦与源无关
        # (本机/文件源也可拖动), 反控锁定时整体置灰 —— 见 _apply_gimbal_enabled
        self._apply_gimbal_enabled()
        if gim is not None:
            yaw, pitch = gim
            self._gimbal_labels['yaw'].setText(f'航向 {yaw:+.0f}°')
            self._gimbal_labels['pitch'].setText(f'俯仰 {pitch:+.0f}°')
            self._update_gimbal_limit()
            # 跟随按钮随抓取线程状态同步 (重连等外部因素强制退出时弹起);
            # 反控模式 (track) 下按钮语义是机头跟随开关, 状态自持不同步
            if self._follow_mode == 'teleop' and \
                    self.btn_follow.isChecked() != self.grabber.get_follow():
                self.btn_follow.blockSignals(True)
                self.btn_follow.setChecked(self.grabber.get_follow())
                self.btn_follow.blockSignals(False)
            # 视场滑杆跟随当前相机 FOV; 用户拖动中不回写
            fov = self.grabber.get_fov()
            if fov is not None and not self.fov_slider.isSliderDown():
                self.fov_slider.blockSignals(True)
                self.fov_slider.setValue(int(round(fov)))
                self.fov_slider.blockSignals(False)
                self._fov_sync_label(int(round(fov)))
        frame, src, fps = self.grabber.get()
        if frame is None:
            # 无信号提示直接写在画面中央: 启动扫描中 / 无任何源 / UE 未
            # 连通 / 等待图像, 四级状态各自明确 (右栏状态条不再重复)
            if self.src_mgr.auto_selecting:
                self.video.set_waiting('正在扫描视频源 (UE 相机 / 本机摄像头)...')
            elif self._no_source:
                self.video.set_waiting(
                    '没有视频源 (未发现 UE 相机 / 本机摄像头)')
            elif not src.startswith((LOCAL_PREFIX, FILE_PREFIX,
                                     IMAGE_PREFIX)) \
                    and not self.grabber.airsim_connected():
                self.video.set_waiting(f'[{src}] AirSim 未连接')
            else:
                self.video.set_waiting(f'[{src}] 等待图像...')
            self.status.setText('')
            return
        self._no_source = False   # 帧已到来, "没有视频源" 提示自动失效
        # 按钮文字跟随实际出图源: 启动时自动选源失败被定格为 "视频源: 无"
        # (如 UE 后启动, 抓取线程保持默认源等到画面), 此处补同步
        self.src_mgr.sync_display(src)
        arr, is_depth = frame
        if is_depth:
            arr = colorize_depth(arr)
        self.video.show_frame(arr)
        self.video.set_hud(f'图传 {fps:.1f}')   # 帧率显示在画面左上角
        # 变焦滑杆跟随当前倍率 (滚轮/双击改的也同步); 拖动中不回写
        zoom = self.grabber.get_zoom()
        if not self.zoom_slider.isSliderDown():
            self.zoom_slider.blockSignals(True)
            self.zoom_slider.setValue(int(round(zoom * 100)))
            self.zoom_slider.blockSignals(False)
            self._zoom_sync_label(zoom)
        self.status.setText('')                # 源/分辨率不再展示

    def shutdown(self):
        """停止抓取线程并释放设备 (退出前调用)。"""
        self.grabber.stop()
        self.grabber.join(timeout=2.0)
        self.grabber.release_local()

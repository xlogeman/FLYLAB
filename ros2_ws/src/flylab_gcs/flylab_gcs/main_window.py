#!/usr/bin/env python3
"""地面站主窗口 —— 界面组装与调度中枢。

模块分层 (细节见各文件):
  config/             全局配置包 (话题/命令/云台/值域/算法注册表按域拆分, 改对应子模块)
  ros_node.py         ROS 节点 (订阅/发布集线器; 支撑: log_tee.py 日志分流
                      / display_forwarder.py 显示帧转发线程)
  camera_grabber.py   视频源抓取线程 (AirSim RPC/本机摄像头/文件)
  gimbal_controller.py 云台控制器 (云台/FOV/航向跟随状态机 + 独立 RPC 线程)
                      (支撑: quat_math.py / gimbal.py / camera_sources.py)
  vehicle_control.py  飞行控制 (独立 RPC 会话: 解锁/起飞/降落/悬停/返航/上锁)
  processes.py        托管子进程 (PX4 SITL/通信链路/算法/降落节点的生命周期)
  log_panel.py        画面下方日志框 (log_tee 分流 + PX4 输出接管, 抗刷屏)
  screen_capture.py   整窗截屏与录制 (工具栏"截屏/录制"按钮, 界面级捕获)
  功能域面板 (mixin, 纯搬移自本文件, 见 panels/ 子包):
    panels/px4_panel.py      PX4 SITL 一键启停
    panels/link_panel.py     通信链路互斥起停 (uXRCE-DDS / MAVROS)
    panels/vehicle_panel.py  飞行控制命令菜单 (AirSim RPC 直发)
    panels/algo_panel.py     视觉算法启停
    panels/flight_panel.py   飞行链路一键 launch
    panels/takeover_panel.py   接管控制菜单本体 + 视觉反控 ArUco降落 + 互斥门控
    panels/teleop_panel.py   手动遥控 (双摇杆/手柄/航向跟随外环)
  main_window.py      本文件: 工具栏/面板组装 + 33ms 轮询调度 + 门控汇总

界面结构:
  顶部工具栏 (QToolBar): 视频源 / PX4 SITL / 飞行控制 / 通信链路 /
  接管控制 / 视觉算法 / 飞行链路, 全部下拉或 toggle 交互
  (接管控制菜单含: 视觉反控 / 目标追踪反控 / 手动遥控 / 航线飞行)
  左侧画面 + 底部日志框 (camera_widget 内部布局)
  右栏: 航线地图 + 罗盘 → 云台 | 外设信息 (并排) → 手动遥控双摇杆
"""
import os
import time
import traceback

import rclpy
from PyQt5.QtCore import QTimer, pyqtSignal
from PyQt5.QtWidgets import (QHBoxLayout, QMainWindow, QMenu, QToolBar,
                             QToolButton, QWidget)

from . import config
from .algo_output_panel import AlgoOutputPanel
from .camera_widget import CameraViewWidget
from .compass import Compass
from .latched_sync import LatchedKeepalive
from .log_panel import LogPanel
from .map_view import MapView
from .panels import ui_style
from .panels.algo_panel import AlgoPanelMixin
from .panels.flight_panel import FlightPanelMixin
from .panels.sensor_panel import SensorPanelMixin
from .panels.takeover_panel import TakeoverPanelMixin, make_action_pair
from .panels.link_panel import LinkPanelMixin
from .panels.px4_panel import Px4PanelMixin
from .panels.route_flight_panel import RouteFlightPanelMixin
from .panels.teleop_panel import TeleopPanelMixin
from .panels.track_takeover_panel import TrackTakeoverPanelMixin
from .panels.vehicle_panel import VehiclePanelMixin
from .processes import ManagedProcess
from .payload.panel import PayloadPanel
from .screen_capture import ScreenCapture
from .sensor_monitor import SensorMonitor
from .telemetry_bar import TelemetryBar
from .ulg_window import UlgAnalyzerWindow
from .vehicle_control import VehicleController


class MainWindow(Px4PanelMixin, LinkPanelMixin, VehiclePanelMixin,
                 AlgoPanelMixin, FlightPanelMixin, SensorPanelMixin,
                 TrackTakeoverPanelMixin,
                 TakeoverPanelMixin, TeleopPanelMixin, RouteFlightPanelMixin,
                 QMainWindow):
    """主窗口: 组装各功能域面板 (mixin 提供) + 33ms 主轮询调度,
    功能域方法通过 self.* 访问主窗口共享状态。"""

    # 日志行 (level, text) —— 任意线程可 emit, 经队列投递到 GUI 线程上屏
    log_line = pyqtSignal(str, str)

    # 工具栏按钮样式 (mixin 引用, 常量本体见 panels/ui_style.py)
    _TOOL_BTN_STYLE = ui_style.TOOL_BTN_STYLE

    def __init__(self, node):
        super().__init__()
        self.setWindowTitle('FLYLAB 地面站')
        self.node = node
        self.log = node.get_logger()   # tee logger (终端照常 + 界面日志框)
        host = os.environ.get('PX4_SIM_HOST_ADDR', '127.0.0.1')

        # 视频源视图 (画面/底部日志框挂载点/右栏挂载点)
        self.camera_tab = CameraViewWidget(
            self.log.info, host, config.AIRSIM_RPC_PORT, side_panel=True)
        # 连接纪元 (0->1) 会话重置: 断连再连上 (切机型/UE 重启) 视为新
        # 会话, 清空旧飞机残留的界面状态 (见 _on_session_reset)
        self.camera_tab.session_reset.connect(self._on_session_reset)
        # 机型变更 (云台热换装轮询察觉): PX4 在运行则按新机型自动重启
        # (通信链路被动等待 PX4 重连, 无需断开, 见 _on_model_change)
        self.camera_tab.model_change.connect(self._on_model_change)
        # 航向跟随的算法通道转发 (反控算法 → 云台指令/跟随请求, 通道约定
        # 见 config; 回调在 GUI 线程执行, 复用摇杆速率通道的锁)
        self.node.set_gimbal_algo_forwarders(
            self.camera_tab.grabber.note_algo_cmd,
            self.camera_tab.grabber.set_algo_follow)

        # 日志框: TeeLogger 分流先挂上, 后续所有日志都能上屏
        self.log_panel = LogPanel()
        self.log_line.connect(self.log_panel.append_line)
        self.tele_bar = TelemetryBar()   # QGC 式遥测八值条 (画面下方, 日志框之上)
        self.camera_tab.add_bottom_widget(self.tele_bar)
        self.camera_tab.add_bottom_widget(self.log_panel)
        self.node.set_log_sink(
            lambda level, text: self.log_line.emit(level, text))

        # 托管进程 (机制见 processes.py): 输出统一接管进日志框
        def proc_line(text):
            self.log_line.emit('NODE', text)
        self._proc_line = proc_line   # 链路进程按需创建 (每条一个), 共用此回调
        self.px4 = ManagedProcess(self.log, 'PX4 SITL',
                                  on_line=lambda text: self.log_line.emit('PX4', text))
        self.px4_model = None      # 运行中的机型 (config.PX4_MODELS 项), None=未运行
        self.link_procs = {}       # key -> ManagedProcess (有存活进程 = 链路开启中)
        self.algo_proc = ManagedProcess(self.log, '图像算法节点', on_line=proc_line)
        self.land_proc = ManagedProcess(self.log, '降落节点', on_line=proc_line)
        self.teleop_proc = ManagedProcess(self.log, '遥控节点', on_line=proc_line)
        self.route_proc = ManagedProcess(self.log, '航线执行节点', on_line=proc_line)
        self.safety_proc = ManagedProcess(self.log, 'CBF 点云降采样', on_line=proc_line)
        self.sensor_proc = ManagedProcess(self.log, '传感链路', on_line=proc_line)

        # 飞行控制: 独立 RPC 会话 (与相机抓取互不拖累)
        self.veh_ctrl = VehicleController(self.log, host, config.AIRSIM_RPC_PORT)
        self.veh_ctrl.start()

        # 视觉算法/飞行链路/降落/遥控 UI 状态
        self.running_algo = None
        # 运行中的飞行链路: 链路名 -> {link, proc, starve_t, needs_ok}。
        # 建图/定位类可多条并行, need_link 避障链路单槽位 (见 flight_panel)
        self._flight_runs = {}
        # 传感链路 (常驻传感层): 随地面站自动拉起后台常驻, 无手动启停;
        # sensor_auto = 进程退出后自动重启的开关; _sensor_exit_t 记录退出
        # 发现时刻 (5s 退避重启); _sensor_logged/_sensor_wait_logged 心跳日志去重
        self.sensor_auto = False
        self._sensor_exit_t = None
        self._sensor_restart_log_t = 0.0
        self._sensor_logged = set()
        self._sensor_wait_logged = set()
        # 传感心跳监视 (独立节点+独立 spin 预算, 见 sensor_monitor.py)
        self.sensor_mon = SensorMonitor()
        self._last_landing_seq = 0     # 已处理的降落状态事件序号
        self._last_teleop_seq = 0      # 已处理的遥控状态事件序号
        self._last_route_seq = 0       # 已处理的航线执行状态事件序号
        self._last_takeover_seq = 0    # 已处理的目标追踪反控状态事件序号
        # 归一化遥控量 (-1..1): x 前 y 右 z 升 w 左转, 组合成 Twist 下发
        self._teleop_axes = {'x': 0.0, 'y': 0.0, 'z': 0.0, 'w': 0.0}
        # 显示帧转发断流告警: 计数在转发线程累计, 每 2s 检查一次
        self._fwd_last = time.monotonic()
        self._last_frame_t = None   # 最近一帧画面到达时刻 (抓取线程刷新,
                                    # 算法菜单"画面无数据"门控见 algo_panel)
        self._algo_started_at = 0.0    # 算法进程启动时刻 (发现窗口内不告警)
        self._algo_starve_t = None  # 运行中算法画面数据断流起始时刻 (自动退出判据, 见 algo_panel)
        self._last_src = ''
        self._poll_err_last = 0.0   # 上次轮询异常上屏时刻 (限频用)
        # 目标追踪 UI 状态: 仅记录追踪进行中 —— 框选在画面直接拖拽,
        # 松开即自动发 ROI + track_begin (ROI 即发即消费, 不再单独记录);
        # 追踪中重新框选即换目标, 停止靠工具栏"停止算法"。ROI 经 latched
        # 话题下发
        self._track_tracking = False
        self.camera_tab.video.bbox_selected.connect(self._on_track_bbox)
        # 画面单击点选 (通用): 坐标发 /flylab/vision_select, 各算法节点
        # 按需消费 —— 实例分割点选锁定实例只显示该目标, 其余算法忽略
        self.camera_tab.video.point_clicked.connect(self._on_vision_point)
        # 深度估计悬停读数: 鼠标放在画面上显示该处深度 (气泡随数据
        # 新鲜度自动出现/隐藏, 深度节点停止后自动失效)
        self.camera_tab.video.set_depth_provider(self.node.get_depth_at)
        # 相机机体系姿态发布节流 (10Hz, 供 marker_landing 云台泛化映射)
        self._cam_ori_last = 0.0
        # 视场角同步: 变化即发布 + 2s 周期重发兜底 (策略见
        # latched_sync.LatchedKeepalive —— latched 只在匹配瞬间投递,
        # 周期重发保证漏收的节点最终同步到当前 FOV)
        self._fov_sync = LatchedKeepalive(2.0)
        # ULG 日志分析窗口 (独立非模态, 见 ulg_window.py; 首次点开创建)
        self.ulg_win = None

        # 顶部工具栏 (VS Code 风格): 工具按钮横排, 后续新功能往右加
        self.toolbar = QToolBar()
        self.toolbar.setMovable(False)
        self.toolbar.setStyleSheet('QToolBar { spacing: 6px; padding: 2px 6px; }')
        self.camera_tab.src_btn.setStyleSheet(self._TOOL_BTN_STYLE)
        self.toolbar.addWidget(self.camera_tab.src_btn)
        self.toolbar.addWidget(self._build_px4_button())
        self.toolbar.addWidget(self._build_vehicle_button())
        self.toolbar.addWidget(self._build_link_button())
        self.toolbar.addWidget(self._build_takeover_button())
        self.toolbar.addWidget(self._build_algo_button())
        self.toolbar.addWidget(self._build_flight_button())
        self.toolbar.addWidget(self._build_ulg_button())
        self._build_capture_buttons()   # 截屏/录制 (整窗, 见 screen_capture.py)
        self.addToolBar(self.toolbar)

        # 传感层随地面站自动拉起: UE 未上线时传感节点连接重试等待
        # (airsim_common.hpp connect_airsim), 进程若退出由 _check_sensor_alive
        # 自动重启 —— 地面站常驻期间传感层保持可用, 算法链路即启即用
        self._start_sensor_layer()

        # 右栏布局 (自上而下): 航线地图 + 罗盘并排一行 → 云台 (视场角
        # 竖排在云台方向键右侧) → 手动遥控
        self.compass = Compass()
        self.map_view = MapView()   # 俯视轨迹, 数据同遥测: 飞控心跳采样
        # 地图上点击飞机箭头: 同一份飞控菜单在点击处弹出 (aboutToShow
        # 已接重建, 置灰门控与工具栏菜单完全一致)
        self.map_view.vehicle_menu_requested.connect(
            self._show_vehicle_menu_at)
        # 地图开始/取消飞行信号: 航线飞行布防按钮域接状态日志
        # (offboard 航点下发的执行层就绪后替换)
        self.connect_route_flight_signals()
        map_row = QWidget()
        map_lay = QHBoxLayout(map_row)
        map_lay.setContentsMargins(0, 0, 0, 0)
        map_lay.addWidget(self.map_view, stretch=3)
        map_lay.addWidget(self.compass, stretch=1)
        self.camera_tab.add_side_widget(map_row)
        # 云台 (视场/变焦) 与外设信息按 3:2 并排显示。
        # 外设面板独立 1s 轮询线程查 simGetPayloadSlots, 挂架左/右槽位块
        # 常驻，断连时保留设备面板并禁用操作 (见 payload/panel.py)
        self.payload_panel = PayloadPanel(self.log, host, config.AIRSIM_RPC_PORT)
        gimbal_row = QWidget()
        gimbal_row.setMinimumHeight(210)  # 为两侧手电筒预留空间，避免挂载时挤动下方控件。
        gimbal_lay = QHBoxLayout(gimbal_row)
        gimbal_lay.setContentsMargins(0, 0, 0, 0)
        gimbal_lay.addWidget(self.camera_tab.gimbal_box, stretch=3)
        gimbal_lay.addWidget(self.payload_panel, stretch=2)
        self.camera_tab.add_side_widget(gimbal_row)
        self.camera_tab.add_side_widget(self._build_teleop_panel())
        # 算法信息面板 (右栏底部): 默认空白, 运行中算法动态显示对应分组
        # (config.ALGORITHMS 的 'panel' 键 + 视觉反控降落); 顶部调节行
        # (码边长/朝向偏置/字典/人脸任务/追踪俯角距离) 由
        # latched_sync.LATCHED_PARAMS 声明表驱动, 发布统一走
        # node.publish_param
        self.algo_panel = AlgoOutputPanel(
            self.node.get_algo_info, self.node.publish_param,
            get_gimbal_pitch=self.camera_tab.grabber.get_gimbal_down_deg,
            on_cancel_select=self._on_cancel_select)
        self.camera_tab.add_side_widget(self.algo_panel)

        # 显示画面转发挂到帧提交点: 抓取线程提交场景帧后直接把引用交给
        # 转发器 (O(1)), 与 GUI 轮询解耦 —— 多 worker 成对回包下 33ms
        # 轮询采样会漏采近一半帧 (见 camera_grabber._commit 注释)
        self.camera_tab.grabber.forward_hook = self._forward_frame

        self.setCentralWidget(self.camera_tab)

        # 33ms 主轮询: 标注上屏/进程存活/按钮门控/画面转发 (见 _poll_annotations)
        self.anno_timer = QTimer(self)
        self.anno_timer.timeout.connect(self._poll_annotations)
        self.anno_timer.start(33)

    @staticmethod
    def _set_btn_on(btn, on):
        """工具按钮状态灯: on 动态属性切换点亮/熄灭, 状态不变不重刷。"""
        if bool(btn.property('on') or False) == bool(on):
            return
        btn.setProperty('on', bool(on))
        btn.style().unpolish(btn)
        btn.style().polish(btn)

    # ---------- 主轮询 (33ms, GUI 线程) ----------

    def _poll_annotations(self):
        """轮询兜底: Qt 定时器槽内未捕获异常会 qFatal 杀掉整个进程,
        任何刷新环节抛异常只记日志跳过本拍。"""
        try:
            self._poll_once()
        except Exception:
            self._log_poll_error()

    def _log_poll_error(self):
        """轮询异常限频上屏 (同一异常风暴 5s 一条, 防刷屏)。"""
        now = time.monotonic()
        if now - self._poll_err_last < 5.0:
            return
        self._poll_err_last = now
        self.log.error('轮询异常 (已跳过本拍, 界面继续运行):\n'
                       + traceback.format_exc())

    def _poll_once(self):
        # 驱动 ROS 收包 (节点无独立 spin 线程, 回调因此天然在主线程执行)。
        # 单次 spin_once 只执行一个就绪回调, 33ms 一拍上限 30 个/秒还要与其
        # 他订阅分摊 —— 算法节点 30fps 标注成簇回传 (帧队列排空后 2~3 帧标注
        # 同一 tick 连发), 每拍只收下第一条, HUD 解算帧率被腰斩 (实测 30fps
        # 回传只显示 15)。故每拍最多排空 16 个就绪回调 (240/s 吞吐, rclpy
        # Humble 的 spin_once 无法探测"还有无剩余工作", 固定预算兜底;
        # 空转一拍 ~0.1ms 可忽略)
        try:
            for _ in range(16):
                rclpy.spin_once(self.node, timeout_sec=0)
        except Exception:
            pass
        # 传感心跳: 独立节点单独排空 (不占主节点回调预算, 见 sensor_monitor.py)
        self.sensor_mon.spin(16)
        # 遥测条 + 罗盘 + 航线地图刷新 (数据随 0.5s 飞控心跳采样)
        tele = self.veh_ctrl.get_telemetry()
        self.tele_bar.update_values(tele)
        self.compass.set_heading(tele.get('hdg') or 0.0)
        track, home = self.veh_ctrl.get_track()
        self.map_view.update_state(track, home, tele.get('hdg') or 0.0)
        # 飞机在空状态喂入地图 (门控"开始飞行"菜单项: 起飞后才可点)
        self.map_view.set_vehicle_airborne(self.veh_ctrl.is_flying())
        # 标注门控: 仅算法运行中或降落进行中时显示, 其余情况清掉过期标注
        if self.running_algo is None and not self.landing_act.isChecked():
            if self.node.get_annotations():
                self.node.clear_annotations()
            annos = []
        else:
            annos = self.node.get_annotations()
        self.camera_tab.video.set_annotations(annos)
        # HUD 第二行: 算法输出帧率 (运行中才显示, 停止/无输出自动隐藏)
        fps = self.node.get_algo_fps() if self.running_algo is not None else 0.0
        self.camera_tab.video.set_algo_hud(
            f'解算 {fps:.1f}' if fps > 0 else None)
        # 算法信息面板: 可见性随运行中算法变化 + 数据刷新 (内部去重);
        # 降落分组在运行 enables_landing 算法 (ArUco检测/fractal检测) 期间
        # 常驻, 未点视觉反控只是无数据显示 '—', 不随降落按钮出现/消失
        active = []
        landing_kind = None   # 反控降落跟随的检测器类型 (面板字典/分形配置互斥显隐)
        if self.running_algo is not None and self.running_algo.get('panel'):
            active.append(self.running_algo['panel'])
            if self.running_algo.get('enables_landing'):
                active.append('landing')
                landing_kind = self.running_algo.get('landing_detector', 'aruco')
        if self.landing_act.isChecked():
            active.append('landing')
            if landing_kind is None:
                landing_kind = 'aruco'   # 检测节点已停的反控收尾: 按 aruco 兜底
        self.algo_panel.set_active(active, landing_kind)
        # 目标追踪: track 分组激活期间画面框选常开 (拖出矩形松开即自动
        # 开始追踪); 分组随算法停止/切换移除后关闭框选并复位追踪状态,
        # track 分组标注立即清掉 (不等节点异步响应), latched ROI 同步
        # 清除 (防重启节点拿到旧框选)
        if 'track' in active:
            self.camera_tab.video.set_select_enabled(True)
        else:
            self.camera_tab.video.set_select_enabled(False)
            if self._track_tracking:
                self._track_tracking = False
                self.node.clear_annotation_group('track')
                self.node.publish_track_roi_reset()
            # track 分组已移除 (追踪算法停止/切换): 反控联动取消
            self._cancel_track_takeover()
        self.algo_panel.refresh()
        self._check_algo_alive()
        self._check_algo_data()     # 运行中算法画面数据断流自动退出
        self._check_flight_alive()   # 链路进程异常退出则复位按钮
        self._check_flight_data()    # 运行中链路传感数据断流自动退出
        self._check_sensor_alive()   # 传感层异常退出自动重启 + 心跳日志
        self._check_px4_alive()      # PX4 进程异常退出则复位按钮
        self._check_link_alive()     # 桥进程异常退出则复位按钮
        # 飞行控制按钮: 需 PX4 已启动 + RPC 已连通, 且未被遥控/视觉反控/
        # 目标追踪反控接管 (offboard 期间飞控命令会打断接管; 互斥判断
        # 单一出处 = TrackTakeoverPanelMixin.offboard_busy); 飞行中未被
        # 接管时点亮
        veh_ok = (self.px4.is_running() and self.veh_ctrl.is_connected()
                  and not self.offboard_busy())
        if self.veh_btn.isEnabled() != veh_ok:
            self.veh_btn.setEnabled(veh_ok)
        self._set_btn_on(self.veh_btn,
                         veh_ok and self.veh_ctrl.is_flying())
        self._check_landing_status()  # 降落结果反馈 (成功/中止 → 菜单项弹起)
        self._check_teleop_status()   # 遥控状态 (接管成功/交还/失败 → 菜单项与摇杆联动)
        self._check_route_status()    # 航线执行状态 (飞行中/交还/失败 → 菜单与地图联动)
        self._check_takeover_status()  # 目标追踪反控状态 (接管/交还/失败 → 菜单项联动)
        self._update_takeover_gates()   # 降落(视觉反控)/遥控互斥门控
        self._refresh_menu_gates()  # 菜单展开期间实时刷新算法/链路门控
        self._log_forward_stats()   # 转发断流告警 (2s 一次, 计数在转发线程)
        # 相机机体系姿态 (10Hz): 供 marker_landing 做云台泛化的方向映射;
        # 非 AirSim 源 get_cam_orientation() 返回 None, 不发布
        now_mono = time.monotonic()
        if now_mono - self._cam_ori_last >= 0.1:
            self._cam_ori_last = now_mono
            self.node.publish_cam_orientation(
                self.camera_tab.grabber.get_cam_orientation())
            # 航向跟随误差 (10Hz, latched): 反控算法据此注入自身偏航角
            # 速率 (未跟随/过期发 NaN, 算法侧不注入)
            self.node.publish_gimbal_yaw_err(
                self.camera_tab.grabber.get_follow_error())
        # 视场角同步: 接通 AirSim 画面后即采纳相机真实 FOV (见
        # Grabber._adopt_camera_fov), 拖动滑杆的新值也照常发布,
        # ArUco 等算法节点启动即同步。
        # 每 2s 周期重发兜底: latched 只在匹配瞬间投递一次, 任何漏收
        # (DDS 匹配前发布/订阅端短暂掉线) 都会让节点停留在 yaml 默认 FOV
        fov = self.camera_tab.grabber.get_fov_applied()
        if fov is not None:
            self._fov_sync.sync(self.node.publish_camera_fov, fov)

    def _refresh_menu_gates(self):
        """算法/链路菜单展开期间的实时门控刷新 (仅菜单可见时才走):
        aboutToShow 只在展开瞬间重建菜单, 展开过程中传感器被关闭/开启
        (心跳断流或恢复) 不会触发重建 —— 每拍重算置灰态, 菜单项灰/解灰
        随传感数据同步变化 (Qt 对可见菜单的 QAction 置灰即时生效);
        断流判定各有 1.5s 防抖裕量, 单帧抖动不误报。菜单收起时零开销。"""
        if self.flight_btn.menu().isVisible():
            self._refresh_flight_menu_gates()
        if self.algo_btn.menu().isVisible():
            self._refresh_algo_menu_gates()

    # ---------- 会话重置 (连接纪元 0->1, 见 camera_tab.session_reset) ----------

    def _on_session_reset(self):
        """断连后重新连上视为新会话 (切机型/UE 重启, 判据: 全体拉图
        worker 都断过, 单 worker 抖动不触发): 清空旧飞机残留的界面状态。
        云台侧 (角度回中/跟随退出/FOV 重采/基准校验) 在
        GimbalController.on_connected 内完成, 这里只清显示层残留:
        航迹/起飞点/遥测归零 (新心跳 0.5s 内重采)、算法标注与深度悬停
        缓存清空、目标追踪状态复位。追踪/接管的算法侧状态节点自会经
        状态话题回传重同步, 不在此强改勾选。"""
        self.veh_ctrl.reset_session()
        self.node.reset_session()
        self._track_tracking = False
        self.map_view.clear_waypoints()   # 旧飞机的目标点不带入新会话
        self.disarm_route_flight()        # 布防状态同样不带入新会话
        self.log.info('已建立新连接会话: 界面状态已重置 '
                      '(云台回中/航迹/遥测/标注/追踪)')

    def _on_model_change(self, old, new):
        """机型变更 (云台热换装轮询察觉, 判据见 gimbal_controller
        .model_change_hook): UE 侧飞机已换成另一机型, 运行中的 PX4 SITL
        还是旧机型的 —— 自动停旧换新 (按新机型判型重启, 判型见
        px4_panel._detect_airframe)。通信链路 (uXRCE Agent / MAVROS) 与
        机型无关且被动等待 PX4 重连 (Agent 等 PX4 来连, MAVROS 监听
        udp://:14542 等 PX4 推流), PX4 重启后自动恢复, 不参与断开。
        PX4 未运行时无事可做 (链路空转无害, 不替用户做启动决策)。"""
        if self.teleop_act.isChecked():
            self.teleop_act.setChecked(False)
            self.log.info('机型变更，退出手动遥控。重新接管时将加载新机型配置')
        if not self.px4.is_running():
            self.log.info(f'机型变更 ({old} → {new}): PX4 未在运行, '
                          '通信链路不受影响, 点击 PX4 按钮可按新机型启动')
            return
        self._stop_px4()
        model, basis = self._detect_airframe(new)
        self.px4_model = model
        self._start_px4()
        if self.px4.is_running():
            self.log.info(f'机型变更 ({old} → {new}): PX4 SITL 已按新机型'
                          f'重启 ({basis} → {model["name"]}), 通信链路将'
                          '随 PX4 上线自动重连')

    # ---------- ULG 日志分析 (独立窗口, 见 ulg_window.py / config.ULG_LOG_ROOT) ----------

    def _build_ulg_button(self):
        """日志分析工具按钮: 点击打开/置前分析窗口 (常驻, 重复点击只置前)。"""
        self.ulg_btn = QToolButton()
        self.ulg_btn.setText('日志分析')
        self.ulg_btn.setStyleSheet(self._TOOL_BTN_STYLE)
        self.ulg_btn.setToolTip(
            '启 ULG 析览之窗, 自寻 PX4 飞行之录')
        self.ulg_btn.clicked.connect(self._open_ulg_window)
        return self.ulg_btn

    def _open_ulg_window(self):
        if self.ulg_win is None:
            self.ulg_win = UlgAnalyzerWindow(self)
        self.ulg_win.show()
        self.ulg_win.raise_()
        self.ulg_win.activateWindow()

    # ---------- 整窗截屏/录制 (机制见 screen_capture.py) ----------

    def _build_capture_buttons(self):
        """工具栏"截屏/录制"合并按钮 (日志分析按钮右侧): 两个独立按钮太占
        工具栏位, 合为一个下拉菜单 (与工具栏其他按钮的下拉交互一致)。
        截屏项点击即存 PNG; 录制项勾选开始 (双层逻辑项 + 绿点显示项, 同
        接管控制菜单约定), 按钮状态灯点亮 + 文字带录制时长, 再点或退出
        即收尾落盘。输出目录 config.CAPTURE_DIR。"""
        self.screen_cap = ScreenCapture(self, self.log)
        self.cap_btn = QToolButton()
        self.cap_btn.setText('截屏/录制')
        self.cap_btn.setPopupMode(QToolButton.InstantPopup)
        self.cap_btn.setStyleSheet(self._TOOL_BTN_STYLE)
        self.cap_btn.setToolTip('截屏则整窗存 PNG, 录则摄之')
        menu = QMenu(self.cap_btn)
        self.cap_btn.setMenu(menu)
        act_shot = menu.addAction('截屏')
        act_shot.triggered.connect(self.screen_cap.screenshot)
        # 录制 = 双层菜单项 (逻辑 checkable + 显示项绿点, 可勾选菜单项会被
        # Qt 画成空心方块, 见 ui_style 头注); 失败时由 screen_cap 弹起逻辑项。
        # make_action_pair 默认全置灰 (等门控轮询解锁), 录制项无门控, 手动启用
        self.rec_act, self.rec_disp = make_action_pair(
            menu, '录制', '勾则摄, 复点则止')
        self.rec_act.setEnabled(True)
        self.rec_disp.setEnabled(True)
        self.rec_act.toggled.connect(self.screen_cap.toggle_record)
        self.rec_act.changed.connect(
            lambda: ui_style.set_menu_icon(self.rec_disp,
                                           self.rec_act.isChecked()))
        self.screen_cap.set_record_button(self.cap_btn)
        self.screen_cap.set_record_action(self.rec_act)
        self.toolbar.addWidget(self.cap_btn)

    # ---------- 目标追踪 (画面框选即追踪, 话题见 config.TRACK_*) ----------

    def _on_track_bbox(self, x, y, w, h):
        """画面框选松开: ROI 发给追踪节点 (latched) 并立即自动开始追踪,
        无需面板按钮; 追踪中重新框选即换目标 (节点复位后重新锁定外观)。
        取消追踪靠工具栏"停止算法" (节点退出, 状态随 track 分组移除复位)。"""
        self.node.publish_track_roi(x, y, w, h)
        self.node.publish_cmd(config.TRACK_BEGIN_CMD)
        self._track_tracking = True
        self.log.info(f'追踪目标已框选, 开始追踪: ({x}, {y}) {w}x{h}')

    def _on_vision_point(self, x, y):
        """画面单击点选 (通用, 与算法类型无关): 坐标发 /flylab/vision_select
        供检测、实例分割和 YOLO 追踪选定目标。"""
        self.node.publish_vision_select_point(x, y)
        self.log.info(f'画面点选: ({x}, {y})')

    def _on_cancel_select(self):
        """右栏"取消选定"按钮: 广播 {"reset":true}, 各节点同步解除画面
        点选 (无选定/算法未运行时点击无副作用, 节点端忽略)。"""
        self.node.publish_vision_select_reset()
        if self._track_tracking:
            self.node.publish_track_roi_reset()
        self.log.info('已取消选定')

    def _forward_frame(self, arr):
        """帧提交点回调 (抓取线程): 把场景帧引用交给转发器 (O(1)),
        序列化/publish 在 DisplayForwarder 线程完成。
        顺带记录到达时刻 (float 赋值 GIL 原子, GUI 线程读), 供算法菜单
        门控判断当前视频源有无画面数据。"""
        self._last_frame_t = time.monotonic()
        self._last_src = self.camera_tab.grabber.camera
        self.node.set_display_frame(arr)

    def _log_forward_stats(self):
        """转发完全断流时告警 (正常运行不刷屏)。"""
        now = time.monotonic()
        if now - self._fwd_last < 2.0:
            return
        self._fwd_last = now
        cnt = self.node.take_fwd_stats()
        if self.running_algo is None:
            return
        # 启动后 3s 是 DDS 发现窗口, 计数 0 属正常不告警
        if cnt == 0 and now - self._algo_started_at > 3.0:
            self.log.warning(
                f'画面转发: 近 2 秒 0 帧 (源 {self._last_src or "?"} 无图像?)')

    def shutdown(self):
        """退出: 回收全部托管进程, 停掉后台线程。
        各步独立 try/except: 任何一步失败 (如进程已死/句柄异常) 不阻断
        后续回收, 否则一个异常就把剩余托管进程全部变成孤儿。"""
        for step in (
            lambda: self._stop_algo() if self.running_algo is not None else None,
            lambda: [self._stop_flight(n) for n in list(self._flight_runs)],
            lambda: self.node.publish_cmd(config.LANDING_STOP_CMD)
                if self.landing_act.isChecked() else None,
            lambda: self._cancel_track_takeover(),   # 目标追踪反控兜底取消
            self.algo_proc.stop,   # 反控中 _stop_algo 的延迟回收在退出流程不触发, 兜底
            self.land_proc.stop,
            lambda: self.node.publish_cmd(config.TELEOP_STOP_CMD)
                if self.teleop_act.isChecked() else None,
            self.teleop_proc.stop,
            self.safety_proc.stop,
            self.sensor_proc.stop,   # 常驻传感层兜底回收
            self._stop_px4,
            lambda: [self._stop_link(k) for k in list(self.link_procs)],
            self.veh_ctrl.stop,
            self.payload_panel.stop,   # 外设面板轮询线程兜底停止
            self.screen_cap.shutdown,   # 录制中先收尾落盘再关界面
            self.camera_tab.shutdown,
        ):
            try:
                step()
            except Exception as e:   # 退出路径: 只记不抛, 保证回收走完
                self.log.error(f'退出回收步骤失败 (忽略继续): {e}')

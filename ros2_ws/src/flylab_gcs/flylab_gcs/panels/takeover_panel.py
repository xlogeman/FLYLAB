#!/usr/bin/env python3
"""视觉反控 (ArUco 降落) 面板 (MainWindow 的功能域 mixin)。

接管控制下拉按钮 (工具栏) 的本体在此: 视觉反控 + 手动遥控两项菜单
共用一个 QToolButton, 手动遥控的菜单项由 TeleopPanelMixin 提供
(_build_teleop_menu_item); 目标追踪反控 (悬停跟拍/俯冲打击/机体跟随)
的子项构建与启停流程在 TrackTakeoverPanelMixin (track_takeover_panel.py),
本文件负责把它们挂进"视觉反控"子菜单。offboard 功能互斥门控
(_update_takeover_gates) 也在此: 决策表在 offboard_gates.decide_offboard
(纯函数, 三个 offboard 功能共用一张决策表), 本 mixin 只采集输入
(链路/算法/升空/AirSim 源状态) 并把决策落到菜单项/按钮/云台锁定上;
遥控专属的启停流程/摇杆/手柄见 teleop_panel.py。

菜单为常驻双层结构: 逻辑 QAction (checkable, 不进菜单) 承载勾选状态机,
菜单显示项 (非 checkable, 绿点 = 运行中, 再点取消) 经 triggered -> 逻辑项
toggle、逻辑项 changed -> 显示项图标/门控联动; 门控状态由 33ms 轮询落在
逻辑 QAction 的 enabled 上, 菜单展开即见最新。

"视觉反控"子菜单形态随运行中的算法两选一显隐 (_update_landing_menu_
shape): 码检测 (enables_landing 且声明多个 landing_modes, ArUco检测/
fractal检测) → 模式子项 图像空间/3D 姿态, 模式经 -p landing_mode 传给
降落节点, 检测器类型经 -p detector 随算法传给同一降落节点; 目标追踪
(enables_takeover) → 追踪子项; 无适用子项 (其余反控算法/无算法)
时子项全隐、子菜单置灰不可展开。其他算法将来在 config.ALGORITHMS
注册各自的反控形态。LandingActions 句柄对外保持旧 landing_act 单项
语义, 其余引用方 (main_window / vehicle_panel / algo_panel) 无需感知
子菜单。
样式常量 _TOOL_BTN_STYLE 定义在 ui_style.py。
"""
from PyQt5.QtCore import QTimer
from PyQt5.QtWidgets import QAction, QMenu, QToolButton

from .. import config
from . import ui_style
from .offboard_gates import decide_offboard


def make_action_pair(parent_menu, text, tooltip):
    """双层菜单项: 逻辑 QAction (checkable, 不进菜单, 承载勾选状态机)
    + 菜单显示项 (非 checkable —— 可勾选菜单项会被 Qt 画成空心方块,
    状态改用绿点图标标记)。显示项 triggered -> 逻辑项 toggle。
    视觉反控与手动遥控两个 mixin 共用。"""
    logic = QAction(parent_menu)
    logic.setText(text)
    logic.setCheckable(True)   # 勾选状态机在逻辑项上 (不进菜单)
    logic.setEnabled(False)
    disp = parent_menu.addAction(text)
    disp.setEnabled(False)
    disp.setToolTip(tooltip)
    disp.triggered.connect(logic.toggle)
    return logic, disp


class LandingActions:
    """视觉反控全部 QAction (逻辑两项 + 菜单显示两项) 的统一句柄,
    对外兼容旧 landing_act 单项语义:
    - isChecked() = 任一模式运行中 (读逻辑项)
    - setChecked(False) = 全部弹起 (勾选由用户点选, 不支持 True)
    - setEnabled() = 同步门控到全部逻辑项与显示项
    子菜单形态按运行中的算法切换 (_update_landing_menu_shape): 声明多个
    landing_modes 的算法 (码检测) 用模式子项, enables_takeover (目标
    追踪) 用追踪子项; 无适用子项时子菜单置灰不可展开。
    显示项的绿点图标由 logic.changed 联动 (_build_takeover_button), 门控
    enabled 双侧同步由本句柄与 changed 各覆盖一半。
    """

    def __init__(self, image_act, pose_act, image_disp, pose_disp):
        self.image = image_act
        self.pose = pose_act
        self.disp_image = image_disp
        self.disp_pose = pose_disp

    def mode_action(self, mode):
        """模式常量 -> 对应菜单项。"""
        return self.pose if mode == config.LANDING_MODE_POSE3D else self.image

    def isChecked(self):
        return self.image.isChecked() or self.pose.isChecked()

    def setChecked(self, checked):
        if checked:
            raise ValueError('视觉反控模式由用户点选, 不支持外部 setChecked(True)')
        self.image.setChecked(False)
        self.pose.setChecked(False)

    def setEnabled(self, enabled):
        self.image.setEnabled(enabled)
        self.pose.setEnabled(enabled)
        self.disp_image.setEnabled(enabled)
        self.disp_pose.setEnabled(enabled)


class TakeoverPanelMixin:
    """MainWindow 的视觉反控功能域 (self.* 为主窗口属性)。"""

    # ---------- 视觉反控 (降落) / 手动遥控 门控 (都走 offboard, 互斥) ----------

    def _update_takeover_gates(self):
        """offboard 功能互斥门控 (33ms 轮询): 采集运行状态 → 决策表
        (offboard_gates.decide_offboard, 三功能共用) → 落到 UI。
        本方法只做采集与应用, 互斥规则全部在决策表内 (注释见彼处):
        - 视觉反控: 需已解锁升空 + 码检测运行中 + AirSim 源 + 链路已开
        - 目标追踪反控: 需已解锁升空 + 目标追踪算法运行中 + AirSim 源 +
          链路已开 (同一门控); 子项前提 = 悬停跟拍运行中
        - 遥控: 仅需链路已开; 三功能互斥, 反控中可点遥控抢回 (防炸机出口)"""
        link_ok = self._selected_link() is not None
        algo = self.running_algo
        # 视觉反控/目标追踪反控的完整门控条件 (进行中恒可点以便取消):
        # 都接管 offboard, 需已解锁升空 + AirSim 源 (云台伺服需要)
        landing_ok = False
        takeover_ok = False
        if algo is not None and link_ok:
            air = (self.veh_ctrl.is_flying()
                   and self.camera_tab.grabber.get_gimbal() is not None)
            if algo.get('enables_landing'):
                landing_ok = air
            if algo.get('enables_takeover'):
                takeover_ok = air
        # 联动取消兜底 (决策前执行, 同拍生效): 悬停跟拍弹起 (用户取消/
        # 节点交还/算法停止) 时, 运行中的俯冲打击/机体跟随自动取消
        # (前提失效, 正常路径已在 toggled 流程联动, 此处兜底)
        gimbal_on = self.gimbal_act.isChecked()
        stub_on = any(a.isChecked() for a in self.track_stub_actions())
        if not gimbal_on and stub_on:
            for stub in self.track_stub_actions():
                stub.setChecked(False)
            stub_on = False
        # 航线飞行布防的前提兜底联动: 任一接管功能 (遥控/反控) 被用户
        # 抢回时, 布防自动弹起 (toggled(False) 内撤防 + 中断航线)
        if self.route_act.isChecked() and (
                self.teleop_act.isChecked()
                or self.landing_act.isChecked() or gimbal_on):
            self.route_act.setChecked(False)
        # 航线飞行完整条件: 链路已开 (offboard 航点经链路下发) + 已起飞
        route_ok = link_ok and self.veh_ctrl.is_flying()
        d = decide_offboard(
            link_ok=link_ok,
            landing_ok=landing_ok,
            takeover_ok=takeover_ok,
            airsim_ok=(self.camera_tab.grabber.airsim_connected()
                       and self.camera_tab.grabber.get_gimbal() is not None),
            teleop_live=self._teleop_live,
            teleop_on=self.teleop_act.isChecked(),
            landing_on=self.landing_act.isChecked(),
            gimbal_on=gimbal_on,
            stub_on=stub_on,
            route_ok=route_ok,
            route_on=self.route_act.isChecked())
        self.link_btn.setEnabled(d.link_enabled)
        self.camera_tab.set_gimbal_locked(d.gimbal_locked)
        self.teleop_act.setEnabled(d.teleop_enabled)
        self.landing_act.setEnabled(d.landing_enabled)
        self.route_act.setEnabled(d.route_enabled)
        if d.landing_mode_mutex:
            # 模式互斥: 现役模式保持可点 (再点即取消), 另一模式置灰 ——
            # 反控运行中不存在模式切换, 只能先取消再换模式
            self.landing_act.image.setEnabled(
                self.landing_act.image.isChecked())
            self.landing_act.pose.setEnabled(
                self.landing_act.pose.isChecked())
        self._apply_track_gates(d)
        self._set_btn_on(self.takeover_btn, d.btn_on)
        # 安全模式按钮: 门控同 btn_on (任一 offboard 控制功能运行中才可开),
        # 控制全部结束时联动取消 (见 teleop_panel._update_safety_gate)
        self._update_safety_gate(d.btn_on)
        # 航向跟随按钮: 手动遥控接管成功 (offboard 通道可用) 或目标追踪
        # 反控中 (复用为机头跟随开关, 经 /flylab/track_follow 下发节点,
        # offboard 单写者 —— 偏航指令仍由算法注入, 按钮只门控), 均需
        # AirSim 源在线; 视觉反控降落中不可开 (对准码朝向是降落几何前提)。
        # 手动遥控中跟随默认开且锁定不可点 (固有行为, 开关在 camera_widget
        # 按语义落地), 退出接管自动关闭
        self.camera_tab.set_track_follow_cb(self.node.publish_track_follow)
        self.camera_tab.set_follow_mode(d.follow_mode)
        self.camera_tab.set_follow_available(d.follow_available)

    def _on_landing_mode_toggled(self, mode):
        """视觉反控菜单项勾选/弹起 (模式子菜单两项共用入口)。"""
        act = self.landing_act.mode_action(mode)
        if not act.isChecked():
            # 弹起: 模式切换时另一模式已接管 (仍勾选), 不停流程;
            # 真正取消 (无任一模式在运行) 才收尾交还控制权
            if self.landing_act.isChecked():
                return
            self.takeover_btn.setText('接管控制')
            self._stop_landing()
            return
        self._start_landing(mode)

    def _start_landing(self, mode):
        """按所选模式启动视觉反控降落 (image=图像空间 / pose3d=3D 姿态)。"""
        # 互斥: 先弹起另一模式 (其弹起分支见 _on_landing_mode_toggled,
        # 此时本项已勾选不会误停), 再取消遥控, 节点交还 offboard 后反控再接管
        other = self.landing_act.pose if mode == config.LANDING_MODE_IMAGE \
            else self.landing_act.image
        if other.isChecked():
            other.setChecked(False)
        if self.teleop_act.isChecked():
            self.teleop_act.setChecked(False)
        # 反控前自动摆位: 仅俯仰转垂直向下 (俯拍是降落几何前提),
        # 偏航保持用户当前设置不动
        self.camera_tab.grabber.gimbal_pitch_bottom()
        # 链路参数跟随工具栏所选链路 (mavros / uxrce); 模式经 landing_mode
        # 传给降落节点; 检测器类型随运行中算法 (fractal检测传 detector:=fractal,
        # aruco 默认不传), 同一降落节点三态状态机共用
        link = self._selected_link() or 'mavros'
        cmd = (list(config.LANDING_CMD)
               + ['--ros-args', '-p', f'link:={link}',
                  '-p', f'landing_mode:={mode}'])
        algo = self.running_algo
        detector = algo.get('landing_detector') if algo is not None else None
        if detector:
            cmd += ['-p', f'detector:={detector}']
        self.land_proc.start(cmd, capture_output=True)
        # 新进程需完成 DDS 发现 + 收首帧飞控状态 (1~3s), 重发多次防吞;
        # 节点对重复 start 幂等
        QTimer.singleShot(1000, lambda: self._send_landing_start(6))

    def _check_landing_status(self):
        """降落节点状态事件处理: 按钮文字/弹起随状态联动
        (tracking=对准下降中, landing=已切 AUTO.LAND, landed=成功, idle=结束)。
        状态带事件序号, 只在有新事件时处理 (不漏瞬时的"成功")。"""
        status, seq = self.node.get_landing_status()
        if seq == self._last_landing_seq:
            return
        self._last_landing_seq = seq
        if not status:
            return
        if status == 'tracking':
            self.takeover_btn.setText('接管控制: 对准下降')
            return
        if status == 'landing':
            self.takeover_btn.setText('接管控制: 自动降落')
            return
        if status == 'landed':
            self.log.info('\033[32mArUco 视觉降落完成, 飞机已上锁\033[0m')
            self._flash_landing_btn('#2d8a3e')      # 绿色高亮闪一下
        elif status == 'idle':
            self.log.info('降落流程已结束 (取消/中止), 按钮已复位')
        else:
            return
        # 菜单项弹起 (checked = 降落进行中) + 文字复位 + 回收降落节点进程
        self.landing_act.setChecked(False)
        self.takeover_btn.setText('接管控制')
        self.land_proc.stop()

    def _flash_landing_btn(self, color):
        """按钮背景色闪烁提示, 1.5s 后恢复原样式。"""
        self.takeover_btn.setStyleSheet(
            self._TOOL_BTN_STYLE +
            f'\nQToolButton {{ background-color: {color}; color: white; }}')
        QTimer.singleShot(1500, lambda: self.takeover_btn.setStyleSheet(
            self._TOOL_BTN_STYLE))

    def _send_landing_start(self, retries_left):
        """触发降落并按 500ms 间隔重发; 菜单项已抬起或节点进程已死则跳过。"""
        if not self.landing_act.isChecked():
            return
        rc = self.land_proc.exited()
        if rc is not None:
            self.log.error(
                f'降落节点进程启动失败 (退出码 {rc}), '
                f'检查编译: colcon build --packages-select flylab_vision')
            self.land_proc.clear()
            self.landing_act.setChecked(False)
            self.takeover_btn.setText('接管控制')
            return
        self.node.publish_cmd(config.LANDING_START_CMD)
        if retries_left > 0:
            QTimer.singleShot(500, lambda: self._send_landing_start(retries_left - 1))

    def _stop_landing(self):
        """取消降落: 发 landing_stop (节点自行切回 LOITER 交还控制权并清标注),
        稍后回收进程, 给节点留出发送停止指令与清屏的时间。"""
        self.node.publish_cmd(config.LANDING_STOP_CMD)
        QTimer.singleShot(500, self.land_proc.stop)

    # ---------- 接管控制 (工具栏下拉菜单 = 视觉反控 + 手动遥控) ----------

    def _build_takeover_button(self):
        """接管控制下拉按钮: 两项均需先开通信链路 (走 offboard), 同一时刻
        只运行一个, 点运行中的项即取消。
        - 视觉反控: 子菜单形态随运行中的算法 (_update_landing_menu_shape):
            码检测 (声明多个 landing_modes) → 模式子项:
              图像空间 = 按图像空间量对准码下降并切 AUTO.LAND
              3D 姿态  = 以码的 3D 位姿 (机体系米级误差) 闭环降落
            目标追踪算法 (enables_takeover) → 追踪子项:
              悬停跟拍 = 云台伺服保持目标居中 + 机头跟随
              俯冲打击 = 子菜单: 曲线打击 (两相制导) / 直线打击 (全程沿视线);
              机体跟随 = 子菜单: 水平跟随 (保持设定水平距离) /
              直线跟随 (预留接口)
            无适用子项 (其余反控算法/无算法) → 子项全隐, 子菜单置灰不可点
        - 手动遥控: teleop_node 接管 offboard, 右栏摇杆控速度; 反控中可点
          遥控抢回控制权 (防炸机出口)"""
        self.takeover_btn = QToolButton()
        self.takeover_btn.setText('接管控制')
        self.takeover_btn.setPopupMode(QToolButton.InstantPopup)
        self.takeover_btn.setStyleSheet(self._TOOL_BTN_STYLE)
        self.takeover_btn.setToolTip(
            '反控之式随算法而殊, 遥控则以杆御之')
        menu = QMenu(self.takeover_btn)
        self.takeover_btn.setMenu(menu)

        # 视觉反控子菜单 (常驻顶级, 子项形态随运行中算法两态显隐,
        # 无适用子项时整项置灰不可展开)
        self.landing_menu = menu.addMenu('视觉反控')
        # 形态一: 码检测模式子项 (声明多个 landing_modes 的算法运行时显示)
        self.landing_img_act, self.landing_img_disp = make_action_pair(
            self.landing_menu, '图像空间',
            '先决: 算法既运, 机既升空, 链路既通。'
            '依图像之量对码而降, 自落于地, 复点则罢')
        self.landing_img_act.toggled.connect(
            lambda checked: self._on_landing_mode_toggled(
                config.LANDING_MODE_IMAGE))
        self.landing_pose_act, self.landing_pose_disp = make_action_pair(
            self.landing_menu, '3D 姿态',
            '先决: 算法既运, 机既升空, 链路既通, 码长既准。'
            '依码之三维位姿闭环而降, 临地自切 AUTO.LAND, 复点则罢')
        self.landing_pose_act.toggled.connect(
            lambda checked: self._on_landing_mode_toggled(
                config.LANDING_MODE_POSE3D))
        # 形态二: 目标追踪子项 (enables_takeover 算法运行时显示):
        # 悬停跟拍/俯冲打击子菜单 [曲线/直线打击]/机体跟随子菜单 [水平/
        # 直线跟随] —— 构建与启停流程在 TrackTakeoverPanelMixin
        track_pairs = self._build_track_menu_items(self.landing_menu)
        # 手动遥控菜单项 (TeleopPanelMixin, 勾选联动其启停流程)
        self.teleop_act, self.teleop_disp = self._build_teleop_menu_item(menu)
        # 航线飞行菜单项 (RouteFlightPanelMixin, 手动遥控之下; 布防/撤防
        # 联动地图门控, offboard 航点经链路下发故同受链路门控)
        self.route_act, self.route_disp = self._build_route_flight_menu_item(menu)
        # 显示项联动: 逻辑项 enabled/checked 任何变化同步到菜单显示项
        # (绿点 = 运行中); 33ms 轮询门控落在逻辑项上, 显示项跟随
        def _sync(logic, disp):
            disp.setEnabled(logic.isEnabled())
            ui_style.set_menu_icon(disp, logic.isChecked())
        for logic, disp in (
                (self.landing_img_act, self.landing_img_disp),
                (self.landing_pose_act, self.landing_pose_disp),
                *track_pairs,
                (self.teleop_act, self.teleop_disp),
                (self.route_act, self.route_disp)):
            logic.changed.connect(lambda l=logic, d=disp: _sync(l, d))
            _sync(logic, disp)
        # 统一句柄 (兼容旧 landing_act 单项语义, 其余引用方零改动)
        self.landing_act = LandingActions(
            self.landing_img_act, self.landing_pose_act,
            self.landing_img_disp, self.landing_pose_disp)
        self._update_landing_menu_shape()   # 初始无算法 → 子菜单置灰不可点
        return self.takeover_btn

    def _update_landing_menu_shape(self):
        """按运行中的算法切换"视觉反控"子菜单形态 (反控行为因算法而异,
        两种形态互斥显隐, 子菜单本体常驻):
        - 码检测: 声明多个 landing_modes (ArUco/fractal检测) → 模式子项
          (图像空间/3D 姿态)
        - 目标追踪: 声明 enables_takeover (yolo26s-track/ORTrack) →
          追踪子项 (悬停跟拍/俯冲打击子菜单 [曲线打击/直线打击]/
          机体跟随子菜单 [水平跟随/直线跟随])
        无适用子项 (其余反控算法/无算法运行) 时子项全隐、子菜单整项置灰
        不可展开 (不隐藏)。形态切换只影响菜单展示, 勾选状态由各自逻辑项
        承载 (追踪子模式见 gimbal_act/dive_act/straight_act/bodyfollow_act/
        bodyfollow_slant_act), 引用方无感。"""
        algo = self.running_algo
        modes = algo.get('landing_modes') if algo is not None else None
        track = bool(algo.get('enables_takeover')) \
            if algo is not None else False
        use_modes = bool(modes) and len(modes) > 1
        self.landing_img_disp.setVisible(use_modes)
        self.landing_pose_disp.setVisible(use_modes)
        for disp in (self.gimbal_disp, self.dive_disp,
                     self.straight_disp, self.bodyfollow_disp,
                     self.bodyfollow_slant_disp):
            disp.setVisible(track)
        # 俯冲打击/机体跟随子菜单本体 (下级项的容器) 随形态显隐
        self.dive_menu.menuAction().setVisible(track)
        self.bodyfollow_menu.menuAction().setVisible(track)
        # 子菜单常驻: 有适用子项才可展开, 其余反控算法/无算法置灰不可点
        self.landing_menu.menuAction().setEnabled(use_modes or track)

#!/usr/bin/env python3
"""视觉算法工具按钮面板 (MainWindow 的功能域 mixin)。

点选即拉起算法进程 + 重发 start 指令 (防 DDS 发现窗口丢消息), 再点/
切换即停; 停 ArUco检测时联动取消视觉反控。
样式常量 _TOOL_BTN_STYLE 定义在 main_window (ui_style.TOOL_BTN_STYLE)。
"""
import time

from PyQt5.QtCore import QTimer
from PyQt5.QtWidgets import QMenu, QToolButton

from .. import config
from . import ui_style


class AlgoPanelMixin:
    """MainWindow 的视觉算法功能域 (self.* 为主窗口属性)。"""

    # 画面数据判定阈值: 显示帧 30Hz (33ms 周期), 断流 1.5s 视为无画面
    # (与 sensor_monitor.STALE_S 同裕量, 抓取单帧抖动不误报)
    _DISPLAY_STALE_S = 1.5

    # 运行中算法数据断流自动退出阈值: 帧龄超 _DISPLAY_STALE_S 已含 1.5s
    # 裕量, 再要求持续断流满 2s 才自动停 (总反应 ~3.5s) —— 视频源切换/
    # UE 卡顿等秒级抖动不误杀, 相机被移除/视频源失效这类持续断流必触发
    _AUTO_STOP_S = 2.0

    # ---------- 视觉算法 (工具栏下拉按钮: 点选即推理+可视化, 再点/切换即取消) ----------

    def _build_algo_button(self):
        self.algo_btn = QToolButton()
        self.algo_btn.setText('图像算法')
        self.algo_btn.setPopupMode(QToolButton.InstantPopup)
        self.algo_btn.setStyleSheet(self._TOOL_BTN_STYLE)
        self.algo_btn.setToolTip(
            '择之即运, 复点即止, 择他则易')
        menu = QMenu(self.algo_btn)
        self.algo_btn.setMenu(menu)
        menu.aboutToShow.connect(self._rebuild_algo_menu)
        # 菜单项门控实时刷新用: (act, algo) 对, 重建时重填 (见
        # _refresh_algo_menu_gates)
        self._algo_menu_acts = []
        return self.algo_btn

    def _rebuild_algo_menu(self):
        """重建算法菜单 (一级=任务分组, 二级=具体算法/模型):
        绿点 = 正在运行; 再点运行中的算法即停止。运行中任务所在的一级
        分组名前亮绿色圆点并加粗 (无需展开二级即知当前任务) —— QAction
        文字无法按条目单独上色, 用同色图标 + 字体实现, 配色与工具栏
        状态灯一致。每个算法项独立连接 triggered —— 不依赖根菜单
        triggered 对子菜单动作的传播行为, 各 Qt 版本行为一致且不会双触发。
        全部算法都消费显示帧 (订阅 /flylab/display/image_raw 处理"用户
        正在看的画面"), 视频源无画面数据时算法项置灰 —— 启动了也只会
        空等图像。"""
        menu = self.algo_btn.menu()
        menu.clear()
        self._algo_menu_acts = []
        cur = self.running_algo['name'] if self.running_algo else None
        frames_ok = self._display_frames_alive()
        for group in config.ALGORITHMS:
            if 'items' in group:
                sub = menu.addMenu(group['name'])
                target = sub
                entries = group['items']
                on = cur is not None and any(
                    a['name'] == cur for a in entries)
                gact = sub.menuAction()
                font = gact.font()
                font.setBold(on)
                gact.setFont(font)
                ui_style.set_menu_icon(gact, on)
            else:   # 旧式平铺条目 (无 items 键): 直接一级显示
                target = menu
                entries = [group]
            for algo in entries:
                act = target.addAction(algo['name'])
                ui_style.set_menu_icon(act, algo['name'] == cur)
                act.triggered.connect(
                    lambda _checked=False, name=algo['name']:
                        self._on_algo_name(name))
                self._algo_menu_acts.append((act, algo))
                self._apply_algo_gate(act, algo, cur, frames_ok)
        # 末尾固定"停止当前算法"项: 免去进二级菜单找运行中条目的操作。
        # 无算法运行时置灰 (红点也清空), 运行中显示算法名
        menu.addSeparator()
        stop_act = menu.addAction('停止算法')
        stop_act.setEnabled(cur is not None)
        ui_style.set_stop_menu_icon(stop_act, cur is not None)
        stop_act.triggered.connect(self._stop_algo)

    def _apply_algo_gate(self, act, algo, cur, frames_ok):
        """单算法菜单项门控 (重建与展开期间实时刷新共用): 运行中的算法
        永远可点 (再点即停), 门控只拦新启动。"""
        if not frames_ok and algo['name'] != cur:
            act.setEnabled(False)
            act.setToolTip('画面无数据 (视频源未就绪/暂停?), 算法无图可处理')
        else:
            act.setEnabled(True)
            if act.toolTip():
                act.setToolTip('')

    def _refresh_algo_menu_gates(self):
        """菜单展开期间的实时门控刷新 (主轮询 33ms 调用, 仅菜单可见时):
        展开过程中视频源断流/恢复按当前帧时间戳重算置灰态 (Qt 对可见
        菜单的 QAction 置灰即时生效)。"""
        cur = self.running_algo['name'] if self.running_algo else None
        frames_ok = self._display_frames_alive()
        for act, algo in self._algo_menu_acts:
            self._apply_algo_gate(act, algo, cur, frames_ok)

    def _display_frames_alive(self):
        """当前视频源最近是否有画面帧到达 (self._last_frame_t 在抓取线程
        的帧提交点 _forward_frame 中刷新)。None = 地面站启动后从未收到。"""
        t = getattr(self, '_last_frame_t', None)
        return t is not None and time.monotonic() - t < self._DISPLAY_STALE_S

    def _on_algo_name(self, name):
        """菜单点击: 未运行 → 启动 (拉起进程 + 发 start 指令);
        点运行中的算法 → 停止; 运行中选其他算法 → 停旧换新。"""
        algo = next((a for a in config.iter_algorithms()
                     if a['name'] == name), None)
        if algo is None:
            return
        if self.running_algo is not None:
            was = self.running_algo        # 先记住 (stop 会清掉)
            self._stop_algo()
            if was is algo:                # 刚才运行的就是它 → 纯停止
                return
        self.running_algo = algo
        self._algo_started_at = time.monotonic()
        self._algo_starve_t = None   # 新启动从零计断流 (启动瞬间帧可能恰在抖动)
        if algo.get('cmd'):
            self.algo_proc.start(algo['cmd'], capture_output=True)
        # 新进程的 DDS 发现需要约 1s, 延迟发 start; 节点对重复 start 无副作用
        delay_ms = 1000 if algo.get('cmd') else 0
        QTimer.singleShot(delay_ms, lambda: self._send_start(algo))
        self._update_algo_state()

    def _send_start(self, algo, retries_left=6):
        """发送启动指令并按 400ms 间隔重发多次: 单发一条 start 撞上
        DDS 发现窗口会被丢掉 (volatile 消息不补发); 节点对重复 start
        幂等。算法被取消/切换/进程已死则跳过。"""
        if self.running_algo is not algo:
            return
        rc = self.algo_proc.exited()
        if rc is not None:
            self.log.error(
                f'算法进程启动失败 (退出码 {rc}), 请检查 config.ALGORITHMS 里的 cmd')
            self._reset_algo()
            return
        self.node.publish_cmd(algo['start'], quiet=retries_left < 6)
        if retries_left > 0:
            QTimer.singleShot(
                400, lambda: self._send_start(algo, retries_left - 1))

    def _stop_algo(self):
        """停掉正在运行的算法: 发停止指令 + 界面立即清标注 + 回收进程。
        停 ArUco检测时视觉反控失去输入源, 自动一并退出。"""
        algo = self.running_algo
        if algo is None:
            return
        takeover_on = self.gimbal_act.isChecked()
        self.node.publish_cmd(algo['stop'])
        self.node.clear_annotations()
        if takeover_on:
            # 目标追踪反控中停算法: 先发交还指令 (节点切回 LOITER), 稍后
            # 回收进程, 与降落节点收尾同一节奏
            self._cancel_track_takeover()
            QTimer.singleShot(500, self.algo_proc.stop)
        else:
            self.algo_proc.stop()
        self.running_algo = None
        self._update_algo_state()   # 文字复位 + 熄灭状态灯
        # ArUco检测停止时视觉反控 (降落) 失去输入源, 自动一并取消
        if algo.get('enables_landing') and self.landing_act.isChecked():
            self.node.publish_cmd(config.LANDING_STOP_CMD)
            self.landing_act.setChecked(False)

    def _reset_algo(self):
        """算法异常退出时复位状态 (不重复发停止指令)。"""
        self.running_algo = None
        self.algo_proc.clear()
        self.node.clear_annotations()
        self._update_algo_state()
        # 目标追踪异常退出时反控失去输入源, 自动一并取消 (节点已死,
        # offboard 断流由 PX4 failsafe 兜底)
        self._cancel_track_takeover()

    def _check_algo_alive(self):
        """轮询里顺带检查进程存活: 异常退出则复位并提示。"""
        if self.running_algo is not None and self.algo_proc.exited() is not None:
            self.log.error(
                f'算法进程异常退出 (退出码 {self.algo_proc.proc.returncode})')
            self._reset_algo()

    def _check_algo_data(self):
        """轮询里顺带检查运行中算法的数据供给 (主轮询 33ms 调用):
        全部算法都消费显示帧 (订阅 /flylab/display/image_raw 处理"用户
        正在看的画面"), 相机在 AirSim 中被移除/视频源失效后显示帧断流,
        算法空等再无意义 —— 断流 (帧龄超 _DISPLAY_STALE_S) 持续满
        _AUTO_STOP_S 则发停止指令自动退出, 与手动停止同一收尾路径
        (_stop_algo 联动清标注/反控)。断流计时自恢复即清零, 秒级抖动
        不累计; 未运行算法时同样清零 (上一次断流计时带到下一次启动)。"""
        if self.running_algo is None or self._display_frames_alive():
            self._algo_starve_t = None
            return
        now = time.monotonic()
        if self._algo_starve_t is None:
            self._algo_starve_t = now
            return
        if now - self._algo_starve_t >= self._AUTO_STOP_S:
            self.log.error(
                f'画面数据断流超 {self._AUTO_STOP_S}s (相机被移除/视频源'
                f'失效?), 算法 "{self.running_algo["name"]}" 自动停止')
            self._stop_algo()
            self._algo_starve_t = None

    def _update_algo_state(self):
        """按钮文字跟随当前运行的算法, 无则回到"算法"; 运行中点亮状态灯。
        算法启停/切换同时联动接管控制菜单的视觉反控形态 (子菜单/单项)。"""
        running = self.running_algo['name'] if self.running_algo else None
        self.algo_btn.setText(f'图像算法: {running}' if running else '图像算法')
        self._set_btn_on(self.algo_btn, running is not None)
        self._update_landing_menu_shape()

#!/usr/bin/env python3
"""航线飞行面板 (MainWindow 的功能域 mixin)。

offboard 接管之四 (与手动遥控/视觉反控/目标追踪互斥, 门控表在
offboard_gates.decide_offboard): 工具栏 接管控制 → 航线飞行 勾选即布防,
地图菜单"开始飞行"才可点 (还需飞机已起飞, 门控在 map_view 内); 再点即
撤防, 航线飞行中则同时发取消飞行信号中断航线。

布防前提: 通信链路已开 (offboard 航点经 mavros/uXRCE 链路下发, 与
遥控/反控同门控) + 飞机已在空中, 点击即布防不再弹窗确认。
地图航点编辑不受布防限制, 布防只门控"开始执行"这一步。
航线执行结束 (节点回 idle) 不自动撤防: 保持布防, 地图可再次"开始飞行"。

菜单项 (逻辑 QAction + 显示项) 构造在本模块 (_build_route_flight_menu_
item), 由接管控制按钮 (_build_takeover_button) 组装; 门控由
_update_takeover_gates 经决策表落到逻辑项 enabled 上。"开始飞行/取消
飞行"的实际执行 (offboard 航点下发) 由执行层接线, 本 mixin 只接状态
日志; 执行层就绪后在此处替换 _on_route_start/cancel。
"""
from PyQt5.QtCore import QTimer

from .. import config
from .takeover_panel import make_action_pair


class RouteFlightPanelMixin:
    """MainWindow 的航线飞行功能域 (self.* 为主窗口属性)。"""

    # ---------- 接管控制菜单里的"航线飞行"项 ----------

    def _build_route_flight_menu_item(self, menu):
        """接管控制菜单的航线飞行项 (逻辑 QAction + 菜单显示项),
        勾选/弹起联动布防流程 _on_route_flight_toggled。"""
        logic, disp = make_action_pair(
            menu, '航线飞行',
            '先决: 链路既通, 机既升空。布防则地图航线可发, 复点则断')
        logic.toggled.connect(self._on_route_flight_toggled)
        return logic, disp

    def _on_route_flight_toggled(self, checked):
        """布防/撤防: 布防需链路已开 + 飞机已起飞, 通过后拉起 route_node
        执行节点 (航点 latched 话题自会同步当前航线); 撤防若航线飞行中则
        发取消命令字中断并回收进程。拒绝布防时回弹逻辑项。"""
        if not checked:
            self.takeover_btn.setText('接管控制')
            self.node.publish_cmd(config.ROUTE_STOP_CMD)
            self.map_view.set_route_armed(False)
            self.map_view.cancel_flight_requested.emit()   # 未在飞时门控吞掉
            self.log.info('航线飞行已撤防'
                          + (' (已中断航线)' if self.map_view._flying else ''))
            QTimer.singleShot(1500, self.route_proc.stop)   # 留时间走完交还流程
            return
        if self._selected_link() is None:
            self.route_act.setChecked(False)
            self.log.warning('请先开启通信链路 (航线飞行经链路 offboard 下发)')
            return
        if not self.veh_ctrl.is_flying():
            self.route_act.setChecked(False)
            self.log.warning('飞机尚未起飞, 起飞后再布防航线飞行')
            return
        link = self._selected_link() or 'mavros'
        cmd = list(config.ROUTE_NODE_CMD) + ['--ros-args', '-p', f'link:={link}']
        self.route_proc.start(cmd, capture_output=True)
        self.map_view.set_route_armed(True)
        # 布防即点亮状态灯 (route_on), 文字同步显示当前控制状态
        self.takeover_btn.setText('接管控制: 航线布防')
        self.log.info('航线飞行已布防: 地图菜单"开始飞行"可点 (执行节点已拉起)')

    def disarm_route_flight(self):
        """对外撤防入口 (会话重置等场景): 弹起逻辑项, 撤防与中断在
        toggled(False) 分支内联动完成。"""
        self.route_act.setChecked(False)

    # ---------- 地图飞行信号接线 (执行层就绪后替换) ----------

    def connect_route_flight_signals(self):
        """接线地图飞行信号 (须在 map_view 创建后调用): 航点任何编辑
        变化即 latched 下发到执行节点话题; 开始/取消飞行发执行命令字。"""
        self.map_view.waypoints_changed.connect(self._on_waypoints_changed)
        self.map_view.start_flight_requested.connect(self._on_route_start)
        self.map_view.cancel_flight_requested.connect(self._on_route_cancel)

    def _on_waypoints_changed(self, waypoints):
        """航点编辑变化: 经 ROS 节点 latched 下发 (空列表即清除航线,
        飞行中执行节点按撤线中断)。"""
        self.node.publish_route_waypoints(waypoints)

    def _on_route_start(self):
        """地图菜单"开始飞行": 发执行命令字 (500ms 重发若干次, 节点
        幂等, 覆盖进程刚拉起还没完成 DDS 发现的窗口)。"""
        self._send_route_start(6)

    def _send_route_start(self, retries_left):
        if not self.route_act.isChecked():
            return
        rc = self.route_proc.exited()
        if rc is not None:
            self.log.error(f'航线执行节点进程启动失败 (退出码 {rc}), '
                           '检查编译: colcon build --packages-select flylab_vision')
            self.route_proc.clear()
            self.route_act.setChecked(False)   # 触发 toggle(False) → 撤防回收
            return
        self.node.publish_cmd(config.ROUTE_START_CMD, quiet=retries_left < 6)
        if retries_left > 0:
            QTimer.singleShot(500, lambda: self._send_route_start(retries_left - 1))

    def _on_route_cancel(self):
        if self.map_view._flying:
            self.log.info('航线飞行: 已请求中断')
            self.node.publish_cmd(config.ROUTE_STOP_CMD)

    # ---------- 执行节点状态回传联动 (主窗口轮询调用) ----------

    def _check_route_status(self):
        """航线执行节点状态事件: engaging=接管 offboard 中, flying=航线
        执行中 (地图联动 + 进度置灰), releasing=交还中, idle/failed/
        error:*=已结束 (地图复位 + 保持布防, 节点回 IDLE 待命可再次执行,
        仅用户再点菜单项才撤防回收)。状态带序号, 只处理新事件; 进度
        (done) 随状态事件携带, 节点侧变化才发布。"""
        status, progress, seq = self.node.get_route_status()
        if seq == self._last_route_seq:
            return
        self._last_route_seq = seq
        if not status:
            return
        if status == 'flying':
            self.takeover_btn.setText('接管控制: 航线飞行中')
            self.map_view.set_flight_active(True)
            self.map_view.set_route_progress(progress[0])
        elif status == 'engaging':
            self.takeover_btn.setText('接管控制: 航线接管中 ...')
            self.log.info('航线飞行: 执行节点接管 offboard 中 ...')
        elif status == 'releasing':
            self.map_view.set_flight_active(False)
            self.takeover_btn.setText('接管控制: 交还中 ...')
        elif status == 'idle':
            # 正常结束 (飞完/取消/交还完成): 地图复位, 保持布防
            self.map_view.set_flight_active(False)
            self.takeover_btn.setText('接管控制')
            if self.route_act.isChecked():
                self.log.info('\033[32m航线飞行结束, 保持布防 (可再次开始飞行)\033[0m')
        else:   # failed / error:*
            self.map_view.set_flight_active(False)
            self.takeover_btn.setText('接管控制')
            self.log.error(f'航线飞行: {status} (保持布防, 排除问题后可再次开始)')

#!/usr/bin/env python3
"""航线飞行面板 (MainWindow 的功能域 mixin)。

offboard 接管之四 (与手动遥控/视觉反控/目标追踪互斥, 门控表在
offboard_gates.decide_offboard): 工具栏 接管控制 → 航线飞行 勾选即布防,
地图菜单"开始飞行"才可点 (还需飞机已起飞, 门控在 map_view 内); 再点即
撤防, 航线飞行中则同时发取消飞行信号中断航线。

布防前提: 通信链路已开 (offboard 航点经 mavros/uXRCE 链路下发, 与
遥控/反控同门控) + 飞机已在空中 + 弹窗二次确认 (确认飞机已起飞)。
地图航点编辑不受布防限制, 布防只门控"开始执行"这一步。

菜单项 (逻辑 QAction + 显示项) 构造在本模块 (_build_route_flight_menu_
item), 由接管控制按钮 (_build_takeover_button) 组装; 门控由
_update_takeover_gates 经决策表落到逻辑项 enabled 上。"开始飞行/取消
飞行"的实际执行 (offboard 航点下发) 由执行层接线, 本 mixin 只接状态
日志; 执行层就绪后在此处替换 _on_route_start/cancel。
"""
from PyQt5.QtWidgets import QMessageBox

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
        """布防/撤防: 布防需链路已开 + 飞机已起飞 + 弹窗确认; 撤防
        若航线飞行中则发取消信号中断。拒绝布防时回弹逻辑项。"""
        if not checked:
            self.map_view.set_route_armed(False)
            self.map_view.cancel_flight_requested.emit()   # 未在飞时门控吞掉
            self.log.info('航线飞行已撤防'
                          + (' (已中断航线)' if self.map_view._flying else ''))
            return
        if self._selected_link() is None:
            self.route_act.setChecked(False)
            self.log.warning('请先开启通信链路 (航线飞行经链路 offboard 下发)')
            return
        if not self.veh_ctrl.is_flying():
            self.route_act.setChecked(False)
            self.log.warning('飞机尚未起飞, 起飞后再布防航线飞行')
            return
        ret = QMessageBox.question(
            self, '航线飞行',
            '确认飞机已起飞并准备执行地图航线?',
            QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
        if ret != QMessageBox.Yes:
            self.route_act.setChecked(False)
            return
        self.map_view.set_route_armed(True)
        self.log.info('航线飞行已布防: 地图菜单"开始飞行"可点')

    def disarm_route_flight(self):
        """对外撤防入口 (会话重置等场景): 弹起逻辑项, 撤防与中断在
        toggled(False) 分支内联动完成。"""
        self.route_act.setChecked(False)

    # ---------- 地图飞行信号接线 (执行层就绪后替换) ----------

    def connect_route_flight_signals(self):
        """接线地图飞行信号 (须在 map_view 创建后调用): 航点任何编辑
        变化即 latched 下发到执行层话题; 开始/取消飞行先只接状态日志
        (执行时机命令字待接入)。"""
        self.map_view.waypoints_changed.connect(self._on_waypoints_changed)
        self.map_view.start_flight_requested.connect(self._on_route_start)
        self.map_view.cancel_flight_requested.connect(self._on_route_cancel)

    def _on_waypoints_changed(self, waypoints):
        """航点编辑变化: 经 ROS 节点 latched 下发 (空列表即清除航线)。"""
        self.node.publish_route_waypoints(waypoints)

    def _on_route_start(self):
        self.log.info('航线飞行: 收到开始执行请求 '
                      f'({len(self.map_view.waypoints())} 个航点, '
                      '执行时机待接入)')

    def _on_route_cancel(self):
        if self.map_view._flying:
            self.log.info('航线飞行: 已请求中断')

#!/usr/bin/env python3
"""飞行链路工具按钮面板 (MainWindow 的功能域 mixin)。

flylab_flight 一键 ros2 launch 整链路。并行规则: 感知建图/定位类链路
互不影响可同时运行多条; need_link 的避障链路 (写 offboard 控制权,
互斥) 单槽位运行, 点其他避障链路停旧换新。need_link 链路在通信链路
未开启或遥控接管中置灰。
样式常量 _TOOL_BTN_STYLE 定义在 main_window (ui_style.TOOL_BTN_STYLE)。
"""
import os
import time

from PyQt5.QtWidgets import QMenu, QToolButton

from .. import config
from ..processes import ManagedProcess
from . import ui_style


class FlightPanelMixin:
    """MainWindow 的飞行链路功能域 (self.* 为主窗口属性)。"""

    # 运行中链路传感数据断流自动退出阈值: 心跳龄超 sensor_monitor.STALE_S
    # (1.5s) 已含抖动裕量, 再要求持续断流满 2s 才自动停 (总反应 ~3.5s) ——
    # UE 卡顿/单帧抖动不误杀, 相机/雷达被移除等持续断流必触发
    _FLIGHT_AUTO_STOP_S = 2.0

    # ---------- 飞行链路 (flylab_flight 一键 launch, 工具栏下拉) ----------

    def _build_flight_button(self):
        """飞行链路工具按钮: 下拉选链路即 ros2 launch 整链路 (传感器/
        桥接/算法/跟踪器), 再点运行中的链路即停止; 建图/定位类可多条
        并行, 避障链路停旧换新 (见 _on_flight_action)。
        互不携带启停指令 (launch 进程生命周期 = 链路开关)。"""
        self.flight_btn = QToolButton()
        self.flight_btn.setText('自主飞行')
        self.flight_btn.setPopupMode(QToolButton.InstantPopup)
        self.flight_btn.setStyleSheet(self._TOOL_BTN_STYLE)
        self.flight_btn.setToolTip(
            '择之则运, 复点则止')
        menu = QMenu(self.flight_btn)
        self.flight_btn.setMenu(menu)
        menu.aboutToShow.connect(self._rebuild_flight_menu)
        # 菜单项门控实时刷新用: (act, link) 对, 重建时重填
        # (菜单展开期间主轮询按需刷新置灰态, 见 _refresh_flight_menu_gates)
        self._flight_menu_acts = []
        return self.flight_btn

    def _rebuild_flight_menu(self):
        """重建链路菜单 (一级=分组, 二级=具体链路, 与算法菜单同款交互):
        绿点 = 正在运行 (可为多条并行); 再点运行中的链路即停止它, 避障
        链路选其他则停旧换新。
        运行中分组所在的一级分组名亮绿点并加粗 (无需展开二级即知);
        置灰门控两类 (菜单每次展开时重建, 门控状态总是新鲜的):
        - need_link 的链路 (EGO/SUPER 避障): 通信链路未开启或手动遥控
          接管中 —— 跟踪器依赖通信桥, 且与遥控互斥 (都走 offboard);
        - 声明 needs 的链路: 对应传感话题断流/未上线 (数据由常驻传感层
          提供, 心跳见 sensor_monitor, 通道名与注册表 'needs' 对应)。
        每个链路项独立连接 triggered —— 不依赖根菜单 triggered 对子菜单
        动作的传播行为 (与算法菜单同理, 见 algo_panel._rebuild_algo_menu)。"""
        menu = self.flight_btn.menu()
        menu.clear()
        self._flight_menu_acts = []
        running = {name for name in self._flight_runs}
        link_ok = (self._selected_link() is not None
                   and not self.teleop_act.isChecked())
        for group in config.FLIGHT_LINKS:
            if 'items' in group:
                sub = menu.addMenu(group['name'])
                target = sub
                entries = group['items']
                on = any(l['name'] in running for l in entries)
                gact = sub.menuAction()
                font = gact.font()
                font.setBold(on)
                gact.setFont(font)
                ui_style.set_menu_icon(gact, on)
            else:   # 旧式平铺条目 (无 items 键): 直接一级显示
                target = menu
                entries = [group]
            for link in entries:
                act = target.addAction(link['name'])
                ui_style.set_menu_icon(act, link['name'] in running)
                act.triggered.connect(
                    lambda _checked=False, name=link['name']:
                        self._on_flight_action(name))
                act.setToolTip(' '.join(link['cmd'] + self._flight_args(link)))
                self._flight_menu_acts.append((act, link))
                self._apply_flight_gate(act, link, running, link_ok)
        # 末尾固定"停止全部链路"项 (与算法菜单"停止算法"同款): 并行链路
        # 逐条进二级菜单停太繁琐, 一键全停。无运行中链路时置灰 (红点清空)
        menu.addSeparator()
        stop_act = menu.addAction('停止全部链路')
        stop_act.setEnabled(bool(running))
        ui_style.set_stop_menu_icon(stop_act, bool(running))
        stop_act.triggered.connect(lambda: self._stop_flight())

    def _apply_flight_gate(self, act, link, running, link_ok):
        """单链路菜单项门控 (重建与展开期间实时刷新共用):
        运行中的链路永远可点 (再点即停), 门控只拦"未运行的启动"。"""
        cmd_tip = ' '.join(link['cmd'] + self._flight_args(link))
        gate_tip = None
        if link['name'] not in running:
            if link.get('need_link') and not link_ok:
                gate_tip = '链路未通, 遥控未还, 故不得行'
            else:
                missing = self.sensor_mon.missing(link.get('needs', []))
                if missing:
                    gate_tip = ('传感数据未就绪: ' + ', '.join(missing)
                                + ' (UE 未上线或传感层被关闭?)')
        act.setEnabled(gate_tip is None)
        if gate_tip is not None:
            act.setToolTip(gate_tip)
        elif act.toolTip() != cmd_tip:
            act.setToolTip(cmd_tip)

    def _refresh_flight_menu_gates(self):
        """菜单展开期间的实时门控刷新 (主轮询 33ms 调用, 仅菜单可见时):
        aboutToShow 只在展开瞬间重建, 展开过程中传感断流/恢复或通信链路
        开关不会触发重建 —— 按当前心跳重算置灰态, 运行中途关闭/开启某路
        传感器, 菜单项灰/解灰随之同步变化 (Qt 对可见菜单的 QAction 置灰
        即时生效)。"""
        running = {name for name in self._flight_runs}
        link_ok = (self._selected_link() is not None
                   and not self.teleop_act.isChecked())
        for act, link in self._flight_menu_acts:
            self._apply_flight_gate(act, link, running, link_ok)

    def _px4_target(self):
        """当前 PX4 机型的 target (机型未启动时为 None), 供机型专用配置解析。"""
        return self.px4_model['target'] if self.px4_model else None

    def _flight_args(self, link):
        """链路启动参数 (静默, 不落日志): 机型专用配置注入 (如 SUPER 的
        config:=<机型>.yaml) + 通信链路注入。
        need_link 的避障链路按工具栏当前通信链路追加 tracker:=mavros|uxrce:
        launch 默认 tracker:=mavros, 选 uXRCE-DDS 时若不注入会启动
        tracker_mavros 空转 (MAVROS 未开), 跟踪器永远连不上飞控。"""
        args = config.vehicle_config_args(link, self._px4_target())
        if link.get('need_link'):
            key = self._selected_link()
            if key:
                args.append(f'tracker:={key}')
        return args

    def _flight_start_cmd(self, link):
        """链路启动命令 + 参数注入, 并把注入选择落日志。
        无机型专用配置时回退 launch 默认配置。"""
        args = self._flight_args(link)
        if link.get('config_arg'):
            if args and args[0].startswith('config:='):
                self.log.info(f'{link["name"]}: 使用机型专用配置 '
                              f'{args[0].split(":=")[1]}')
            else:
                who = (self.px4_model['name'] if self.px4_model else '未启动 PX4')
                self.log.info(f'{link["name"]}: {who} 无机型专用配置, '
                              f'使用默认配置')
        if link.get('need_link'):
            key = self._selected_link()
            if key:
                self.log.info(f'{link["name"]}: 跟踪链路跟随通信链路 '
                              f'(tracker:={key})')
        return link['cmd'] + args

    def _on_flight_action(self, name):
        """菜单点击 (链路名): 未运行 → 启动; 点运行中的链路 → 停止它。
        并行规则: 建图/定位类链路互不影响, 直接叠加运行; need_link 的
        避障链路单槽位 —— 运行中选其他避障链路则停旧换新 (控制权互斥),
        并行的建图/定位链路不受影响。"""
        link = next((l for l in config.iter_flight_links()
                     if l['name'] == name), None)
        if link is None:
            return
        if name in self._flight_runs:            # 点运行中的链路 → 纯停止
            self._stop_flight(name)
            return
        if link.get('need_link'):
            for st in [s for s in self._flight_runs.values()
                       if s['link'].get('need_link')]:
                self._stop_flight(st['link']['name'])
        self._start_flight(link)

    def _start_flight(self, link):
        """启动一条链路 (每条独立 ManagedProcess, 进程组隔离互不影响)。"""
        self._flight_runs[link['name']] = {
            'link': link,
            'proc': ManagedProcess(self.log, f'自主飞行:{link["name"]}',
                                   on_line=self._proc_line),
            'starve_t': None,   # 断流起始时刻 (自动退出判据, 见 _check_flight_data)
            'needs_ok': False,  # 启动起是否已见过全部 needs 就绪
        }
        # 传感层兜底: 常驻传感层随地面站自动拉起, 若仍未运行 (如启动失败)
        # 则再次拉起 (否则算法节点全部空等 /airsim/* 数据, 界面无任何报错
        # 难排查)
        if not self.sensor_proc.is_running():
            self.log.warning(f'{link["name"]}: 传感链路未运行, 先自动拉起 '
                             '(传感数据由常驻传感层提供)')
            self._start_sensor_layer()
        cmd = self._flight_start_cmd(link)
        # external_output 链路 (SUPER): ros2 launch 给节点 stdout 的管道上无法
        # 原位刷新状态板表格 (isatty 恒为假), 把地面站自己的终端设备路径经
        # board_tty:= 注入, 状态板直写该终端
        if link.get('external_output'):
            tty = self._gcs_tty()
            if tty:
                cmd.append(f'board_tty:={tty}')
                self.log.info(f'{link["name"]}: 状态板输出到终端 {tty}')
            else:
                self.log.info(f'{link["name"]}: 地面站未运行在终端上, '
                              f'状态板禁用 (规划器回退普通日志)')
        self._flight_runs[link['name']]['proc'].start(
            cmd, capture_output=not link.get('external_output'))
        self._update_flight_state()

    @staticmethod
    def _gcs_tty():
        """地面站自身 stdout/stderr 所在终端设备; 不在终端上运行返回 None。"""
        for fd in (1, 2):
            try:
                return os.ttyname(fd)
            except OSError:
                continue
        return None

    def _stop_flight(self, name=None):
        """停止飞行链路: name=None 停全部 (退出兜底), 否则只停指定链路
        (并行互不影响)。SIGTERM 整个进程组 (ros2 launch 及其全部子进程,
        含 RViz/跟踪器), 超时 SIGKILL。"""
        names = [name] if name is not None else list(self._flight_runs)
        for n in names:
            st = self._flight_runs.pop(n, None)
            if st is None:
                continue
            st['proc'].stop()
            self.log.info(f'自主飞行已停止: {n}')
        self._update_flight_state()

    def _check_flight_alive(self):
        """轮询: 链路进程异常退出 (launch 失败/崩溃) 则复位该项并提示,
        其余并行链路不受影响。"""
        for name, st in list(self._flight_runs.items()):
            rc = st['proc'].exited()
            if rc is not None:
                self.log.error(f'自主飞行进程退出 (退出码 {rc}): {name}')
                del self._flight_runs[name]
                self._update_flight_state()

    def _check_flight_data(self):
        """轮询里顺带检查运行中链路的数据供给 (主轮询 33ms 调用, 逐链路
        独立判定): 声明了 needs 的链路其传感通道断流 (心跳龄超
        sensor_monitor.STALE_S, 相机/雷达在 AirSim 中被移除或传感层被关)
        持续满 _FLIGHT_AUTO_STOP_S 则自动停止该链路 —— 算法节点空等数据
        再无意义, 走与手动停止相同的收尾 (_stop_flight SIGTERM 整个进程
        组)。断流计时自恢复即清零, 秒级抖动不累计; 首次满足全部 needs
        前不计时 —— 传感层被兜底拉起的场景数据要数秒后才上线, 启动等待
        不能算断流。"""
        now = time.monotonic()
        for name, st in list(self._flight_runs.items()):
            missing = self.sensor_mon.missing(st['link'].get('needs', []))
            if not missing:
                st['needs_ok'] = True
                st['starve_t'] = None
                continue
            if not st['needs_ok']:
                continue
            if st['starve_t'] is None:
                st['starve_t'] = now
                continue
            if now - st['starve_t'] >= self._FLIGHT_AUTO_STOP_S:
                self.log.error(
                    f'传感数据断流超 {self._FLIGHT_AUTO_STOP_S}s '
                    f'({", ".join(missing)} 被移除/传感层失效?), '
                    f'自主飞行 "{name}" 自动停止')
                self._stop_flight(name)

    def _update_flight_state(self):
        """按钮文字跟随当前运行的链路 (可多条并行, '+' 连接), 无则回到
        "自主飞行"; 有运行中的即点亮。"""
        running = ' + '.join(self._flight_runs)
        self.flight_btn.setText(f'自主飞行: {running}' if running else '自主飞行')
        self._set_btn_on(self.flight_btn, bool(running))

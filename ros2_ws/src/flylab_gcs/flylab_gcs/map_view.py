#!/usr/bin/env python3
"""飞行地图 —— 3D 轨道航线视图。

数据与遥测条同源: VehicleController 0.5s 心跳采样 AirSim kinematics
(NED 米, 相对出生点), 飞行中记录轨迹点 (含高度)。显示: 地面米制网格 +
轨迹折线 + 当前位置机头箭头 + 起飞点 H 标记 + 高度垂线, 透视投影渲染。

交互: 左键单击弹出地图菜单 (添加目标点/开始飞行/取消飞行/清空目标点;
点在已有航点上则是 删除目标点/设置目标点的顺序), 左键拖动绕目标旋转
(偏航/俯仰), 中键拖动平移视角 (画面跟随鼠标走, 按屏幕位移反解地面
平移量), 滚轮缩放, 右键复位。
未交互时视野自动框住全部轨迹 (跟随飞行); 一旦旋转/缩放/平移即冻结
视角, 右键复位恢复自动跟随。网格步长取 1/2/5×10^n 米。

航点 (目标点序列): 左键单击空白处选点, 菜单"添加目标点"按顺序追加;
航点为世界坐标 [north, east, alt] (米), 新增默认高度 WP_ALT0 (5m),
单击航点菜单"调整高度"可改。开始/取消飞行只发信号
(start_flight_requested / cancel_flight_requested), 执行层接线后自行
处理; 执行层通过 set_flight_active() 回报飞行状态控制菜单项可用性。
航点任何变化发 waypoints_changed(list) 信号。
"""
import math

from PyQt5.QtCore import QPointF, QRectF, Qt
from PyQt5.QtCore import pyqtSignal
from PyQt5.QtGui import QColor, QFont, QPainter, QPen, QPolygonF
from PyQt5.QtWidgets import QInputDialog, QMenu, QSizePolicy, QWidget


class MapView(QWidget):
    """3D 航线地图: update_state 喂入轨迹 (数据 0.5s 一拍), 直接重绘。

    轨迹点格式 (north, east, alt) 米; alt 为相对起飞点高度 (0=地面)。
    显示平滑: 界面 33ms 轮询喂入, 当前位置/航向对最新采样点做指数趋近
    插值 (k=0.35), 飞机图标连续滑动而非每 0.5s 跳一下; 轨迹末端同步
    延伸到显示位置。

    对外接口 (供执行层接线, 见文件头注释):
      signals: waypoints_changed(list[[n, e, alt]]) / start_flight_requested()
               cancel_flight_requested()
      set_flight_active(bool)   执行层回报飞行中状态 (控制菜单项可用性)
      set_route_armed(bool)     工具栏"航线飞行"布防 (布防后才能开始飞行)
      waypoints()               当前航点列表 (世界坐标只读副本)
    """

    # 航点任何变化 (添加/删除/改序/改高度/清空): 参数为航点列表副本 [n, e, alt]
    waypoints_changed = pyqtSignal(list)
    start_flight_requested = pyqtSignal()    # 菜单"开始飞行" (门控在菜单项)
    cancel_flight_requested = pyqtSignal()   # 菜单"取消飞行" (飞行中才可用)
    # 点击飞机箭头 (位置为箭头处全局坐标): 主窗口弹出飞行控制菜单
    vehicle_menu_requested = pyqtSignal('QPoint')

    MIN_SPAN_M = 20.0        # 视野最小水平跨度 (米), 刚起飞不满屏狂放
    PITCH0 = 0.0             # 默认俯仰角 (度, 0=正俯视) —— 默认俯视图,
                             # 左键上下拖动可调 3D 视角, 右键复位回俯视
    SMOOTH_K = 0.35          # 每拍 (33ms) 向最新采样点趋近的比例
    CLICK_SLOP_PX = 5        # 按下~松开位移小于此值判定为单击 (弹出菜单)
    WP_HIT_R_PX = 12         # 命中航点的屏幕半径 (像素)
    ARROW_HIT_R_PX = 14      # 命中飞机箭头的屏幕半径 (像素)
    WP_ALT0 = 5.0            # 新增航点默认高度 (米)
    WP_ALT_MIN, WP_ALT_MAX = 0.5, 120.0   # 调整高度允许范围 (米)
    TRAIL = QColor('#1a73e8')
    ARROW = QColor('#2d8a3e')
    STEM = QColor('#e8710a')
    WP_LINE = QColor('#1a73e8')     # 航点航线 (虚线)
    WP_DOT = QColor('#1a73e8')      # 待飞航点
    WP_NEXT = QColor('#e8710a')     # 下一个待飞航点 (高亮)

    def __init__(self, parent=None):
        super().__init__(parent)
        self._track = []     # [(north, east, alt), ...] 米 (NED, 相对出生点)
        self._home = None    # 起飞点 (north, east), 高度恒 0
        self._view = None    # 用户视角 (dict), None=自动框住全部轨迹
        self._drag_pos = None
        self._press_pos = None
        self._drag_mode = None   # 'orbit'=左键旋转, 'pan'=中键平移
        self._drag_moved = False # 本次按住期间是否发生过拖动 (区分单击)
        self._disp = None    # 显示位置平滑插值 [n, e, alt, hdg]
        self._waypoints = [] # 目标点序列 [[north, east, alt]] 世界坐标 (米)
        self._flying = False # 航点飞行进行中 (执行层经 set_flight_active 回报)
        self._airborne = False  # 飞机在空中 (主窗口轮询经 set_vehicle_airborne 喂入)
        self._route_armed = False  # 航线布防 (工具栏"航线飞行"按钮, 见 set_route_armed)
        self._route_done = 0   # 已到达航点数 (执行节点经 set_route_progress 回报)
        self.setMinimumHeight(200)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)

    # ---------- 数据入口 ----------

    def update_state(self, track, home, hdg):
        # 只收有限值坐标: NaN/Inf 进入轨迹会让 paintEvent 抛异常,
        # PyQt 对绘制回调里的未捕获异常直接 abort 整个进程
        self._track = [p for p in track
                       if len(p) == 3
                       and all(math.isfinite(v) for v in p)]
        self._home = home if (home is not None and len(home) == 2
                              and math.isfinite(home[0])
                              and math.isfinite(home[1])) else None
        hdg = hdg if math.isfinite(hdg) else 0.0
        # 显示平滑: 33ms 轮询喂入一次, 指数趋近最新采样点 (航向取最短角差)
        if self._track:
            tn, te, ta = self._track[-1]
            if self._disp is None:
                self._disp = [tn, te, ta, hdg]   # 首帧直接就位, 不飞入
            else:
                d, k = self._disp, self.SMOOTH_K
                d[0] += (tn - d[0]) * k
                d[1] += (te - d[1]) * k
                d[2] += (ta - d[2]) * k
                dh = (hdg - d[3] + 540.0) % 360.0 - 180.0
                d[3] = (d[3] + dh * k) % 360.0
        else:
            self._disp = None
        self.update()

    # ---------- 交互 ----------

    def wheelEvent(self, ev):
        d = ev.angleDelta().y()
        if d:
            self._freeze_view()
            self._view['zoom'] *= 1.15 ** (1 if d > 0 else -1)
            self.update()
            ev.accept()
        else:
            ev.ignore()

    def mousePressEvent(self, ev):
        if ev.button() == Qt.LeftButton:
            self._drag_pos = ev.pos()
            self._press_pos = ev.pos()   # 按下起点 (单击/拖动判定基准)
            self._drag_mode = 'orbit'
            self._drag_moved = False
            ev.accept()
        elif ev.button() == Qt.MiddleButton:
            self._drag_pos = ev.pos()
            self._press_pos = ev.pos()
            self._drag_mode = 'pan'
            self._drag_moved = False
            ev.accept()
        elif ev.button() == Qt.RightButton:
            self._view = None    # 右键复位: 回到自动跟随视野
            self.update()
            ev.accept()
        else:
            ev.ignore()

    def mouseMoveEvent(self, ev):
        if self._drag_pos is None:
            ev.ignore()
            return
        dx = ev.x() - self._drag_pos.x()
        dy = ev.y() - self._drag_pos.y()
        if (ev.pos() - self._press_pos).manhattanLength() \
                > self.CLICK_SLOP_PX:
            self._drag_moved = True
        self._drag_pos = ev.pos()
        self._freeze_view()
        if self._drag_mode == 'pan':
            self._pan(dx, dy)
        else:
            self._view['yaw'] = (self._view['yaw'] + dx * 0.4) % 360.0
            self._view['pitch'] = max(0.0, min(89.0,
                                               self._view['pitch'] + dy * 0.4))
        self.update()
        ev.accept()

    def mouseReleaseEvent(self, ev):
        if ev.button() == Qt.LeftButton:
            moved = self._drag_moved
            self._drag_pos = None
            self._press_pos = None
            self._drag_mode = None
            self._drag_moved = False
            if not moved:
                self._open_map_menu(ev.pos())   # 干净单击: 弹出地图菜单
            ev.accept()
        elif ev.button() == Qt.MiddleButton:
            self._drag_pos = None
            self._press_pos = None
            self._drag_mode = None
            self._drag_moved = False
            ev.accept()
        else:
            ev.ignore()

    # ---------- 地图菜单与航点 ----------

    def set_flight_active(self, flying):
        """执行层回报航点飞行状态: 控制菜单项可用性与航线绘制样式。
        结束时进度不清零 (置灰的已飞点保留到下次开始飞行归零)。"""
        self._flying = bool(flying)
        self.update()

    def set_route_progress(self, done):
        """执行节点进度回报: 已到达航点数 (下一待飞点 = done)。
        飞行中已飞过航点置灰、下一待飞点高亮。"""
        self._route_done = max(0, int(done))
        self.update()

    def set_vehicle_airborne(self, airborne):
        """飞控状态回报 (33ms 轮询喂入): 飞机是否在空中 (is_flying)。
        "开始飞行"须起飞后才可用。"""
        self._airborne = bool(airborne)

    def set_route_armed(self, armed):
        """工具栏"航线飞行"布防状态喂入: 布防后"开始飞行"菜单项才可点。"""
        self._route_armed = bool(armed)

    def clear_waypoints(self):
        """清空全部目标点 (会话重置等场景), 航点在空状态一并复位,
        并发 waypoints_changed 通知执行层。"""
        self._waypoints.clear()
        self._airborne = False
        self._emit_waypoints()

    def waypoints(self):
        return [list(wp) for wp in self._waypoints]

    def _emit_waypoints(self):
        self.waypoints_changed.emit(list(self._waypoints))
        self.update()

    def _cur_view(self):
        return self._view or self._fit()

    def _pick_world(self, pos):
        """屏幕像素 -> 地面世界坐标 (a=0 平面, (north, east) 米)。

        从视野中心出发, 用投影函数的局部雅可比 (即 _pan 的 2x2 反解)
        迭代逼近目标像素; 透视下 3 次迭代精度已远超选点需要。
        """
        view = self._cur_view()
        proj = self._projector(view)
        n, e = view['cn'], view['ce']
        for _ in range(3):
            p0 = proj(n, e, 0.0)
            p1 = proj(n + 1.0, e, 0.0)
            p2 = proj(n, e + 1.0, 0.0)
            j11, j21 = p1.x() - p0.x(), p1.y() - p0.y()
            j12, j22 = p2.x() - p0.x(), p2.y() - p0.y()
            det = j11 * j22 - j12 * j21
            if abs(det) < 1e-9:
                return None
            dx, dy = pos.x() - p0.x(), pos.y() - p0.y()
            n += (j22 * dx - j12 * dy) / det
            e += (-j21 * dx + j11 * dy) / det
        return (n, e)

    def _wp_at(self, pos):
        """命中检测: 返回点击处的航点下标, 未命中返回 -1 (屏幕像素距离)。"""
        proj = self._projector(self._cur_view())
        best, best_d = -1, self.WP_HIT_R_PX
        for i, wp in enumerate(self._waypoints):
            p = proj(wp[0], wp[1], wp[2])
            d = math.hypot(p.x() - pos.x(), p.y() - pos.y())
            if d < best_d:
                best, best_d = i, d
        return best

    def _arrow_at(self, pos):
        """命中检测: 点击是否落在飞机箭头附近 (返回 0/-1 与航点检测同型)。"""
        if self._disp is None:
            return -1
        proj = self._projector(self._cur_view())
        cur = proj(self._disp[0], self._disp[1], self._disp[2])
        if math.hypot(cur.x() - pos.x(), cur.y() - pos.y()) \
                <= self.ARROW_HIT_R_PX:
            return 0
        return -1

    def _open_map_menu(self, pos):
        """左键单击弹菜单: 点在飞机箭头上 → 飞行控制菜单 (主窗口弹出);
        点在航点上 → 航点菜单 (删除/改高度/改序);
        空白处 → 地图菜单 (添加目标点/开始飞行/取消飞行/清空目标点)。"""
        if self._arrow_at(pos) >= 0:
            self.vehicle_menu_requested.emit(self.mapToGlobal(pos))
            return
        menu = QMenu(self)
        hit = self._wp_at(pos)
        if hit >= 0:
            wp = self._waypoints[hit]
            act_del = menu.addAction(f'删除目标点 {hit + 1}')
            act_alt = menu.addAction(f'调整高度 (当前 {wp[2]:g} m)...')
            order_menu = menu.addMenu('设置目标点的顺序')
            for i in range(len(self._waypoints)):
                act = order_menu.addAction(f'移到第 {i + 1} 位')
                act.setEnabled(i != hit)
                act.setData(i)          # 目标位置 (插入语义, 其余顺移)
            chosen = menu.exec_(self.mapToGlobal(pos))
            if chosen is act_del:
                del self._waypoints[hit]
                self._emit_waypoints()
            elif chosen is act_alt:
                alt, ok = QInputDialog.getDouble(
                    self, '调整高度',
                    f'目标点 {hit + 1} 高度 (m, '
                    f'{self.WP_ALT_MIN:g}~{self.WP_ALT_MAX:g}):',
                    wp[2], self.WP_ALT_MIN, self.WP_ALT_MAX, 1)
                if ok and alt != wp[2]:
                    wp[2] = alt
                    self._emit_waypoints()
            elif chosen is not None and chosen.data() is not None:
                wp = self._waypoints.pop(hit)
                self._waypoints.insert(chosen.data(), wp)
                self._emit_waypoints()
            return
        act_add = menu.addAction('添加目标点')
        act_start = menu.addAction('开始飞行')
        act_start.setEnabled(bool(self._waypoints)
                             and not self._flying and self._airborne
                             and self._route_armed)
        act_cancel = menu.addAction('取消飞行')
        act_cancel.setEnabled(self._flying)
        act_clear = menu.addAction('清空目标点')
        act_clear.setEnabled(bool(self._waypoints))
        chosen = menu.exec_(self.mapToGlobal(pos))
        if chosen is act_add:
            w = self._pick_world(pos)
            if w is not None:
                self._waypoints.append([w[0], w[1], self.WP_ALT0])
                self._emit_waypoints()
        elif chosen is act_start:
            self.start_flight_requested.emit()
        elif chosen is act_cancel:
            self.cancel_flight_requested.emit()
        elif chosen is act_clear:
            self._waypoints.clear()
            self._emit_waypoints()

    def _freeze_view(self):
        """把当前自动视野固化为用户视角 (此后不再随轨迹自动调整)。"""
        if self._view is None:
            self._view = self._fit()
            self._view['zoom'] = 1.0

    def _pan(self, dx, dy):
        """平移视角: 按屏幕位移反解视点中心在水平面上的世界平移量。

        以视点中心高度 (ca) 为运动平面, 用中心点沿北/东各 1m 的屏幕
        投影差构成 2x2 雅可比, 解出 (dn, de) 使画面精确跟随鼠标。
        """
        if self._view is None:
            return
        proj = self._projector(self._view)   # 即时构建, 不依赖上一帧绘制
        cn, ce, ca = self._view['cn'], self._view['ce'], self._view['ca']
        p0 = proj(cn, ce, ca)
        p1 = proj(cn + 1.0, ce, ca)
        p2 = proj(cn, ce + 1.0, ca)
        j11, j21 = p1.x() - p0.x(), p1.y() - p0.y()   # 北向列
        j12, j22 = p2.x() - p0.x(), p2.y() - p0.y()   # 东向列
        det = j11 * j22 - j12 * j21
        if abs(det) < 1e-9:
            return
        dn = (j22 * dx - j12 * dy) / det
        de = (-j21 * dx + j11 * dy) / det
        self._view['cn'] -= dn    # 画面跟手: 鼠标右移则视野中心左移
        self._view['ce'] -= de

    # ---------- 视野与投影 ----------

    def _points(self):
        pts = list(self._track)
        if self._home is not None:
            pts.append((self._home[0], self._home[1], 0.0))
        pts.extend((n, e, a) for n, e, a in self._waypoints)
        return pts

    def _fit(self):
        """自动视野: 框住全部轨迹留边距, 返回视角参数 dict。"""
        pts = self._points() or [(0.0, 0.0, 0.0)]
        ns = [p[0] for p in pts]
        es = [p[1] for p in pts]
        als = [p[2] for p in pts]
        pad = 0.12
        span_n = max(max(ns) - min(ns), self.MIN_SPAN_M) * (1 + 2 * pad)
        span_e = max(max(es) - min(es), self.MIN_SPAN_M) * (1 + 2 * pad)
        alt_max = max(max(als), 5.0) * (1 + 2 * pad)
        diag = math.hypot(span_n, span_e, alt_max)
        return {
            'cn': (max(ns) + min(ns)) / 2,
            'ce': (max(es) + min(es)) / 2,
            'ca': alt_max / 2,          # 视角中心抬到高度带中部
            'yaw': 0.0,
            'pitch': self.PITCH0,
            'dist': max(diag * 1.6, 40.0),   # 相机到目标距离 (米)
            'zoom': 1.0,
        }

    def _projector(self, view):
        """构造投影函数: 世界 (north, east, alt) -> 屏幕像素 QPointF。

        相机绕目标轨道旋转 (yaw 偏航, pitch 俯仰), 距离 dist, 透视缩放。
        F (像素/米) 按视野自适应或用户 zoom 计算, 返回 project 函数。
        """
        cn, ce, ca = view['cn'], view['ce'], view['ca']
        yaw = math.radians(view['yaw'])
        pitch = math.radians(view['pitch'])
        cy_, sy_ = math.cos(yaw), math.sin(yaw)
        cp, sp = math.cos(pitch), math.sin(pitch)
        dist = view['dist']
        w, h = self.width(), self.height()

        def proj(n, e, a, f=1.0):
            dn, de, da = n - cn, e - ce, a - ca
            xr = de * cy_ - dn * sy_                 # 屏幕右方向
            zr = dn * cy_ + de * sy_                 # 视线前向深度分量
            y_up = zr * cp + da * sp                 # 屏幕上方向
            zc = da * cp - zr * sp                   # 靠近相机的深度分量
            s = f / max(dist - zc, dist * 0.15)      # 透视: 近大远小
            return QPointF(w / 2 + xr * s, h / 2 - y_up * s)

        # 求 F: 用 F=1 投影所有点, 按包围盒适配窗口 (留 10% 边距)
        scr = [proj(n, e, a) for n, e, a in self._points()] or \
              [QPointF(w / 2, h / 2)]
        xs = [q.x() for q in scr]
        ys = [q.y() for q in scr]
        bw = max(max(xs) - min(xs), 1e-3)
        bh = max(max(ys) - min(ys), 1e-3)
        f = view['zoom'] * 0.9 * min(w / bw, h / bh)
        return lambda n, e, a: proj(n, e, a, f)

    # ---------- 绘制 ----------

    def _grid_step(self):
        """米制网格步长: 1/2/5×10^n, 投影后格距落在 40~120px。"""
        pts = self._points()
        span = 20.0
        if pts:
            ns = [p[0] for p in pts]
            es = [p[1] for p in pts]
            span = max(max(ns) - min(ns), max(es) - min(es),
                       self.MIN_SPAN_M)
        step = 10.0 ** int(math.log10(max(span / 6, 1e-6)))
        for m in (5, 2, 1):
            if span / (step * m) <= 6:
                step *= m
                break
        return step

    def paintEvent(self, ev):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        w, h = self.width(), self.height()
        p.fillRect(0, 0, w, h, QColor('#f2f4f7'))

        pts = self._points()
        if not self._track and self._home is None and not self._waypoints:
            p.setPen(QColor('#999'))
            p.drawText(QRectF(0, 0, w, h), Qt.AlignCenter,
                       '待飞行数据...')
            p.end()
            return

        view = self._view or self._fit()
        proj = self._projector(view)
        step = self._grid_step()

        # 地面网格 (a=0 平面): 覆盖数据范围外扩 2×跨度, 线数封顶防卡顿
        p.setPen(QPen(QColor('#dde1e6'), 1))
        ns = [q[0] for q in pts]
        es = [q[1] for q in pts]
        ext = max(max(ns) - min(ns), max(es) - min(es),
                  self.MIN_SPAN_M) * 2.0
        n0 = math.floor((min(ns) - ext) / step) * step
        e0 = math.floor((min(es) - ext) / step) * step
        n1, e1 = max(ns) + ext, max(es) + ext
        n_lines = max(1, min(int((n1 - n0) / step) + 1, 80))
        e_lines = max(1, min(int((e1 - e0) / step) + 1, 80))
        for i in range(n_lines):
            n = n0 + i * step
            p.drawLine(proj(n, e0, 0.0), proj(n, e1, 0.0))
        for i in range(e_lines):
            e = e0 + i * step
            p.drawLine(proj(n0, e, 0.0), proj(n1, e, 0.0))

        # 网格步长标注 + 视角提示
        p.setPen(QColor('#aab2bb'))
        fnt = QFont()
        fnt.setPixelSize(10)
        p.setFont(fnt)
        p.drawText(QRectF(6, 4, 120, 14), Qt.AlignLeft, f'□ {step:g} m')

        # 轨迹折线 (末端延伸到平滑显示位置, 避免飞机图标脱离线头)
        if len(self._track) >= 2:
            poly = [proj(n, e, a) for n, e, a in self._track]
            if self._disp is not None:
                poly.append(proj(self._disp[0], self._disp[1],
                                 self._disp[2]))
            p.setPen(QPen(self.TRAIL, 2))
            p.drawPolyline(QPolygonF(poly))

        # 起飞点 H 标记 (地面)
        if self._home is not None:
            hp = proj(self._home[0], self._home[1], 0.0)
            p.setBrush(QColor('#666'))
            p.setPen(Qt.NoPen)
            p.drawRect(QRectF(hp.x() - 4, hp.y() - 4, 8, 8))
            p.setPen(QColor('white'))
            p.drawText(QRectF(hp.x() - 4, hp.y() - 4, 8, 8),
                       Qt.AlignCenter, 'H')

        # 航点序列: 虚线航线 (从飞机当前位置/轨迹末端起) + 编号圆点,
        # 下一个待飞航点橙色高亮; 飞行中已飞过的航点置灰
        if self._waypoints:
            start = None
            if self._disp is not None:
                start = proj(self._disp[0], self._disp[1], self._disp[2])
            elif self._track:
                start = proj(*self._track[-1])
            elif self._home is not None:
                start = proj(self._home[0], self._home[1], 0.0)
            route = ([start] if start is not None else []) + \
                    [proj(n, e, a) for n, e, a in self._waypoints]
            p.setPen(QPen(self.WP_LINE, 1, Qt.DashLine))
            if len(route) >= 2:
                p.drawPolyline(QPolygonF(route))
            done_cnt = self._route_done if self._flying else 0   # 执行节点进度回报 (set_route_progress)
            fnt2 = QFont()
            fnt2.setPixelSize(10)
            for i, wp in enumerate(self._waypoints):
                n, e, a = wp
                pt = proj(n, e, a)
                # 高度垂线 (航点离地时画出, 便于在 3D 视角下辨认高度)
                if a > 0.5:
                    p.setPen(QPen(self.WP_LINE, 1, Qt.DotLine))
                    p.drawLine(proj(n, e, 0.0), pt)
                color = self.WP_NEXT if i == done_cnt else self.WP_DOT
                if self._flying and i < done_cnt:
                    color = QColor('#aab2bb')
                p.setBrush(color)
                p.setPen(QPen(Qt.white, 1))
                r = 8 if i == done_cnt and not self._flying else 7
                p.drawEllipse(pt, r, r)
                p.setFont(fnt2)
                p.setPen(Qt.white)
                p.drawText(QRectF(pt.x() - r, pt.y() - r, 2 * r, 2 * r),
                           Qt.AlignCenter, str(i + 1))
                p.setPen(QColor('#555'))
                p.drawText(QRectF(pt.x() + r + 2, pt.y() - 7, 130, 14),
                           Qt.AlignLeft,
                           f'({n:.1f}, {e:.1f}, {a:.1f})')

        # 当前位置 (平滑显示值): 高度垂线 + 机头箭头 (屏幕系固定尺寸)
        if self._disp is not None:
            cur_n, cur_e, cur_a = self._disp[0], self._disp[1], self._disp[2]
        elif self._home is not None:
            cur_n, cur_e, cur_a = self._home[0], self._home[1], 0.0
        else:
            cur_n = cur_e = cur_a = 0.0
        if cur_a > 0.5:
            base = proj(cur_n, cur_e, 0.0)
            top = proj(cur_n, cur_e, cur_a)
            p.setPen(QPen(self.STEM, 1, Qt.DashLine))
            p.drawLine(base, top)
            p.setPen(QColor(self.STEM))
            p.drawText(QRectF(top.x() + 6, top.y() - 8, 80, 14),
                       Qt.AlignLeft, f'{cur_a:.1f} m')
        # 机头箭头: 屏幕系固定尺寸 (取航向的屏幕投影角), 不随缩放变化
        hdg = self._disp[3] if self._disp else 0.0
        hr = math.radians(hdg)
        dn, de = math.cos(hr), math.sin(hr)
        cur = proj(cur_n, cur_e, cur_a)
        nxt = proj(cur_n + dn, cur_e + de, cur_a)
        ang = math.degrees(math.atan2(nxt.y() - cur.y(),
                                      nxt.x() - cur.x()))
        p.save()
        p.translate(cur)
        p.rotate(ang)
        p.setBrush(self.ARROW)
        p.setPen(Qt.NoPen)
        p.drawPolygon(QPolygonF([
            QPointF(10, 0), QPointF(-7, 6), QPointF(-3, 0), QPointF(-7, -6)]))
        p.restore()
        p.end()

#!/usr/bin/env python3
"""飞行地图 —— 3D 轨道航线视图。

数据与遥测条同源: VehicleController 0.5s 心跳采样 AirSim kinematics
(NED 米, 相对出生点), 飞行中记录轨迹点 (含高度)。显示: 地面米制网格 +
轨迹折线 + 当前位置机头箭头 + 起飞点 H 标记 + 高度垂线, 透视投影渲染。

交互: 左键拖动绕目标旋转 (偏航/俯仰), 中键拖动平移视角 (画面跟随
鼠标走, 按屏幕位移反解地面平移量), 滚轮缩放, 右键复位。
未交互时视野自动框住全部轨迹 (跟随飞行); 一旦旋转/缩放/平移即冻结
视角, 右键复位恢复自动跟随。网格步长取 1/2/5×10^n 米。
"""
import math

from PyQt5.QtCore import QPointF, QRectF, Qt
from PyQt5.QtGui import QColor, QFont, QPainter, QPen, QPolygonF
from PyQt5.QtWidgets import QSizePolicy, QWidget


class MapView(QWidget):
    """3D 航线地图: update_state 喂入轨迹 (数据 0.5s 一拍), 直接重绘。

    轨迹点格式 (north, east, alt) 米; alt 为相对起飞点高度 (0=地面)。
    显示平滑: 界面 33ms 轮询喂入, 当前位置/航向对最新采样点做指数趋近
    插值 (k=0.35), 飞机图标连续滑动而非每 0.5s 跳一下; 轨迹末端同步
    延伸到显示位置。
    """

    MIN_SPAN_M = 20.0        # 视野最小水平跨度 (米), 刚起飞不满屏狂放
    PITCH0 = 0.0             # 默认俯仰角 (度, 0=正俯视) —— 默认俯视图,
                             # 左键上下拖动可调 3D 视角, 右键复位回俯视
    SMOOTH_K = 0.35          # 每拍 (33ms) 向最新采样点趋近的比例
    TRAIL = QColor('#1a73e8')
    ARROW = QColor('#2d8a3e')
    STEM = QColor('#e8710a')

    def __init__(self, parent=None):
        super().__init__(parent)
        self._track = []     # [(north, east, alt), ...] 米 (NED, 相对出生点)
        self._home = None    # 起飞点 (north, east), 高度恒 0
        self._view = None    # 用户视角 (dict), None=自动框住全部轨迹
        self._drag_pos = None
        self._drag_mode = None   # 'orbit'=左键旋转, 'pan'=中键平移
        self._disp = None    # 显示位置平滑插值 [n, e, alt, hdg]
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
            self._drag_mode = 'orbit'
            ev.accept()
        elif ev.button() == Qt.MiddleButton:
            self._drag_pos = ev.pos()
            self._drag_mode = 'pan'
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
        if ev.button() in (Qt.LeftButton, Qt.MiddleButton):
            self._drag_pos = None
            self._drag_mode = None
            ev.accept()
        else:
            ev.ignore()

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
        if not self._track and self._home is None:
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

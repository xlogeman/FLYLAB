"""外设挂架状态展示与分离按钮。"""
from PyQt5.QtCore import Qt, pyqtSlot
from PyQt5.QtWidgets import (QFrame, QGroupBox, QHBoxLayout, QLabel,
                             QPushButton, QSizePolicy, QVBoxLayout, QWidget)

from .control_styles import CONTROL_BUTTON, bold_panel_title
from .payload_service import PayloadService

# 槽位名中文化显示 (未知名称回退原始名, 兜底 BeimingSim 新增槽位)
_SLOT_NAME_ZH = {'socket_left': '左侧', 'socket_right': '右侧'}


class _DeviceLabel(QLabel):
    """名称只占剩余宽度，完整名称和挂载状态可悬停查看。"""

    def __init__(self):
        super().__init__()
        self._name = ''
        self.setTextFormat(Qt.PlainText)
        self.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        self.setStyleSheet('font-size: 11px;')

    def set_name(self, name):
        self._name = name
        text = self.fontMetrics().elidedText(name, Qt.ElideRight, self.contentsRect().width())
        if text != self.text():
            self.setText(text)

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self.set_name(self._name)


class PayloadPanel(QGroupBox):
    """每个槽位顶部显示一行摘要，下方预留设备操作区。"""

    def __init__(self, log, host, port, parent=None):
        super().__init__('外设信息', parent)
        bold_panel_title(self)
        self._lay = QVBoxLayout(self)
        self._lay.setContentsMargins(6, 4, 6, 6)   # 同 云台/手动遥控 分组框
        self._lay.setSpacing(4)
        # 挂架左/右槽位块建面板即常驻 (RPC 未连通时数据行以 '--' 占位)
        self._slot_names = ['socket_left', 'socket_right']
        self._blocks = []            # 槽位容器 (槽位数/名变化时重建)
        self._btns = []              # 每槽位分离按钮 (随块重建, 初始禁用)
        self._detach_inflight = set()  # 在途分离槽位名 (防连点, 仅 GUI 线程更新)
        self._seps = []              # 槽位块之间的横向分隔线 (随块重建)
        self._build_blocks()
        self._on_status(None)

        self._service = PayloadService(log, host, port, self)
        self._service.status.connect(self._on_status)
        self._service.finished.connect(self._on_finished)
        self._service.start()

    def stop(self):
        self._service.stop()

    @pyqtSlot(str)
    def _on_finished(self, name):
        self._detach_inflight.discard(name)

    # ---------- GUI 线程刷新 ----------

    def _name_zh(self, i):
        raw = self._slot_names[i]
        return _SLOT_NAME_ZH.get(raw, raw)

    def _build_blocks(self):
        for blk in self._blocks:
            self._lay.removeWidget(blk)
            blk.deleteLater()
        for sep in self._seps:
            self._lay.removeWidget(sep)
            sep.deleteLater()
        self._blocks = []
        self._btns = []
        self._labels = []
        self._seps = []
        for i in range(len(self._slot_names)):
            if i > 0:
                sep = QFrame()
                sep.setFrameShape(QFrame.HLine)
                sep.setFrameShadow(QFrame.Sunken)
                sep.setStyleSheet('color: #ccc;')
                self._lay.addWidget(sep)
                self._seps.append(sep)
            box = QWidget()
            v = QVBoxLayout(box)
            v.setContentsMargins(0, 0, 0, 0)
            h = QHBoxLayout()
            h.setSpacing(10)
            side = QLabel(self._name_zh(i))
            side.setStyleSheet('font-size: 11px; font-weight: bold;')
            status = QLabel()
            device = _DeviceLabel()
            h.addWidget(side)
            h.addWidget(status)
            h.addWidget(device, 1)
            btn = QPushButton('分离')
            # 鼠标点击不抢焦点，避免禁用后焦点跳到另一侧；保留 Tab 导航。
            btn.setFocusPolicy(Qt.TabFocus)
            btn.setToolTip(f'分离{self._name_zh(i)}槽位外设')
            btn.setStyleSheet(CONTROL_BUTTON + 'QPushButton { padding: 2px 8px; }')
            btn.setEnabled(False)   # 未连通/未挂载前禁用, 由 _on_status 同步
            btn.clicked.connect(lambda _, i=i: self._on_detach(i))
            v.addLayout(h)
            v.addStretch(1)
            v.addWidget(btn, 0, Qt.AlignRight | Qt.AlignBottom)
            self._lay.addWidget(box, 1)
            self._blocks.append(box)
            self._labels.append((status, device))
            self._btns.append(btn)

    @pyqtSlot(object)
    def _on_status(self, slots):
        if slots is not None:
            names = [str(s.get('name', '--')) for s in slots]
            if names != self._slot_names:   # 槽位数/名变化时重建块
                self._slot_names = names
                self._build_blocks()
        for i, (status, device) in enumerate(self._labels):
            slot = slots[i] if slots is not None else None
            mounted = bool(slot and slot.get('mounted'))
            self._btns[i].setEnabled(mounted and self._slot_names[i] not in self._detach_inflight)
            if mounted:
                mark, color = '●', '#4caf50'
                name = slot.get('display_name') or slot.get('asset') or '已挂载'
                tip = f'已挂载 · {name}'
            else:
                mark, color = ('○ 空挂' if slot is not None else '-- 离线'), '#999'
                name = ''
                tip = '空挂' if slot is not None else '离线'
            if status.text() != mark:
                status.setText(mark)
                status.setStyleSheet(f'color: {color}; font-size: 11px;')
            device.set_name(name)
            if device.toolTip() != tip:
                status.setToolTip(tip)
                device.setToolTip(tip)

    # ---------- 分离 (GUI 线程入口 + 一次性 RPC 线程) ----------

    def _on_detach(self, i):
        name = self._slot_names[i]
        if name not in self._detach_inflight:
            self._detach_inflight.add(name)
            self._btns[i].setEnabled(False)
            self._service.detach(name)

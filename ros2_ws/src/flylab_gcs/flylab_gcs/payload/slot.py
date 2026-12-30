"""单个挂架槽位，负责公共信息、设备实例切换与分离入口。"""
from PyQt5.QtCore import Qt, pyqtSignal
from PyQt5.QtWidgets import (QBoxLayout, QHBoxLayout, QLabel, QPushButton, QSizePolicy,
                             QVBoxLayout, QWidget)

from ..control_styles import CONTROL_BUTTON
from .registry import resolve_panel
from .subscriptions import needs_properties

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


class PayloadSlotWidget(QWidget):
    properties_requested = pyqtSignal(str, dict)
    detach_requested = pyqtSignal(str)

    def __init__(self, name, parent):
        super().__init__(parent)
        self.name = name
        self.device = None
        self._identity = None
        self._layout = QVBoxLayout(self)
        self._layout.setContentsMargins(0, 0, 0, 0)
        header = QHBoxLayout()
        header.setSpacing(16)
        side = QLabel(_SLOT_NAME_ZH.get(name, name))
        side.setTextFormat(Qt.PlainText)
        side.setStyleSheet('font-size: 11px; font-weight: bold;')
        self.status = QLabel()
        self.label = _DeviceLabel()
        header.addWidget(side)
        header.addWidget(self.status)
        header.addWidget(self.label, 1)
        self._layout.addLayout(header)
        self.body = QVBoxLayout()
        self._layout.addLayout(self.body, 1)
        self.body.addStretch(1)

        self.footer = QHBoxLayout()
        self.footer.addStretch(1)
        self.detach_button = QPushButton('分离')
        self.detach_button.setFocusPolicy(Qt.TabFocus)
        self.detach_button.setToolTip(f'分离{side.text()}槽位外设')
        self.detach_button.setStyleSheet(CONTROL_BUTTON + 'QPushButton { padding: 2px 8px; }')
        self.detach_button.clicked.connect(self._request_detach)
        self.footer.addWidget(self.detach_button, 0, Qt.AlignRight | Qt.AlignBottom)
        self.body.addLayout(self.footer)
        self.refresh(None)

    def _request_detach(self):
        self.detach_button.setEnabled(False)
        self.detach_requested.emit(self.name)

    def clear_device(self):
        if self.device is None:
            return
        self.device.dispose()
        for layout, widget in ((self.body, self.device), (self.footer, self.device.action_bar)):
            layout.removeWidget(widget)
            widget.hide()
            widget.deleteLater()
        self.body.setDirection(QBoxLayout.TopToBottom)
        self.body.setStretch(0, 1)
        self.body.setSpacing(-1)
        self.detach_button.setStyleSheet(CONTROL_BUTTON + 'QPushButton { padding: 2px 8px; }')
        self.footer.setDirection(QBoxLayout.LeftToRight)
        self.device = None
        self._identity = None

    def _sync_device(self, slot, min_revision):
        # 旧设备可能没有实例 ID，此时用资产名辅助识别。
        identity = (slot.get('instance_id') or slot.get('asset'),
                    slot.get('device_id'), slot.get('type'))
        if identity != self._identity:
            self.clear_device()
            self.device = resolve_panel(slot)(self)
            instance = slot.get('instance_id')
            if instance:
                self.device.properties_requested.connect(
                    lambda changes: self.properties_requested.emit(instance, changes))
            self._identity = identity
            if self.device.actions_on_right:
                self.body.setDirection(QBoxLayout.LeftToRight)
                self.body.setStretch(0, 0)
                self.body.setSpacing(2)
                self.detach_button.setStyleSheet(CONTROL_BUTTON + 'QPushButton { padding: 2px 3px; }')
                self.footer.setDirection(QBoxLayout.TopToBottom)
                self.body.insertWidget(1, self.device, 1)
                self.footer.insertWidget(1, self.device.action_bar)
            else:
                self.body.insertWidget(0, self.device)
                self.footer.insertWidget(0, self.device.action_bar)
        if needs_properties(slot):
            # 只跳过该实例过期的属性，挂载、分离和设备状态始终更新。
            if slot.get('_revision', 0) >= min_revision:
                self.device.update_properties(slot.get('_properties'), slot.get('_capabilities'))
        else:
            self.device.set_online(True)
        self.device.update_status(slot)
        # 空布局不占行高或间距，默认面板保持原来的紧凑布局。
        self.device.setVisible(bool(self.device.content.count()))
        self.device.action_bar.setVisible(bool(self.device.actions.count()))

    def refresh(self, slot, pending=False, *, min_revision=0):
        mounted = bool(slot and slot.get('mounted'))
        self.detach_button.setEnabled(mounted and not pending)
        if mounted:
            self._sync_device(slot, min_revision)
            mark, color = '●', '#4caf50'
            name = slot.get('display_name') or slot.get('asset') or '已挂载'
            tip = f'已挂载 · {name}'
        else:
            if slot is not None:
                self.clear_device()
            elif self.device is not None:
                self.device.set_online(False)
            mark, color = ('○' if slot is not None else '--'), '#999'
            name = tip = '空挂' if slot is not None else '离线'
        if self.status.text() != mark:
            self.status.setText(mark)
            self.status.setStyleSheet(f'color: {color}; font-size: 11px;')
            self.label.setStyleSheet('font-size: 11px;' if mounted else
                                     'font-size: 11px; color: #999;')
        self.label.set_name(name)
        if self.label.toolTip() != tip:
            self.status.setToolTip(tip)
            self.label.setToolTip(tip)

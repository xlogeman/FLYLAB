"""按槽位名分发状态，保留未发生变化的控件。"""
from PyQt5.QtCore import pyqtSlot
from PyQt5.QtWidgets import QFrame, QGroupBox, QVBoxLayout

from ..control_styles import bold_panel_title
from .slot import PayloadSlotWidget


class PayloadPanel(QGroupBox):
    def __init__(self, log, host, port, parent=None, *, service=None):
        super().__init__('外设信息', parent)
        bold_panel_title(self)
        self._lay = QVBoxLayout(self)
        self._lay.setContentsMargins(6, 4, 6, 6)
        self._lay.setSpacing(4)
        self._slots = {}
        # 分离按槽位名寻址，槽位临时消失再出现时也要防止重复请求。
        self._pending = set()
        self._stopped = False
        self._revisions = {}
        self._sync_slots(['socket_left', 'socket_right'])
        if service is None:
            from .service import PayloadService
            service = PayloadService(log, host, port, self)
        self._service = service
        service.status.connect(self._on_status)
        service.finished.connect(self._on_finished)
        service.action_finished.connect(self._on_action_finished)
        service.start()

    def stop(self):
        if self._stopped:
            return
        self._stopped = True
        self._service.stop()
        for widget in self._slots.values():
            widget.setEnabled(False)
            widget.clear_device()

    def _sync_slots(self, names):
        if list(self._slots) == names:
            return
        while self._lay.count():
            widget = self._lay.takeAt(0).widget()
            if isinstance(widget, QFrame):
                widget.hide()
                widget.deleteLater()
        old, self._slots = self._slots, {}
        for name in names:
            if self._slots:
                sep = QFrame()
                sep.setFrameShape(QFrame.HLine)
                sep.setFrameShadow(QFrame.Sunken)
                sep.setStyleSheet('color: #ccc;')
                self._lay.addWidget(sep)
            widget = old.pop(name, None)
            if widget is None:
                widget = PayloadSlotWidget(name, self)
                widget.properties_requested.connect(self._write)
                widget.action_requested.connect(self._on_action)
                widget.detach_requested.connect(self._on_detach)
            self._slots[name] = widget
            self._lay.addWidget(widget, 1)
        for widget in old.values():
            widget.clear_device()
            widget.hide()
            widget.deleteLater()

    def _write(self, instance, changes):
        if not self._stopped:
            revision = self._revisions.get(instance, 0) + 1
            self._revisions[instance] = revision
            self._service.write_properties(instance, changes, revision)

    def _on_action(self, instance, action, params):
        # 在途按钮的禁用与释放由设备面板自理，这里只做停止后的拦截。
        if not self._stopped:
            self._service.execute_action(instance, action, params)

    @pyqtSlot(object)
    def _on_status(self, slots):
        if self._stopped:
            return
        if slots is not None:
            mounted = {s.get('instance_id') for s in slots if s.get('mounted')}
            for instance in self._revisions.keys() - mounted:
                del self._revisions[instance]
            by_name = {slot['name']: slot for slot in slots}
            self._sync_slots(list(by_name))
        for name, widget in self._slots.items():
            slot = None if slots is None else by_name[name]
            revision = self._revisions.get(slot.get('instance_id'), 0) if slot else 0
            widget.refresh(slot, name in self._pending, min_revision=revision)

    @pyqtSlot(str)
    def _on_detach(self, name):
        if not self._stopped and name not in self._pending:
            self._pending.add(name)
            self._service.detach(name)

    @pyqtSlot(str)
    def _on_finished(self, name):
        # 请求结束不代表仍挂载，等下一帧在线快照再决定能否分离。
        self._pending.discard(name)

    @pyqtSlot(str, str)
    def _on_action_finished(self, instance, action):
        if not self._stopped:
            for widget in self._slots.values():
                widget.on_action_finished(instance, action)

"""外设挂架状态展示与分离按钮。"""
from PyQt5.QtCore import pyqtSlot
from PyQt5.QtWidgets import (QFrame, QGroupBox, QHBoxLayout, QLabel,
                             QPushButton, QVBoxLayout, QWidget)

from .payload_service import PayloadService

# 行文案: (挂载态前缀, 状态字, 颜色)
_ROW_MOUNTED = ('●', '已挂载', '#4caf50')
_ROW_EMPTY = ('○', '空挂', '#999')

# 槽位名中文化显示 (未知名称回退原始名, 兜底 BeimingSim 新增槽位)
_SLOT_NAME_ZH = {'socket_left': '左侧', 'socket_right': '右侧'}


class PayloadPanel(QGroupBox):
    """外设挂载面板: 每槽位一块 (左信息竖排 槽位名/状态/设备资产+质量,
    右侧分离按钮)。"""

    def __init__(self, log, host, port, parent=None):
        super().__init__('外设信息', parent)
        self._lay = QVBoxLayout(self)
        self._lay.setContentsMargins(6, 4, 6, 6)   # 同 云台/手动遥控 分组框
        self._lay.setSpacing(6)
        # 挂架左/右槽位块建面板即常驻 (RPC 未连通时数据行以 '--' 占位)
        self._slot_names = ['socket_left', 'socket_right']
        self._blocks = []            # 槽位竖排块 (槽位数/名变化时重建)
        self._btns = []              # 每槽位分离按钮 (随块重建, 初始禁用)
        self._detach_inflight = set()  # 在途分离槽位名 (防连点, 仅 GUI 线程更新)
        self._seps = []              # 槽位块之间的横向分隔线 (随块重建)
        self._build_blocks()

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
        # 重建槽位块: 左侧竖排信息 (槽位名/状态/设备资产+质量) + 右侧分离
        # 按钮; 块间夹横向分隔线, 最后一块后不加。槽位名文本与加重样式在
        # 建块时一次性设置
        for blk in self._blocks:
            self._lay.removeWidget(blk)
            blk.deleteLater()
        for sep in self._seps:
            self._lay.removeWidget(sep)
            sep.deleteLater()
        self._blocks = []
        self._btns = []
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
            h = QHBoxLayout(box)
            h.setContentsMargins(0, 0, 0, 0)
            h.setSpacing(6)
            v = QVBoxLayout()
            v.setSpacing(1)
            labs = []
            for j in range(3):
                lab = QLabel('')
                lab.setStyleSheet('font-size: 11px;')
                lab.setWordWrap(True)
                v.addWidget(lab)
                labs.append(lab)
            labs[0].setText(self._name_zh(i))
            labs[0].setStyleSheet('font-size: 11px; font-weight: bold;')
            v.addStretch(1)   # 块内弹性空白: 文本聚在块顶不随拉伸散开
            btn = QPushButton('分离')
            btn.setToolTip(f'分离{self._name_zh(i)}槽位外设')
            btn.setStyleSheet(
                'QPushButton { font-size: 11px; padding: 2px 8px; '
                'border: 1px solid #bbb; border-radius: 4px; '
                'background: #f6f6f6; }'
                'QPushButton:hover { background: #e8e8e8; }'
                'QPushButton:disabled { color: #aaa; background: #eee; }')
            btn.setEnabled(False)   # 未连通/未挂载前禁用, 由 _on_status 同步
            btn.clicked.connect(lambda _, i=i: self._on_detach(i))
            h.addLayout(v, 1)   # 信息区吃满剩余宽度, 按钮保持固有宽
            h.addWidget(btn)
            # 各块等 stretch 平分工作区高度 (文本行数不同也不偏袒)
            self._lay.addWidget(box, 1)
            self._blocks.append(labs)
            self._btns.append(btn)

    @pyqtSlot(object)
    def _on_status(self, slots):
        if slots is not None:
            names = [str(s.get('name', '--')) for s in slots]
            if names != self._slot_names:   # 槽位数/名变化时重建块
                self._slot_names = names
                self._build_blocks()
        # RPC 离线 (slots=None): 槽位块常驻, 状态/资产行以 '--' 占位
        for i, row in enumerate(self._blocks):
            slot = slots[i] if slots is not None and i < len(slots) else None
            # 分离按钮: 仅在线、该槽位已挂载且无在途分离时可点 (点击瞬间
            # 的禁用由此处轮询恢复, 服务端卸下或在途未归前保持禁用)
            self._btns[i].setEnabled(
                slot is not None and bool(slot.get('mounted'))
                and self._slot_names[i] not in self._detach_inflight)
            if slot is None:
                texts = (self._name_zh(i), '--', '--')
                styles = (None, 'color: #999; font-size: 11px;',
                          'color: #999; font-size: 11px;')
            else:
                mounted = bool(slot.get('mounted'))
                mark, word, color = (_ROW_MOUNTED if mounted else _ROW_EMPTY)
                disp = slot.get('display_name') or slot.get('asset') or '--'
                mass = slot.get('mass') or 0.0
                texts = (self._name_zh(i), f'{mark} {word}',
                         f'{disp} ({mass:.1f}kg)' if mounted else '--')
                dev_style = ('' if mounted else 'color: #999; ') + 'font-size: 11px;'
                styles = (None, f'color: {color}; font-size: 11px;',
                          dev_style)
            # 文本去重刷新避免重绘闪动; 文本不变则挂载态/离线态也未变,
            # 样式随之同条件更新 (槽位名样式已在建块时设置)
            for j, (lab, text) in enumerate(zip(row, texts)):
                if lab.text() != text:
                    lab.setText(text)
                    if styles[j]:
                        lab.setStyleSheet(styles[j])

    # ---------- 分离 (GUI 线程入口 + 一次性 RPC 线程) ----------

    def _on_detach(self, i):
        name = self._slot_names[i]
        if name not in self._detach_inflight:
            self._detach_inflight.add(name)
            self._btns[i].setEnabled(False)
            self._service.detach(name)

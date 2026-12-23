#!/usr/bin/env python3
"""右栏"外设信息"面板 —— QGroupBox 只读显示当前挂载槽位状态 (标题/灰色
边框样式与 算法信息/手动遥控 一致)。

数据源: BeimingSim 侧 simGetPayloadStatus RPC (Python SDK 封装见
Cosys-AirSim client.py 的 BEIMING patch), JSON 契约 (见 BeimingSim
BeimingPayload.h BuildSlotStatusJson):
  {"vehicle": .., "slots": [{"name", "mounted", "asset", "mass", "dropped"}]}

线程模型: 独立守护线程 1s 一拍轮询 (与飞行控制/抓图 RPC 会话互不拖累,
客户端短超时 2s 快速失败), 经 Qt 信号投递到 GUI 线程刷新; RPC 断连时
整板显示离线, 连通后自动恢复。槽位行数随 slots 数量重建, 文本去重刷新。
注意: mounted=false 统一涵盖"未配置"与"已抛投/卸下" (槽位恒挂接,
空挂即无网格体); dropped 为兼容保留字段恒为 false。
"""
import json
import threading
import time

from PyQt5.QtCore import Qt, pyqtSignal
from PyQt5.QtWidgets import QFrame, QGroupBox, QLabel, QVBoxLayout, QWidget

try:
    import cosysairsim as airsim
except ImportError:
    import sys
    sys.path.insert(0, '/root/flylab/Cosys-AirSim/PythonClient')
    import cosysairsim as airsim

VEHICLE = 'PX4'          # 与 vehicle_control 同一目标机
POLL_INTERVAL = 1.0      # 轮询周期 (s)
RPC_TIMEOUT = 2.0        # 客户端短超时, 断连快速失败

# 行文案: (挂载态前缀, 状态字, 颜色)
_ROW_MOUNTED = ('●', '已挂载', '#4caf50')
_ROW_EMPTY = ('○', '空挂', '#999')


class PayloadPanel(QGroupBox):
    """外设挂载面板: 每槽位一个竖排块 (槽位名/状态/设备资产+质量 自上而下)。"""

    _status_ready = pyqtSignal(object)   # slots 列表 (dict); None = RPC 离线

    def __init__(self, log, host, port, parent=None):
        super().__init__('外设信息', parent)
        self.log = log
        self.host, self.port = host, int(port)
        self._running = True

        self._lay = QVBoxLayout(self)
        self._lay.setContentsMargins(6, 4, 6, 6)   # 同 云台/手动遥控 分组框
        self._lay.setSpacing(6)
        self._blocks = []            # 槽位竖排块 QWidget (数量随 slots 重建)
        self._seps = []              # 槽位块之间的横向分隔线 (随块重建)
        self._offline = QLabel('— (RPC 未连通)')
        self._offline.setStyleSheet('color: #999; font-size: 11px;')
        self._offline.setWordWrap(True)
        self._lay.addWidget(self._offline)

        self._status_ready.connect(self._on_status)
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    # ---------- 工作线程 (1s 一拍轮询) ----------

    def _run(self):
        client = None
        last_ok = False   # 连通状态去重日志
        while self._running:
            t0 = time.monotonic()
            try:
                if client is None:
                    client = airsim.MultirotorClient(
                        ip=self.host, port=self.port, timeout_value=RPC_TIMEOUT)
                raw = client.simGetPayloadStatus(VEHICLE)
                slots = json.loads(raw).get('slots', [])
                self._status_ready.emit(slots)
                if not last_ok:
                    last_ok = True
                    self.log.info(f'外设面板: 已连接 AirSim '
                                  f'{self.host}:{self.port}')
            except Exception:
                client = None
                self._status_ready.emit(None)
                if last_ok:
                    last_ok = False
                    self.log.warning('外设面板: AirSim 连接断开, 显示离线')
            time.sleep(max(0.0, POLL_INTERVAL - (time.monotonic() - t0)))

    def stop(self):
        self._running = False

    # ---------- GUI 线程刷新 ----------

    def _on_status(self, slots):
        offline = slots is None
        self._offline.setVisible(offline)
        if offline:
            return
        # 槽位数变化时重建竖排块 (块间夹横向分隔线), 否则原地更新文本
        # (去重避免重绘闪动)
        if len(self._blocks) != len(slots):
            for blk in self._blocks:
                self._lay.removeWidget(blk)
                blk.deleteLater()
            for sep in self._seps:
                self._lay.removeWidget(sep)
                sep.deleteLater()
            self._blocks = []
            self._seps = []
            for i in range(len(slots)):
                if i > 0:   # 上下槽位块之间加横向分隔线 (最后一块后不加)
                    sep = QFrame()
                    sep.setFrameShape(QFrame.HLine)
                    sep.setFrameShadow(QFrame.Sunken)
                    sep.setStyleSheet('color: #ccc;')
                    self._lay.addWidget(sep)
                    self._seps.append(sep)
                box = QWidget()
                v = QVBoxLayout(box)
                v.setContentsMargins(0, 0, 0, 0)
                v.setSpacing(1)
                labs = []
                for j in range(3):
                    lab = QLabel('')
                    lab.setStyleSheet('font-size: 11px;')
                    lab.setWordWrap(True)
                    v.addWidget(lab)
                    labs.append(lab)
                labs[0].setStyleSheet('font-size: 11px; font-weight: bold;')
                v.addStretch(1)   # 块内弹性空白: 文本聚在块顶不随拉伸散开
                # 各块等 stretch 平分工作区高度 (文本行数不同也不偏袒)
                self._lay.addWidget(box, 1)
                self._blocks.append(labs)
        for row, slot in zip(self._blocks, slots):
            mounted = bool(slot.get('mounted'))
            mark, word, color = (_ROW_MOUNTED if mounted else _ROW_EMPTY)
            asset = slot.get('asset') or '--'
            mass = slot.get('mass') or 0.0
            texts = (
                str(slot.get('name', '--')),
                f'{mark} {word}',
                f'{asset} ({mass:.1f}kg)' if mounted else '--',
            )
            # 文本去重刷新避免重绘闪动; 挂载态不变则样式不变, 故样式与
            # 文本同条件更新 (槽位名加重已在建块时一次性设置)
            for j, (lab, text) in enumerate(zip(row, texts)):
                if lab.text() != text:
                    lab.setText(text)
                    if j == 1:
                        lab.setStyleSheet(f'color: {color}; font-size: 11px;')
                    elif j == 2:
                        lab.setStyleSheet('font-size: 11px;' if mounted
                                          else 'color: #999; font-size: 11px;')

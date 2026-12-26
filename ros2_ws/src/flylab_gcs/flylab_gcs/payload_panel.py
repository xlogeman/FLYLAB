#!/usr/bin/env python3
"""右栏"外设信息"面板 —— QGroupBox 显示当前挂载槽位状态并提供分离按钮
(标题/灰色边框样式与 算法信息/手动遥控 一致)。

数据源: BeimingSim 侧 simGetPayloadStatus RPC (Python SDK 封装见
Cosys-AirSim client.py 的 BEIMING patch), JSON 契约 (见 BeimingSim
BeimingPayload.h BuildSlotStatusJson):
  {"vehicle": .., "slots": [{"name", "mounted", "asset", "mass", "dropped", "type", "device_id", "display_name", "instance_id", "state"}]}

显示样式: 槽位名单恒定, 换挂设备只体现为 asset 变化, 故设备行样式按
asset 网格体名查 _DEV_PROFILES 样式表 (前缀匹配), 未命中回退
_DEV_GENERIC; 反馈的 mounted/asset 变化时每拍就地换样式, 布局与槽位
结构不动。新设备样式在表加条目即可; 服务端 BuildSlotStatusJson 已
增补 type 字段 (payload_protocol 透传), 查表键切换 type 预留未做。

线程模型: 独立守护线程 1s 一拍轮询 (与飞行控制/抓图 RPC 会话互不拖累,
客户端短超时 2s 快速失败), 经 Qt 信号投递到 GUI 线程刷新; RPC 断连时
槽位块常驻, 状态/资产行以 '--' 占位, 连通后自动恢复。挂架左/右槽位块
建面板即常驻 (左信息右分离按钮), slots 名单与默认不一致时重建, 文本
去重刷新。分离按钮仅在线且该槽位已挂载时可点, 点击另起一次性线程发
simDetachPayload (独立客户端, 不与轮询线程共享 RPC 会话)。
注意: mounted=false 统一涵盖"未配置"与"已分离/卸下" (槽位恒挂接,
空挂即无网格体); dropped 为兼容保留字段恒为 false。
"""
import threading
import time

from PyQt5.QtCore import pyqtSignal
from PyQt5.QtWidgets import (QFrame, QGroupBox, QHBoxLayout, QLabel,
                             QPushButton, QVBoxLayout, QWidget)

try:
    import cosysairsim as airsim
except ImportError:
    import sys
    sys.path.insert(0, '/root/flylab/Cosys-AirSim/PythonClient')
    import cosysairsim as airsim

from .payload_protocol import parse_payload_slots

VEHICLE = 'PX4'          # 与 vehicle_control 同一目标机
POLL_INTERVAL = 1.0      # 轮询周期 (s)
RPC_TIMEOUT = 2.0        # 客户端短超时, 断连快速失败

# 行文案: (挂载态前缀, 状态字, 颜色)
_ROW_MOUNTED = ('●', '已挂载', '#4caf50')
_ROW_EMPTY = ('○', '空挂', '#999')

# 槽位名中文化显示 (未知名称回退原始名, 兜底 BeimingSim 新增槽位)
_SLOT_NAME_ZH = {'socket_left': '左侧', 'socket_right': '右侧'}

# 设备样式表: asset 网格体名前缀 → {'label': 设备显示名 (覆盖 asset 原名),
# 'icon': 行首图标, 'color': 主题色}。槽位不变, 换挂设备只变 asset, 故
# 样式按 asset 判定、_on_status 每拍就地套用; 未命中回退 _DEV_GENERIC
# (显示 asset 原名, 不加图标, 默认前景色)。新设备在此加一行, 布局与
# 刷新逻辑不动。服务端已增补 type 字段, 查表键应切换 type (asset
# 前缀仅作过渡判定方案)。
_DEV_PROFILES = (
    # 示例: ('BP_Warhead', {'label': '弹头', 'icon': '▾', 'color': '#f44336'}),
)
_DEV_GENERIC = {'label': '', 'icon': '', 'color': '#999'}


def _dev_profile(asset):
    """按 asset 名前缀查设备样式, 未命中回退 _DEV_GENERIC。"""
    if asset:
        for prefix, prof in _DEV_PROFILES:
            if asset.startswith(prefix):
                return prof
    return _DEV_GENERIC


class PayloadPanel(QGroupBox):
    """外设挂载面板: 每槽位一块 (左信息竖排 槽位名/状态/设备资产+质量,
    右侧分离按钮)。"""

    _status_ready = pyqtSignal(object)   # slots 列表 (dict); None = RPC 离线

    def __init__(self, log, host, port, parent=None):
        super().__init__('外设信息', parent)
        self.log = log
        self.host, self.port = host, int(port)
        self._running = True

        self._lay = QVBoxLayout(self)
        self._lay.setContentsMargins(6, 4, 6, 6)   # 同 云台/手动遥控 分组框
        self._lay.setSpacing(6)
        # 挂架左/右槽位块建面板即常驻 (RPC 未连通时数据行以 '--' 占位)
        self._slot_names = ['socket_left', 'socket_right']
        self._blocks = []            # 槽位竖排块 (槽位数/名变化时重建)
        self._btns = []              # 每槽位分离按钮 (随块重建, 初始禁用)
        self._detach_inflight = set()  # 在途分离槽位名 (防连点, GUI/工作线程共用)
        self._seps = []              # 槽位块之间的横向分隔线 (随块重建)
        self._build_blocks()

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
                slots = parse_payload_slots(raw)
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
                    self.log.warning('外设面板: AirSim 连接断开, 数据行显示 --')
            time.sleep(max(0.0, POLL_INTERVAL - (time.monotonic() - t0)))

    def stop(self):
        self._running = False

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
                asset = slot.get('asset') or ''
                prof = _dev_profile(asset)
                # 设备行文本 = 图标 + 样式名 (命中表则覆盖 asset 原名),
                # 空资产显 '--'; asset 变化时文本随之变, 去重刷新连同样式
                # 一并就地更新, 布局不重建
                disp = f"{prof['icon']} {prof['label'] or asset or '--'}".strip()
                mass = slot.get('mass') or 0.0
                texts = (self._name_zh(i), f'{mark} {word}',
                         f'{disp} ({mass:.1f}kg)' if mounted else '--')
                if mounted:
                    # 命中设备样式表用主题色, 否则默认前景色
                    dev_style = (('color: %s;' % prof['color'])
                                 if prof['label'] else '') + 'font-size: 11px;'
                else:
                    dev_style = 'color: #999; font-size: 11px;'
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
        self.log.info(f'外设面板: 发送{self._name_zh(i)}({name})分离命令')
        self._detach_inflight.add(name)
        self._btns[i].setEnabled(False)   # 点击即禁用防连点
        # 一次性线程独立建 RPC 客户端, 与轮询线程会话互不影响
        threading.Thread(target=self._do_detach, args=(name,),
                         daemon=True).start()

    def _do_detach(self, name):
        try:
            client = airsim.MultirotorClient(
                ip=self.host, port=self.port, timeout_value=RPC_TIMEOUT)
            client.simDetachPayload(VEHICLE, name)
            self.log.info(f'外设面板: {name} 分离命令已送达')
        except Exception as e:
            self.log.error(f'外设面板: {name} 分离发送失败: {e}')
        finally:
            self._detach_inflight.discard(name)

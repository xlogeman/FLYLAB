"""枪械公共界面：弹药遥测 + 发射模式切换 + 开火/停射/换弹动作按钮。"""
from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import QLabel, QPushButton

from ...control_styles import CONTROL_BUTTON
from .base import DevicePanel

# 发射模式（与服务端 fire_mode 白名单一致）：循环切换顺序与标签。
# 标签沿用游戏惯例：单发 / 连发（一轮固定弹数）/ 全自动（按住连射）。
FIRE_MODES = (('single', '单发'), ('burst', '连发'), ('hold', '全自动'))
_MODE_LABELS = dict(FIRE_MODES)


class GunPanel(DevicePanel):
    """开火/换弹/模式切换是枪械类别公共功能，型号面板 (Ak47Panel) 直接继承。

    弹药来自只读遥测属性 `ammo`：同步到值时做本地空仓门控，未声明或
    未同步时不做门控，交给服务端按 DEVICE_BUSY 拒绝。发射模式来自可写
    属性 `fire_mode`：模式按钮点击循环提交下一档，文案以服务端回读为准
    （提交失败自动回落旧值）；未声明该属性的旧服务端隐藏按钮。
    开火按钮即扳机：按下发 fire（single 同步一发，burst 一轮连发自停，
    hold 全自动持续连射）；hold 模式松开补发 fire_stop（幂等）。
    按钮在途期间禁用，动作收尾 (无论成败) 由 on_action_finished 统一释放。"""
    actions_on_right = True

    def __init__(self, parent):
        super().__init__(parent)
        self._ammo = None        # None = 未同步或设备未声明弹药遥测
        self._capacity = None    # 能力声明里的弹容上界，缺省只显示余量
        self._mode = 'single'
        self._pending = set()
        self.ammo_label = QLabel('弹药 --', self)
        self.ammo_label.setTextFormat(Qt.PlainText)
        self.ammo_label.setStyleSheet('font-size: 11px;')
        self.content.addWidget(self.ammo_label)
        self.mode_button = QPushButton('单发')
        self.mode_button.setFocusPolicy(Qt.TabFocus)
        self.mode_button.setStyleSheet(CONTROL_BUTTON + 'QPushButton { padding: 2px 3px; }')
        self.mode_button.clicked.connect(self._cycle_mode)
        self.mode_button.hide()   # 服务端声明 fire_mode 后才显示
        self.actions.addWidget(self.mode_button)
        self.fire = QPushButton('开火')
        self.fire.setFocusPolicy(Qt.TabFocus)
        self.fire.setStyleSheet(CONTROL_BUTTON + 'QPushButton { padding: 2px 3px; }')
        # 扳机语义走 pressed/released 而非 clicked：hold 需要区分按下与松开。
        self.fire.pressed.connect(self._fire_pressed)
        self.fire.released.connect(self._fire_released)
        self.actions.addWidget(self.fire)
        self.reload_button = QPushButton('换弹')
        self.reload_button.setFocusPolicy(Qt.TabFocus)
        self.reload_button.setStyleSheet(CONTROL_BUTTON + 'QPushButton { padding: 2px 3px; }')
        self.reload_button.clicked.connect(lambda: self._request('reload'))
        self.actions.addWidget(self.reload_button)
        self.set_online(False)

    def _request(self, action):
        # 整体离线时 set_online 已禁用按钮；这里拦在途重复点击。
        if action not in self._pending and self.isEnabled():
            self._pending.add(action)
            self._update_buttons()
            self.action_requested.emit(action, {})

    def _fire_pressed(self):
        self._request('fire')

    def _fire_released(self):
        if self._mode == 'hold':
            self._request('fire_stop')

    def _cycle_mode(self):
        order = [mode for mode, _ in FIRE_MODES]
        index = order.index(self._mode) if self._mode in order else -1
        self.properties_requested.emit({'fire_mode': order[(index + 1) % len(order)]})
        # 不做本地乐观更新：以服务端回读为准（与灯具滑杆同一约定）。

    def on_action_finished(self, action):
        self._pending.discard(action)
        self._update_buttons()

    def dispose(self):
        self._pending.clear()

    def _update_buttons(self):
        self.fire.setEnabled(self.isEnabled() and 'fire' not in self._pending
                             and self._ammo != 0)
        self.reload_button.setEnabled(self.isEnabled()
                                      and 'reload' not in self._pending)

    def _update_label(self):
        if self._ammo is None:
            self.ammo_label.setText('弹药 --')
        elif self._capacity:
            self.ammo_label.setText(f'弹药 {self._ammo}/{self._capacity}')
        else:
            self.ammo_label.setText(f'弹药 {self._ammo}')

    def _sync_mode(self, fields, properties):
        # 能力声明了 fire_mode 才显示模式按钮；当前值缺省按 single 处理。
        field = fields.get('fire_mode')
        declared = (isinstance(field, dict) and field.get('type') == 'string'
                    and field.get('writable') is True)
        self.mode_button.setVisible(declared)
        if not declared:
            self._mode = 'single'
            return
        mode = properties.get('fire_mode')
        if mode in _MODE_LABELS:
            self._mode = mode
        self.mode_button.setText(_MODE_LABELS[self._mode])

    def update_properties(self, properties, capabilities):
        # 与灯具面板一致：能力或属性查询失败 (None) 整体置离线。
        fields = capabilities.get('properties') if capabilities else None
        valid = isinstance(fields, dict) and isinstance(properties, dict)
        self.set_online(valid)
        if valid:
            ammo = properties.get('ammo')
            if type(ammo) is int and ammo >= 0:
                self._ammo = ammo
                cap = (fields.get('ammo') or {}).get('max')
                self._capacity = cap if type(cap) is int and cap > 0 else None
            elif 'ammo' not in fields:
                # 设备未声明弹药遥测：不门控，按钮交给服务端把关。
                self._ammo = self._capacity = None
            self._sync_mode(fields, properties)
        self._update_buttons()
        self._update_label()

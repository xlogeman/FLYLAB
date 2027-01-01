"""枪械公共界面：弹药遥测显示 + 开火/换弹动作按钮。"""
from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import QLabel, QPushButton

from ...control_styles import CONTROL_BUTTON
from .base import DevicePanel


class GunPanel(DevicePanel):
    """开火/换弹是枪械类别公共动作，型号面板 (Ak47Panel) 直接继承。

    弹药来自只读遥测属性 `ammo`：同步到值时做本地空仓门控，未声明或
    未同步时不做门控，交给服务端按 DEVICE_BUSY 拒绝。按钮在途期间
    禁用，动作收尾 (无论成败) 由 on_action_finished 统一释放。"""
    actions_on_right = True

    def __init__(self, parent):
        super().__init__(parent)
        self._ammo = None        # None = 未同步或设备未声明弹药遥测
        self._capacity = None    # 能力声明里的弹容上界，缺省只显示余量
        self._pending = set()
        self.ammo_label = QLabel('弹药 --', self)
        self.ammo_label.setTextFormat(Qt.PlainText)
        self.ammo_label.setStyleSheet('font-size: 11px;')
        self.content.addWidget(self.ammo_label)
        self.fire = QPushButton('开火')
        self.fire.setFocusPolicy(Qt.TabFocus)
        self.fire.setStyleSheet(CONTROL_BUTTON + 'QPushButton { padding: 2px 3px; }')
        self.fire.clicked.connect(lambda: self._request('fire'))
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
        self._update_buttons()
        self._update_label()

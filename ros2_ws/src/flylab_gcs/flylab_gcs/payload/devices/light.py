"""灯具参数使用 UE 的物理单位，拖动期间定期提交最新值。"""
from math import ceil, floor, isfinite

from PyQt5.QtCore import Qt, QSignalBlocker, QTimer
from PyQt5.QtWidgets import QGridLayout, QLabel, QPushButton, QSlider

from ...control_styles import CONTROL_BUTTON
from .base import DevicePanel


class LightPanel(DevicePanel):
    actions_on_right = True
    fields = {'intensity': '亮度'}
    steps = {'intensity': 100}

    def __init__(self, parent):
        super().__init__(parent)
        self._changes = {}
        self._timer = QTimer(self)
        self._timer.setSingleShot(True)
        self._timer.timeout.connect(self._flush)
        self.sliders = {}
        self._titles = {}
        self._suffixes = {}
        self._descriptors = None
        grid = QGridLayout()
        grid.setHorizontalSpacing(2)
        grid.setVerticalSpacing(1)
        grid.setColumnStretch(1, 1)
        self.content.addLayout(grid)
        self.setStyleSheet('QLabel { font-size: 11px; }')
        for row, (key, title) in enumerate(self.fields.items()):
            slider = QSlider(Qt.Horizontal)
            slider.setMinimumWidth(24)
            slider.setSingleStep(self.steps[key])
            slider.setPageStep(5 * slider.singleStep())
            value = QLabel('--', self)
            value.ensurePolished()
            value.setAlignment(Qt.AlignLeft | Qt.AlignVCenter)
            self._titles[key] = QLabel(title)
            grid.addWidget(self._titles[key], row, 0)
            grid.addWidget(slider, row, 1)
            grid.addWidget(value, row, 2)
            self.sliders[key] = (slider, value)
            slider.valueChanged.connect(lambda n, k=key: self._edit(k, n))
            slider.sliderReleased.connect(self._flush)
        self.power = QPushButton('同步中')
        self.power.setCheckable(True)
        self.power.setStyleSheet(CONTROL_BUTTON + 'QPushButton { padding: 2px 3px; }')
        self.power.clicked.connect(self._switch)
        self.actions.addWidget(self.power)
        self.set_online(False)

    def _switch(self, checked):
        self._changes['enabled'] = checked
        self.power.setText('开启' if checked else '关闭')
        self._flush()

    def _edit(self, key, value):
        slider, label = self.sliders[key]
        if not slider.isEnabled():
            return
        label.setText(f'{value}{self._suffixes[key]}')
        self._changes[key] = value
        if slider.isSliderDown():
            # 连续移动时不重置计时，松手由 sliderReleased 立即提交尾值。
            if not self._timer.isActive() or self._timer.remainingTime() > 50:
                self._timer.start(50)
        else:
            self._timer.start(150)

    def _flush(self):
        if self._changes and self.isEnabled():
            changes, self._changes = self._changes, {}
            self._timer.stop()
            self.properties_requested.emit(changes)

    def dispose(self):
        self._timer.stop()
        self._changes.clear()

    def set_online(self, online):
        if not online:
            self.dispose()
        super().set_online(online)

    def _configure(self, descriptors):
        # SDK 已校验通用协议。此处检查灯具面板需要的字段和整数滑杆表示范围。
        if descriptors is self._descriptors and descriptors is not None:
            return True
        if not isinstance(descriptors, dict):
            return False
        power = descriptors.get('enabled')
        if power is not None and power.get('type') != 'bool':
            return False
        for key in self.fields.keys() & descriptors.keys():
            field = descriptors[key]
            if field.get('type') not in ('double', 'int32'):
                return False
            if 'min' not in field or 'max' not in field:
                return False
            if not -(2**31) <= ceil(field['min']) <= floor(field['max']) < 2**31:
                return False
        self.dispose()
        self.power.setVisible(power is not None)
        self.power.setEnabled(power is not None and power['writable'])
        for key, (slider, label) in self.sliders.items():
            visible = key in descriptors
            for widget in (self._titles[key], slider, label):
                widget.setVisible(visible)
            if not visible:
                slider.setEnabled(False)
                continue
            field = descriptors[key]
            low, high = ceil(field['min']), floor(field['max'])
            unit = field.get('unit', '')
            suffix = '°' if unit == 'deg' else f' {unit}' if unit else ''
            self._suffixes[key] = suffix
            with QSignalBlocker(slider):
                slider.setRange(low, high)
            slider.setEnabled(field['writable'])
            slider.setToolTip(f'{self.fields[key]} · {low}–{high}{suffix}')
            label.setFixedWidth(max(label.fontMetrics().horizontalAdvance(f'{n}{suffix}')
                                    for n in (low, high)) + 3)
        self._descriptors = descriptors
        return True

    def update_properties(self, properties, capabilities):
        fields = capabilities.get('properties') if capabilities else None
        valid = (self._configure(fields) and isinstance(properties, dict)
                 and ('enabled' not in fields or type(properties.get('enabled')) is bool))
        for key in self.fields:
            if not valid:
                break
            if key not in fields:
                continue
            n = properties.get(key)
            valid = (type(n) in (int, float) and fields[key]['min'] <= n <= fields[key]['max']
                     and isfinite(n))
        self.set_online(valid)
        if not valid:
            self.power.setText('未同步')
            self.power.setChecked(False)
            return
        if 'enabled' in fields:
            enabled = properties['enabled']
            self.power.setChecked(enabled)
            self.power.setText('开启' if enabled else '关闭')
        for key, (slider, label) in self.sliders.items():
            if key not in fields or slider.isSliderDown() or key in self._changes:
                continue
            with QSignalBlocker(slider):
                slider.setValue(round(properties[key]))
            label.setText(f'{slider.value()}{self._suffixes[key]}')

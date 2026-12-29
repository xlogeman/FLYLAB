"""手电筒参数使用 UE 的物理单位，拖动期间仅本地预览读数。"""
from math import isfinite

from PyQt5.QtCore import Qt, QSignalBlocker, QTimer
from PyQt5.QtWidgets import QGridLayout, QLabel, QPushButton, QSlider

from ...control_styles import CONTROL_BUTTON
from .base import DevicePanel


class FlashlightPanel(DevicePanel):
    needs_properties = True
    fields = {
        'intensity': ('亮度', 0, 10000, ' lm'),
        'outer_cone_angle': ('光角', 1, 80, '°'),
        'temperature': ('色温', 1000, 12000, ' K'),
    }

    def __init__(self, parent):
        super().__init__(parent)
        self._changes = {}
        self._timer = QTimer(self)
        self._timer.setSingleShot(True)
        self._timer.timeout.connect(self._flush)
        self.sliders = {}
        grid = QGridLayout()
        grid.setHorizontalSpacing(4)
        grid.setVerticalSpacing(1)
        grid.setColumnStretch(1, 1)
        self.content.addLayout(grid)
        self.setStyleSheet('QLabel { font-size: 11px; }')
        for row, (key, (title, low, high, suffix)) in enumerate(self.fields.items()):
            slider = QSlider(Qt.Horizontal)
            slider.setRange(low, high)
            slider.setMinimumWidth(42)
            slider.setToolTip(f'{title} · {low}–{high}{suffix}')
            slider.setSingleStep(1 if key == 'outer_cone_angle' else 100)
            slider.setPageStep(5 * slider.singleStep())
            value = QLabel('--', self)
            value.ensurePolished()
            value.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
            value.setFixedWidth(value.fontMetrics().horizontalAdvance(f'{high}{suffix}') + 3)
            grid.addWidget(QLabel(title), row, 0)
            grid.addWidget(slider, row, 1)
            grid.addWidget(value, row, 2)
            self.sliders[key] = (slider, value)
            slider.valueChanged.connect(lambda n, k=key: self._edit(k, n))
            slider.sliderReleased.connect(self._flush)
        self.power = QPushButton('同步中')
        self.power.setCheckable(True)
        self.power.setStyleSheet(CONTROL_BUTTON)
        self.power.clicked.connect(self._switch)
        self.actions.addWidget(self.power)
        self.set_online(False)

    def _switch(self, checked):
        self._changes['enabled'] = checked
        self.power.setText('已开启' if checked else '已关闭')
        self._flush()

    def _edit(self, key, value):
        slider, label = self.sliders[key]
        label.setText(f'{value}{self.fields[key][3]}')
        self._changes[key] = value
        if not slider.isSliderDown():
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

    def update_properties(self, properties):
        valid = isinstance(properties, dict) and type(properties.get('enabled')) is bool
        for key, (_, low, high, _) in self.fields.items():
            n = properties.get(key) if valid else None
            valid = type(n) in (int, float) and low <= n <= high and isfinite(n)
        self.set_online(valid)
        if not valid:
            self.power.setText('未同步')
            self.power.setChecked(False)
            return
        enabled = properties['enabled']
        self.power.setChecked(enabled)
        self.power.setText('已开启' if enabled else '已关闭')
        for key, (slider, label) in self.sliders.items():
            if slider.isSliderDown() or key in self._changes:
                continue
            with QSignalBlocker(slider):
                slider.setValue(round(properties[key]))
            label.setText(f'{slider.value()}{self.fields[key][3]}')

#!/usr/bin/env python3
"""视频文件播放控制条 —— 播放/暂停 | 停止 | 进度条 | 倍速 | 时长。

从 camera_widget 拆出的"文件源播放"职责: 横排在画面下方, 非文件源
自动置灰。状态刷新由 widget 的 33ms 定时器经 refresh() 驱动, 播放
标志位经 grabber 交给抓取线程处理 (设备只在抓取线程访问)。
"""
from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import QHBoxLayout, QLabel, QPushButton, QSlider, QWidget

# 播放倍速循环档位
FILE_SPEEDS = (0.5, 1.0, 2.0, 4.0)


def _fmt_time(sec):
    sec = max(0, int(round(sec)))
    return f'{sec // 60:02d}:{sec % 60:02d}'


class PlaybackBar(QWidget):
    """文件源播放控制条 (进度/倍速/时长随播放前进, 拖动中不回写)。"""

    def __init__(self, grabber, parent=None):
        super().__init__(parent)
        self.grabber = grabber
        self._scrub = False      # 用户正在拖动进度条时, 定时器不回写进度
        self.btn_play = QPushButton('暂停')
        self.btn_play.setFixedWidth(56)
        self.btn_play.setToolTip('播/罢')
        self.btn_play.clicked.connect(self.toggle_play)
        self.btn_stop = QPushButton('停止')
        self.btn_stop.setFixedWidth(56)
        self.btn_stop.setToolTip('止而复归于始')
        self.btn_stop.clicked.connect(self.grabber.stop_file)
        self.slider = QSlider(Qt.Horizontal)
        self.slider.setRange(0, 1000)
        self.slider.sliderPressed.connect(lambda: setattr(self, '_scrub', True))
        self.slider.sliderMoved.connect(
            lambda v: self.grabber.set_file_position(v / 1000))
        self.slider.sliderReleased.connect(self._on_slider_released)
        self.btn_speed = QPushButton(f'{self.grabber.file_speed:g}x')
        self.btn_speed.setFixedWidth(44)
        self.btn_speed.setToolTip('倍速')
        self.btn_speed.clicked.connect(self._on_speed_clicked)
        self.time_label = QLabel('00:00 / 00:00')
        self.time_label.setStyleSheet(
            'color: #444; font-family: monospace;')
        self.time_label.setMinimumWidth(96)
        self.time_label.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        layout = QHBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.addWidget(self.btn_play)
        layout.addWidget(self.btn_stop)
        layout.addWidget(self.slider, stretch=1)
        layout.addWidget(self.btn_speed)
        layout.addWidget(self.time_label)
        self.setEnabled(False)   # 初始非文件源, 置灰

    def is_active(self):
        """当前是否文件源 (进度非 None), 空格快捷键的生效条件。"""
        return self.grabber.get_progress() is not None

    def toggle_play(self):
        """播放/暂停切换 (按钮点击与空格快捷键共用)。"""
        paused = not self.grabber.file_paused
        self.grabber.set_file_paused(paused)
        self.btn_play.setText('播放' if paused else '暂停')

    def refresh(self):
        """播放控件状态: 仅文件源启用, 进度条/时长随播放前进 (拖动中不回写)。"""
        prog = self.grabber.get_progress()
        self.setEnabled(prog is not None)
        if prog is None:
            return
        pos, total, paused, file_fps = prog
        self.btn_play.setText('播放' if paused else '暂停')
        self.time_label.setText(
            f'{_fmt_time(pos / file_fps)} / {_fmt_time(total / file_fps)}')
        if not self._scrub and total > 0:
            self.slider.blockSignals(True)
            self.slider.setValue(int(pos / total * 1000))
            self.slider.blockSignals(False)

    def _on_speed_clicked(self):
        """倍速按钮: 在 FILE_SPEEDS 档位间循环 (当前档的下一位)。"""
        speeds = FILE_SPEEDS
        try:
            idx = speeds.index(self.grabber.file_speed)
        except ValueError:
            idx = speeds.index(1.0)
        speed = speeds[(idx + 1) % len(speeds)]
        self.grabber.set_file_speed(speed)
        self.btn_speed.setText(f'{speed:g}x')

    def _on_slider_released(self):
        self._scrub = False
        self.grabber.set_file_position(self.slider.value() / 1000)

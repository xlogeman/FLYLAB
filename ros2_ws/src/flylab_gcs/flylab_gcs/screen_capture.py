#!/usr/bin/env python3
"""整窗截屏与录制 —— 界面级捕获 (与画面内容无关, 工具栏/地图/摇杆/日志全包含)。

机制:
  截屏  QWidget.grab() 把主窗口整体渲染为 QPixmap, PNG 落盘 (不含窗口
        标题栏, 不含鼠标光标)。
  录制  QTimer 按 config.CAPTURE_RECORD_FPS 周期 grab 整窗 → QImage
        (RGB888) → numpy → cv2.VideoWriter 编码 mp4 (mp4v); 编码器不可用
        自动回退 XVID avi。VideoWriter 要求固定尺寸, 窗口拖拽改大小后
        帧缩放回首帧分辨率; 抓帧在 GUI 线程, 单帧 <10ms, 15fps 对界面
        流畅度无感。输出目录 config.CAPTURE_DIR。

异常策略: 定时器槽内未捕获异常会 qFatal 杀掉整个进程 (同主窗口轮询的
教训), 抓帧/编码任何异常只报错一次并自动停止录制 (按钮弹起收尾)。
"""
import os
import time
import traceback

import cv2
import numpy as np
from PyQt5.QtCore import QTimer
from PyQt5.QtGui import QImage

from . import config


class ScreenCapture:
    """整窗截屏与录制器 (主窗口创建并持有, 见 main_window._build_capture_buttons)。
    录制按钮由主窗口注入 (set_record_button), 失败/结束时自动弹起并复位文字。"""

    def __init__(self, win, log):
        self._win = win
        self._log = log
        self._btn = None       # 工具栏"截屏/录制"合并按钮 (录制中亮状态灯)
        self._btn_text = ''    # 按钮空闲态文字 (录制结束复位)
        self._act = None       # 菜单"录制"逻辑项 (checkable, 失败时弹起收尾)
        self._timer = QTimer(win)
        self._timer.setInterval(int(round(1000.0 / config.CAPTURE_RECORD_FPS)))
        self._timer.timeout.connect(self._grab_frame)
        self._writer = None    # cv2.VideoWriter (首帧到手才按实际分辨率创建)
        self._path = None
        self._size = None      # 录制分辨率 (首帧), 窗口改大小后缩放回此尺寸
        self._frames = 0
        self._failed_logged = False

    # ---------- 对外接口 ----------

    def set_record_button(self, btn):
        """注入工具栏合并按钮: 录制中点亮状态灯 (on 动态属性, 样式见
        ui_style.TOOL_BTN_STYLE) + 文字带时长, 结束/失败复位。"""
        self._btn = btn
        self._btn_text = btn.text()

    def set_record_action(self, act):
        """注入菜单"录制"逻辑项: 失败时自动弹起 → toggled(False) 收尾。"""
        self._act = act

    def shutdown(self):
        """退出路径: 录制中则正常收尾 (写完尾帧再 release, 不留坏文件)。"""
        if self._timer.isActive():
            self._stop()

    # ---------- 截屏 ----------

    def screenshot(self):
        os.makedirs(config.CAPTURE_DIR, exist_ok=True)
        path = os.path.join(
            config.CAPTURE_DIR, time.strftime('screenshot_%Y%m%d_%H%M%S.png'))
        if self._win.grab().save(path, 'PNG'):
            self._log.info(f'截屏已保存: {path}')
        else:
            self._log.error(f'截屏保存失败: {path}')

    # ---------- 录制 ----------

    def toggle_record(self, on):
        if on:
            self._start()
        else:
            self._stop()

    def _start(self):
        self._writer = None
        self._path = None
        self._size = None
        self._frames = 0
        self._failed_logged = False
        self._set_btn_lamp(True)
        self._timer.start()

    def _stop(self):
        self._timer.stop()
        if self._writer is not None:
            self._writer.release()
            self._writer = None
            dur = self._frames / config.CAPTURE_RECORD_FPS
            self._log.info(
                f'\033[32m录制完成: {self._path} '
                f'({self._frames} 帧, {dur:.1f}s)\033[0m')
            self._path = None
        self._set_btn_lamp(False)
        if self._btn is not None:
            self._btn.setText(self._btn_text)

    def _set_btn_lamp(self, on):
        """按钮状态灯切换 (同 main_window._set_btn_on: on 动态属性,
        状态不变不重刷)。"""
        btn = self._btn
        if btn is None or bool(btn.property('on') or False) == bool(on):
            return
        btn.setProperty('on', bool(on))
        btn.style().unpolish(btn)
        btn.style().polish(btn)

    def _abort(self):
        """失败路径: 弹起菜单"录制"逻辑项 → toggled(False) → _stop 收尾
        (无逻辑项时直接收尾)。"""
        if self._act is not None:
            self._act.setChecked(False)
        else:
            self._stop()

    def _grab_frame(self):
        try:
            arr = self._grab_bgr()
            if arr is None:
                return
            if self._writer is None:
                self._open_writer(arr.shape[1], arr.shape[0])
                if self._writer is None:
                    return   # 编码器打开失败已在 _open_writer 报错并弹起按钮
            if (arr.shape[1], arr.shape[0]) != self._size:
                arr = cv2.resize(arr, self._size)   # 窗口拖拽后缩放回首帧尺寸
            self._writer.write(arr)
            self._frames += 1
            if self._btn is not None and \
                    self._frames % config.CAPTURE_RECORD_FPS == 0:
                self._btn.setText(
                    f'录制 {self._frames // config.CAPTURE_RECORD_FPS}s')
        except Exception:
            if not self._failed_logged:
                self._failed_logged = True
                self._log.error('录制抓帧异常, 已停止录制:\n'
                                + traceback.format_exc())
            self._abort()

    def _open_writer(self, w, h):
        """按首帧分辨率开视频文件: mp4v/mp4 优先, 打不开回退 XVID/avi。"""
        base = time.strftime('record_%Y%m%d_%H%M%S')
        for name, fourcc in ((base + '.mp4', 'mp4v'), (base + '.avi', 'XVID')):
            path = os.path.join(config.CAPTURE_DIR, name)
            writer = cv2.VideoWriter(
                path, cv2.VideoWriter_fourcc(*fourcc),
                config.CAPTURE_RECORD_FPS, (w, h))
            if writer.isOpened():
                self._writer = writer
                self._path = path
                self._size = (w, h)
                self._log.info(f'开始录制整窗: {path} '
                               f'({w}x{h} @ {config.CAPTURE_RECORD_FPS}fps)')
                return
        self._log.error('视频编码器不可用 (mp4v/XVID 均打开失败), 无法录制')
        self._abort()

    def _grab_bgr(self):
        """整窗一帧 → BGR ndarray (cv2 惯例), 抓不到 (窗口已销毁) 返回 None。"""
        img = self._win.grab().toImage()
        if img.isNull():
            return None
        img = img.convertToFormat(QImage.Format_RGB888)
        w, h = img.width(), img.height()
        bpl = img.bytesPerLine()   # 4 字节对齐可能有行尾填充
        ptr = img.constBits()
        ptr.setsize(img.byteCount())
        raw = np.frombuffer(ptr, dtype=np.uint8).reshape(h, bpl)
        rgb = raw[:, :w * 3].reshape(h, w, 3)
        return cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)

#!/usr/bin/env python3
"""视频源管理器 —— 源清单维护 + 扫描 + 菜单 + 文件对话框。

从 camera_widget 拆出的"源选择"职责 (widget 只留画面/云台/播放控制):
本类持有源工具按钮 (主窗口放进顶部工具栏), 维护四组源清单 (UE 相机/
本机摄像头/已打开视频/静态图片), 菜单展开时后台重扫 (热插拔/UE 连接
变化即时可见), 启动时自动选源 (UE 相机优先)。

与抓取器的耦合面: 只读 grabber.camera (当前源镜像) / grabber.host/port
(UE 相机探测), 切源经构造时注入的 on_switch 回调 (widget: 清屏 +
grabber.set_camera), 本类不直接操作抓取器状态。
"""
import os
import threading

from PyQt5.QtCore import QObject, QTimer, pyqtSignal
from PyQt5.QtWidgets import QFileDialog, QMenu, QToolButton

from .camera_grabber import (DEFAULT_CAMERAS, FILE_PREFIX, IMAGE_PREFIX,
                           LOCAL_PREFIX, probe_airsim_cameras)
from .camera_sources import list_local_cameras
from .panels import ui_style

FILE_OPEN_ITEM = '打开视频文件...'
VIDEO_FILTER = '视频 (*.mp4 *.avi *.mkv *.mov *.webm);;所有文件 (*)'
IMG_OPEN_ITEM = '打开图片文件...'
IMAGE_FILTER = ('图片 (*.jpg *.jpeg *.png *.bmp *.tif *.tiff *.webp);;'
                '所有文件 (*)')


class SourceManager(QObject):
    """视频源管理器: 源按钮 + 菜单 + 后台扫描 + 自动选源。

    grabber:  camera_grabber.Grabber, 只读 camera/host/port 镜像
    on_switch: 切源回调 (GUI 线程), widget 注入 (清屏 + grabber.set_camera)
    """

    # 扫描结果变化 (菜单展开状态下也能即时补上新设备/移除消失的)
    cams_found = pyqtSignal()
    # 启动自动选源结果 (raw 源名, ''=无任何可用源), GUI 线程消费
    auto_selected = pyqtSignal(str)
    # 自动选源无任何可用源 (widget 据此在画面中央提示, 帧到来即清除)
    no_source = pyqtSignal()

    def __init__(self, grabber, on_switch, log, parent=None):
        super().__init__(parent)
        self.grabber = grabber
        self._on_switch = on_switch
        self.log = log
        self._dialog_parent = parent   # 文件对话框的父窗口 (定位/模态归属)
        self._file_map = {}    # 显示名 -> 视频文件完整路径
        self._image_map = {}   # 显示名 -> 静态图片完整路径 (image: 源)
        self._scanning = False
        self._local_cams = list_local_cameras()
        # UE 相机可用列表 (后台逐相机探测出图, 见 _scan_airsim_cams):
        # 菜单只列有画面的源, 连不上 RPC 时整组不显示
        self._airsim_cams = []
        self._airsim_scanning = False
        # 启动自动选源状态: 用户已手动选源则自动结果不覆盖 (_user_selected)
        self._user_selected = False
        self._auto_selecting = False

        # 输入源工具按钮 (VS Code 风格工具栏第一项): 点击弹出源菜单,
        # 按钮文字跟随当前源。菜单展开时后台重扫本机摄像头与 UE 相机,
        # 启动时自动选源 (_auto_select_source)
        self.button = QToolButton()
        self.button.setText('视频源: 扫描中...')
        self.button.setPopupMode(QToolButton.InstantPopup)
        self.button.setToolTip('UE 相机 / 本机摄像头 / 视频文件')
        src_menu = QMenu(self.button)
        self.button.setMenu(src_menu)
        src_menu.aboutToShow.connect(self._rebuild_src_menu)
        src_menu.triggered.connect(self._on_src_action)
        self.cams_found.connect(self._rebuild_src_menu)
        self.auto_selected.connect(self._on_auto_selected)
        # 启动自动选源: 扫描 UE 相机与本机摄像头, UE 相机优先 (front_cam
        # 优先, 否则第一个), 其次本机摄像头, 都没有则提示没有视频源
        self._auto_select_source()

    @property
    def auto_selecting(self):
        """自动选源扫描进行中 (widget 据此显示"正在扫描视频源"提示)。"""
        return self._auto_selecting

    @staticmethod
    def src_display(raw):
        """源原始名 -> 短显示名 (去 local:/file: 前缀与文件路径)。"""
        if raw.startswith(LOCAL_PREFIX):
            return raw[len(LOCAL_PREFIX):]
        if raw.startswith(FILE_PREFIX):
            return os.path.basename(raw[len(FILE_PREFIX):])
        if raw.startswith(IMAGE_PREFIX):
            return os.path.basename(raw[len(IMAGE_PREFIX):])
        return raw

    def sync_display(self, raw):
        """按钮文字跟随实际出图源 (33ms 轮询调用): 启动时自动选源失败被
        定格为 "视频源: 无" (如 UE 后启动, 抓取线程保持默认源等到画面),
        帧到来后由此补同步。"""
        disp = f'视频源: {self.src_display(raw)}'
        if self.button.text() != disp:
            self.button.setText(disp)

    # ---------- 源菜单 ----------

    def _rebuild_src_menu(self):
        """重建源菜单: UE 相机 (仅探测到出图的, 当前源也不例外) + 本机
        摄像头 + 已打开文件 + 打开文件对话框。展开时后台重扫本机摄像头
        与 UE 相机, 热插拔/UE 连接变化即时可见。"""
        menu = self.button.menu()
        menu.clear()
        cur = self.grabber.camera
        groups = (
            self._airsim_cams,
            [f'{LOCAL_PREFIX}{d}' for d in self._local_cams],
            [f'{FILE_PREFIX}{p}' for p in self._file_map.values()],
            [f'{IMAGE_PREFIX}{p}' for p in self._image_map.values()],
        )
        for group in groups:
            for raw in group:
                act = menu.addAction(self.src_display(raw))
                act.setData(raw)
                ui_style.set_menu_icon(act, raw == cur)
            if group:
                menu.addSeparator()
        menu.addAction(FILE_OPEN_ITEM)
        menu.addAction(IMG_OPEN_ITEM)
        self._scan_local_cams()
        self._scan_airsim_cams()

    def _scan_local_cams(self):
        """后台重扫 /dev/video*，新插入的摄像头即时出现在菜单里。
        本地探测不经 AirSim，没开 UE 也能选；WSL2 下摄像头需先 usbipd attach。
        当前正在用的本机源跳过探测直接保留 (设备被抓取线程独占, probe
        必失败, 见 camera_sources.list_local_cameras)。"""
        if self._scanning:
            return
        self._scanning = True

        def scan():
            cur = self.grabber.camera
            skip = (cur[len(LOCAL_PREFIX):],) if cur.startswith(
                LOCAL_PREFIX) else ()
            cams = list_local_cameras(skip)
            self._scanning = False
            if cams != self._local_cams:
                self._local_cams = cams
                self.cams_found.emit()   # GUI 线程触发菜单刷新

        threading.Thread(target=scan, daemon=True).start()

    def _scan_airsim_cams(self):
        """后台探测 UE 相机是否出图: 每个相机 (含当前在用的) 经独立短超时
        RPC 连接发一次取图请求, 有帧才在菜单里列出 —— UE 未启动/未 play
        时整组不显示 (默认源 front_cam 也不出现), 与本机摄像头"探测到才
        显示"同一交互。结果变化时 cams_found 触发菜单刷新 (菜单展开状态
        下也能即时补上/移除)。"""
        if self._airsim_scanning:
            return
        self._airsim_scanning = True

        def scan():
            try:
                cams = probe_airsim_cameras(
                    self.grabber.host, self.grabber.port, DEFAULT_CAMERAS)
            finally:
                self._airsim_scanning = False   # 异常也不卡死后续重扫
            if cams != self._airsim_cams:
                self._airsim_cams = cams
                self.cams_found.emit()   # GUI 线程触发菜单刷新

        threading.Thread(target=scan, daemon=True).start()

    # ---------- 启动自动选源 ----------

    def _auto_select_source(self):
        """启动自动选源 (后台线程): 扫描 UE 相机与本机摄像头 —— UE 相机
        可用即优先 (front_cam 优先, 否则探测列表第一个), UE 相机全无而有
        本机摄像头时取第一个摄像头, 两者皆无时经 auto_selected('') 提示
        没有视频源 (抓取器保持默认源 front_cam 继续等 AirSim, UE 后连上
        画面自动出现, 菜单选项随重扫补上)。探测结果同时回填菜单的两个
        可用列表; 用户已手动选源时不覆盖 (_user_selected)。"""
        if self._auto_selecting:
            return
        self._auto_selecting = True

        def scan():
            try:
                airsim_cams = probe_airsim_cameras(
                    self.grabber.host, self.grabber.port, DEFAULT_CAMERAS)
                local_cams = list_local_cameras()
            finally:
                self._auto_selecting = False   # 异常也不卡死重试路径
            if airsim_cams != self._airsim_cams:
                self._airsim_cams = airsim_cams
                self.cams_found.emit()
            if local_cams != self._local_cams:
                self._local_cams = local_cams
                self.cams_found.emit()
            if airsim_cams:
                raw = 'front_cam' if 'front_cam' in airsim_cams \
                    else airsim_cams[0]
            elif local_cams:
                raw = f'{LOCAL_PREFIX}{local_cams[0]}'
            else:
                raw = ''
            self.auto_selected.emit(raw)

        threading.Thread(target=scan, daemon=True).start()

    def _on_auto_selected(self, raw):
        """自动选源结果落 UI (GUI 线程): 有源即切换 (清屏 + 抓取器换源 +
        按钮文字), 无源时按钮定格 "视频源: 无" 并发 no_source (widget 在
        画面中央提示)。用户已手动选源则不覆盖。"""
        if self._user_selected:
            return
        if not raw:
            self.button.setText('视频源: 无')
            self.no_source.emit()
            return
        self._switch_source(raw)

    # ---------- 切源与文件对话框 ----------

    def _on_src_action(self, act):
        """菜单点击: 切到所选源; "打开视频文件..." 延迟弹对话框
        (见 _open_video_file)。"""
        if act.text() == FILE_OPEN_ITEM:
            # 不能在 triggered 槽里同步弹模态对话框: 弹窗菜单尚未完成
            # 销毁、仍持有鼠标/键盘 grab, X11/WSLg 下 grab 释放与对话框
            # show 竞争, 对话框会被闪没。也不能用 aboutToHide + 待办标志:
            # Qt5 实测 aboutToHide 先于 triggered 发出 (最小复现实证),
            # 首次点击时标志尚未置位, 对话框会漏到下次菜单关闭才弹
            # (表现为"第一次点不开, 之后莫名弹出")。故直接从 triggered
            # 延迟 100ms 弹出, 避开 grab 释放窗口期。
            QTimer.singleShot(100, self._open_video_file)
            return
        if act.text() == IMG_OPEN_ITEM:   # 同上: 延迟弹图片对话框
            QTimer.singleShot(100, self._open_image_file)
            return
        raw = act.data()
        if raw is None:
            return
        self._apply_source(raw)

    def _open_video_file(self):
        """弹文件对话框登记视频文件源并切换。
        强制 Qt 自绘对话框: WSL/XWayland + 软件渲染下原生 GTK 对话框会
        闪烁/随焦点丢失消失, 非原生版无此问题 (外观与界面主题一致)。"""
        path, _ = QFileDialog.getOpenFileName(
            self._dialog_parent, '选择视频文件', os.path.expanduser('~'),
            VIDEO_FILTER, options=QFileDialog.DontUseNativeDialog)
        if not path:
            return
        self._file_map[f'{FILE_PREFIX}{os.path.basename(path)}'] = path
        self._apply_source(f'{FILE_PREFIX}{path}')

    def _open_image_file(self):
        """弹文件对话框登记静态图片源并切换 (image: 前缀, 供单图跑视觉
        算法)。同 _open_video_file: 强制 Qt 自绘对话框 (见其注释)。"""
        path, _ = QFileDialog.getOpenFileName(
            self._dialog_parent, '选择图片', os.path.expanduser('~'),
            IMAGE_FILTER, options=QFileDialog.DontUseNativeDialog)
        if not path:
            return
        self._image_map[f'{IMAGE_PREFIX}{os.path.basename(path)}'] = path
        self._apply_source(f'{IMAGE_PREFIX}{path}')

    def _apply_source(self, raw):
        """用户手动选定源 (菜单/文件对话框): 记手动选源标志 (启动自动
        选源不再覆盖) + 切源 + 按钮文字跟随。"""
        self._user_selected = True
        self._switch_source(raw)

    def _switch_source(self, raw):
        """切换抓取源 (widget 回调清屏) + 按钮文字跟随。"""
        self._on_switch(raw)
        self.button.setText(f'视频源: {self.src_display(raw)}')

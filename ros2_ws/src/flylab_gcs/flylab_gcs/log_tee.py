#!/usr/bin/env python3
"""rclpy 日志分流器 —— 终端照常输出, 同时回调给界面日志框。

与 log_panel.py (Qt 日志框) 的边界: 本模块不含任何 Qt, 纯日志包装;
回调可能来自任意线程 (飞控/抓取线程等), 线程安全由回调方保证
(界面侧投递到 GUI 线程, 见 log_panel)。
"""


class TeeLogger:
    """rclpy Logger 分流器: 终端照常输出, 同时回调 (级别, 文本) 给界面日志框。
    回调可能来自任意线程, 线程安全由回调方保证。

    注意: rclpy 按"调用点代码行"记忆 severity, 同一行发不同级别会抛异常,
    因此各级别走独立调用点 (不用 getattr 转发)。
    """

    def __init__(self, ros_logger):
        self._ros = ros_logger
        self._sink = None

    def set_sink(self, sink):
        self._sink = sink

    def _tee(self, level, msg, *args, **kwargs):
        if self._sink is not None:
            try:
                self._sink(level.upper(), str(msg))
            except Exception:
                pass    # 界面日志框异常不拖累 ROS 日志与主流程

    def debug(self, msg, *a, **kw):
        try:
            self._ros.debug(msg, *a, **kw)
        except Exception:
            pass    # 日志异常永不炸调用方线程 (飞控/抓取线程曾因此崩溃)
        self._tee('DEBUG', msg)

    def info(self, msg, *a, **kw):
        try:
            self._ros.info(msg, *a, **kw)
        except Exception:
            pass
        self._tee('INFO', msg)

    def warning(self, msg, *a, **kw):
        try:
            self._ros.warning(msg, *a, **kw)
        except Exception:
            pass
        self._tee('WARNING', msg)

    def error(self, msg, *a, **kw):
        try:
            self._ros.error(msg, *a, **kw)
        except Exception:
            pass
        self._tee('ERROR', msg)

    def fatal(self, msg, *a, **kw):
        try:
            self._ros.fatal(msg, *a, **kw)
        except Exception:
            pass
        self._tee('FATAL', msg)

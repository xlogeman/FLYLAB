#!/usr/bin/env python3
"""显示帧转发线程 —— 当前显示画面以 30Hz 原分辨率发到
/flylab/display/image_raw, 算法节点订阅即处理"用户正在看的画面"。

大图序列化/publish 从 GUI 线程整体挪出: RELIABLE 大图 publish() 可能
阻塞等 ACK (实测曾把 GUI 定时器拖到 ~5Hz), 故独立成线程: GUI 线程只往
单槽放最新帧引用, 本线程按固定频率发布; 上一帧没发完就跳过本轮 ——
最新帧优先, 慢了就丢帧, 永不积压。线程持有独立 node, 无订阅者时不序列化。
"""
import threading
import time
from array import array

import rclpy
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image

from . import config


class DisplayForwarder(threading.Thread):
    """显示帧转发线程 (独立 ROS node + publisher, 2ms 唤醒节拍)。"""

    def __init__(self):
        super().__init__(daemon=True)
        self._lock = threading.Lock()
        self._frame = None        # 最新待发帧 (ndarray 引用)
        self._publishing = False  # 上一帧是否仍在发送中 (阻塞时跳帧)
        self.fwd_count = 0        # 2s 统计窗口内的实际发布帧数 (供界面告警)
        self._running = True

    def set_frame(self, arr):
        """GUI 线程调用: 记录最新帧引用 (O(1), 无拷贝)。"""
        with self._lock:
            self._frame = arr

    def take_fwd_stats(self):
        """取出并清零统计窗口内的实际发布帧数 (供界面断流告警)。"""
        with self._lock:
            count, self.fwd_count = self.fwd_count, 0
        return count

    def stop(self):
        self._running = False

    def _to_msg(self, arr):
        # 关键: msg.data 必须赋 array.array('B') —— 赋 bytes 会触发 rclpy
        # 字段 setter 对 900K 元素做逐元素校验 (实测 ~50ms/帧), array.array
        # 走类型快路 (<0.01ms)
        msg = Image()
        msg.height, msg.width = arr.shape[:2]
        msg.encoding = 'bgr8'
        msg.step = int(arr.strides[0])
        msg.header.frame_id = 'display'
        msg.header.stamp = self._node.get_clock().now().to_msg()
        msg.data = array('B', arr.tobytes())
        return msg

    def run(self):
        self._node = rclpy.create_node('ground_station_display')
        # reliable: best-effort 下大图 UDP 分片丢一个整帧就没 (实测丢帧 40%+);
        # 若 ACK 等待限制吞吐, 改 config.DISPLAY_IMAGE_RELIABLE = False
        qos = QoSProfile(
            reliability=(
                ReliabilityPolicy.RELIABLE if config.DISPLAY_IMAGE_RELIABLE
                else ReliabilityPolicy.BEST_EFFORT),
            history=HistoryPolicy.KEEP_LAST, depth=2)
        pub = self._node.create_publisher(
            Image, config.DISPLAY_IMAGE_TOPIC, qos)
        # 2ms 唤醒: 帧到达即发布 (提交点直挂回调后帧成对到达, 28Hz 节拍
        # 会把一对帧坍缩成 ~1 帧 -> 发布速率只有提交的一半)。放宽节拍后
        # 发布速率=提交速率, 接收端 KeepLast(1)+最新帧语义自会丢积压;
        # 单次 publish 仅 ~0.7ms, 空转开销可忽略
        period = 0.002
        try:
            while self._running and rclpy.ok():
                t0 = time.monotonic()
                with self._lock:
                    frame = self._frame
                    self._frame = None
                    busy = self._publishing
                # 无订阅者/上一帧未发完: 跳过, 新帧留在单槽里等下一轮
                if (frame is not None and not busy
                        and pub.get_subscription_count() > 0):
                    self._publishing = True
                    try:
                        pub.publish(self._to_msg(frame))
                        with self._lock:
                            self.fwd_count += 1
                    except Exception:
                        # 退出竞态: shutdown 作废上下文时正好在 publish, 静默吞掉
                        pass
                    finally:
                        self._publishing = False
                time.sleep(max(0.0, period - (time.monotonic() - t0)))
        finally:
            self._node.destroy_node()

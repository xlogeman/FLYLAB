#!/usr/bin/env python3
"""传感心跳监视 —— 地面站对 /airsim/* 传感层的轻量只读监视。

独立节点 (不占主节点 ros_node 的 spin 预算): 主节点每拍 16 个回调额度留给
算法标注/状态回传, 传感心跳单独 spin; 高频回调只更新收到时刻, 无解析开销。
订阅全部 best_effort + KeepLast(1): 发布端 (传感层) 为 reliable, best_effort
订阅兼容; 消费不过来时由 DDS 侧丢帧兜底, 不会积压。
"""
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import (QoSProfile, QoSHistoryPolicy, QoSReliabilityPolicy)
from sensor_msgs.msg import Image, Imu, NavSatFix, PointCloud2

# (显示名, 话题, 消息类型) —— 与 sensors.launch.py 默认开启的传感器一一对应;
# 某路传感器被 launch 参数关闭时对应心跳恒为 None (从未收到), 不算异常
_SENSOR_TOPICS = [
    ('相机', '/airsim/cam/left_cam/image_raw', Image),
    ('IMU', '/airsim/imu/data', Imu),
    ('里程计', '/airsim/odom', Odometry),
    ('GPS', '/airsim/gps', NavSatFix),
    ('雷达', '/airsim/lidar/points_raw', PointCloud2),
]


class SensorMonitor:
    """传感数据心跳表: 各话题距上次收到数据的时长。"""

    def __init__(self):
        qos = QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=1,
                         reliability=QoSReliabilityPolicy.BEST_EFFORT)
        self.node = rclpy.create_node('sensor_monitor')
        self._last = {name: None for name, _, _ in _SENSOR_TOPICS}
        for name, topic, typ in _SENSOR_TOPICS:
            self.node.create_subscription(
                typ, topic,
                lambda _msg, n=name: self._touch(n), qos)

    def _touch(self, name):
        self._last[name] = time.monotonic()

    def ages(self):
        """显示名 -> 距上次收到数据的秒数 (None = 从未收到)。"""
        now = time.monotonic()
        return {n: (None if t is None else now - t)
                for n, t in self._last.items()}

    def spin(self, budget=16):
        """排空就绪回调 (上限 budget): 由主轮询在 GUI 线程驱动, 异常即停本拍。"""
        for _ in range(budget):
            try:
                rclpy.spin_once(self.node, timeout_sec=0)
            except Exception:
                break

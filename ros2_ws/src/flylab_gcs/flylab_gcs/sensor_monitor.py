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
from sensor_msgs.msg import CameraInfo, Imu, NavSatFix, PointCloud2

# (显示名, 话题, 消息类型) —— 与 sensors.launch.py 默认开启的传感器一一对应;
# 某路传感器被 launch 参数关闭时对应心跳恒为 None (从未收到), 不算异常
# 相机路用 camera_info 作心跳代理: 与 image_raw 同戳同帧发布 (见
# airsim_camera.cpp 的 build_camera_info), 节奏完全一致而载荷仅几百字节,
# 监视不必白拷整幅 MB 级图像 (门控注册表 'needs' 字段引用这里的显示名);
# 相机通道的心跳回调校验 width>0 —— UE 端相机被移除后响应为零尺寸,
# 无画面的 camera_info 不算该路在线 (与拉图探测判据一致)
_SENSOR_TOPICS = [
    ('场景图', '/airsim/cam/left_cam/camera_info', CameraInfo),
    ('右相机', '/airsim/cam/right_cam/camera_info', CameraInfo),
    ('深度图', '/airsim/cam/depth_cam/camera_info', CameraInfo),
    ('EGO 深度', '/airsim/cam/ego_cam/camera_info', CameraInfo),
    ('YOPO 图', '/airsim/cam/front_cam/camera_info', CameraInfo),
    ('YOPO 深度', '/airsim/cam/yopo_cam/camera_info', CameraInfo),
    ('UAST 图', '/airsim/cam/uast_cam/camera_info', CameraInfo),
    ('UAST 深度', '/airsim/cam/uast_cam/depth_camera_info', CameraInfo),
    ('IMU', '/airsim/imu/data', Imu),
    ('里程计', '/airsim/odom', Odometry),
    ('GPS', '/airsim/gps', NavSatFix),
    ('雷达', '/airsim/lidar/points_raw', PointCloud2),
]

# 话题在线判定阈值: 数据龄超过该值视为断流。最低频的雷达 10Hz 周期
# 0.1s, 留 15 个扫描周期裕量, UE 卡顿/单帧抖动不误报
STALE_S = 1.5


class SensorMonitor:
    """传感数据心跳表: 各话题距上次收到数据的时长。"""

    def __init__(self):
        qos = QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=1,
                         reliability=QoSReliabilityPolicy.BEST_EFFORT)
        self.node = rclpy.create_node('sensor_monitor')
        self._last = {name: None for name, _, _ in _SENSOR_TOPICS}
        for name, topic, typ in _SENSOR_TOPICS:
            self.node.create_subscription(
                typ, topic, self._make_touch(name, typ), qos)

    def _make_touch(self, name, typ):
        """生成心跳回调: 常规通道收到即记时刻; 相机通道 (CameraInfo 代理)
        额外校验 width>0 才算在线 —— UE 端相机被移除后传感层收到的响应
        为零尺寸, 无画面的元数据不代表图像流可用。"""
        if typ is CameraInfo:
            def cb(msg, n=name):
                if msg.width > 0:
                    self._last[n] = time.monotonic()
        else:
            def cb(_msg, n=name):
                self._last[n] = time.monotonic()
        return cb

    def ages(self):
        """显示名 -> 距上次收到数据的秒数 (None = 从未收到)。"""
        now = time.monotonic()
        return {n: (None if t is None else now - t)
                for n, t in self._last.items()}

    def missing(self, names):
        """names (显示名) 中数据从未收到或断流超 STALE_S 的通道列表,
        供算法/链路菜单门控 (空列表 = 全部就绪)。"""
        ages = self.ages()
        return [n for n in names
                if ages.get(n) is None or ages[n] > STALE_S]

    def spin(self, budget=16):
        """排空就绪回调 (上限 budget): 由主轮询在 GUI 线程驱动, 异常即停本拍。"""
        for _ in range(budget):
            try:
                rclpy.spin_once(self.node, timeout_sec=0)
            except Exception:
                break

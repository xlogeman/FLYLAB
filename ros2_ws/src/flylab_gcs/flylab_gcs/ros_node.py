#!/usr/bin/env python3
"""地面站 ROS2 节点 —— 集中所有 ROS 通信，与界面代码解耦。

界面通过 get_annotations() 轮询取模型标注、调用 publish_* 发指令，
不直接接触任何 rclpy 对象。将来加订阅/发布只改这里。
"""
import json
import threading
import time
from array import array

import numpy as np
import rclpy
from geometry_msgs.msg import Quaternion, Twist
from rclpy.node import Node
from rclpy.qos import (HistoryPolicy, QoSProfile, ReliabilityPolicy)
from sensor_msgs.msg import Image, PointCloud2
from std_msgs.msg import Bool, Float64, Float64MultiArray, String

from . import config
from .latched_sync import LATCHED_QOS, LatchedPublisher
from .overlay import parse_message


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
            return self._ros.debug(msg, *a, **kw)
        except Exception:
            pass    # 日志异常永不炸调用方线程 (飞控/抓取线程曾因此崩溃)
        self._tee('DEBUG', msg)

    def info(self, msg, *a, **kw):
        try:
            return self._ros.info(msg, *a, **kw)
        except Exception:
            pass
        self._tee('INFO', msg)

    def warning(self, msg, *a, **kw):
        try:
            return self._ros.warning(msg, *a, **kw)
        except Exception:
            pass
        self._tee('WARNING', msg)

    def error(self, msg, *a, **kw):
        try:
            return self._ros.error(msg, *a, **kw)
        except Exception:
            pass
        self._tee('ERROR', msg)

    def fatal(self, msg, *a, **kw):
        try:
            return self._ros.fatal(msg, *a, **kw)
        except Exception:
            pass
        self._tee('FATAL', msg)


class DisplayForwarder(threading.Thread):
    """显示帧转发线程 —— 大图序列化/publish 从 GUI 线程整体挪出。

    RELIABLE 大图 publish() 可能阻塞等 ACK (实测曾把 GUI 定时器拖到 ~5Hz),
    故独立成线程: GUI 线程只往单槽放最新帧引用, 本线程按固定频率发布;
    上一帧没发完就跳过本轮 —— 最新帧优先, 慢了就丢帧, 永不积压。
    线程持有独立 node, 无订阅者时不序列化。
    """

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


class GroundStationNode(Node):
    def __init__(self):
        super().__init__('ground_station')

        # 日志分流: get_logger() 返回包装器, 终端照常 + 可挂界面日志框
        self._tee_logger = TeeLogger(super().get_logger())

        # 算法启停指令 (工具按钮按下/抬起时发)
        self.cmd_pub = self.create_publisher(String, config.CMD_TOPIC, 10)

        # 模型输出叠加: 各算法节点发 JSON 标注, 按算法分组存放互不干扰
        self.anno_groups = {}
        self.create_subscription(
            String, config.ANNOTATION_TOPIC, self._anno_cb, 10)

        # 显示画面转发: 独立线程负责, 界面只放最新帧引用 (见 DisplayForwarder)
        self.display_forwarder = DisplayForwarder()
        self.display_forwarder.start()

        # 相机机体系姿态 (ArUco 降落云台泛化): 当前显示相机相对机体的姿态
        # 四元数, 界面线程按 10Hz 调 publish_cam_orientation() 发布
        self.gimbal_pub = self.create_publisher(
            Quaternion, config.GIMBAL_STATE_TOPIC, 30)

        # latched 参数同步管道 (声明表见 latched_sync.LATCHED_PARAMS):
        # 码边长/朝向偏置/字典/分形/人脸任务/追踪俯角距离/FOV/机头跟随
        # 开关统一按声明创建发布器, publish_param(key, v) 编码发布;
        # 各参数 "未动过不发布" 约定见 latched_sync 模块注释
        self._latched = LatchedPublisher(self)

        # 目标追踪 ROI (框选/清除两种 JSON 载荷, 非声明表参数): 独立
        # 发布器, 同样遵守 latched 约定 (后启动节点一接入拿到当前框选)
        self.track_roi_pub = self.create_publisher(
            String, config.TRACK_ROI_TOPIC, LATCHED_QOS)

        # 算法输出帧率统计 (标注消息到达频率, 供画面 HUD 显示)
        self._anno_count = 0
        self._anno_t = time.monotonic()
        self._anno_last_rx = 0.0
        self.anno_fps = 0.0

        # 降落节点状态回传: 记最新状态 + 递增序号, 界面按序号变化取事件
        # (不漏 "成功" 这类瞬时状态)
        self._landing_status = ''
        self._landing_status_seq = 0
        self.create_subscription(
            String, config.LANDING_STATUS_TOPIC, self._landing_status_cb, 10)

        # 目标追踪反控状态回传: 同降落/遥控状态回传模式 (engaged/idle/failed)
        self._track_status = ''
        self._track_status_seq = 0
        self.create_subscription(
            String, config.TRACK_STATUS_TOPIC, self._track_status_cb, 10)

        # 算法输出面板数据 (右栏): JSON 按 src 分组 (detect/landing),
        # 各存最新一条, 界面轮询 get_algo_info() 取用
        self.algo_info = {}
        self.create_subscription(
            String, config.ALGO_INFO_TOPIC, self._algo_info_cb, 10)

        # 深度估计悬停读数: 订阅 yolo_depth_node 的降采样深度图 (16UC1,
        # 毫米, best-effort)。单槽存最新帧引用 (GIL 下引用替换原子, 界面
        # 线程悬停查询无锁); 深度节点没跑时话题静默, 查询按新鲜度返回 None
        self._depth_map = None   # (uint16 ndarray [h, w] 毫米, monotonic 时刻)
        self.create_subscription(
            Image, config.DEPTH_MAP_TOPIC, self._depth_map_cb,
            QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                       history=HistoryPolicy.KEEP_LAST, depth=2))

        # 手动遥控: 归一化遥控量发布 (双摇杆, -1..1) + 遥控节点状态回传
        self.teleop_cmd_pub = self.create_publisher(
            Twist, config.TELEOP_CMD_TOPIC, 10)
        self._teleop_status = ''
        self._teleop_status_seq = 0
        self.create_subscription(
            String, config.TELEOP_STATUS_TOPIC, self._teleop_status_cb, 10)

        # CBF 安全滤波开关 (latched): 安全模式按钮下发, teleop_node 订阅;
        # latched 保证后启动的遥控节点一接入即拿到当前开关状态
        self.cbf_enable_pub = self.create_publisher(
            Bool, config.CBF_ENABLE_TOPIC, LATCHED_QOS)

        # CBF 障碍点云到达监测 (best-effort, 只记最近接收时刻): 安全模式
        # 开启前据此确认雷达链路有数据; 未拉起/断流时查询按新鲜度判 None
        self._cbf_pc_t = None
        self.create_subscription(
            PointCloud2, config.CBF_OBSTACLE_TOPIC, self._cbf_pc_cb,
            QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                       history=HistoryPolicy.KEEP_LAST, depth=2))

        # 遥控速度上限 (latched Float64MultiArray [v_xy, v_z]): 限速滑杆
        # 下发, teleop_node 收到即改写摇杆拉满时的换算上限; latched 保证
        # 后启动的遥控节点一接入即拿到当前滑杆值
        self.teleop_v_limit_pub = self.create_publisher(
            Float64MultiArray, config.TELEOP_V_LIMIT_TOPIC, LATCHED_QOS)

        # 航线飞行: 地图航点下发 (latched Float64MultiArray, 扁平
        # [n0,e0,a0, ...] 世界坐标 NED 米)。航点任何编辑变化即发布,
        # 执行节点订阅缓存为航线; "开始飞行"时机走 CMD_TOPIC 命令字
        self.route_wp_pub = self.create_publisher(
            Float64MultiArray, config.ROUTE_WAYPOINTS_TOPIC, LATCHED_QOS)

        # 航线执行节点状态回传: 同降落/遥控状态回传模式 (flying/idle/...)
        self._route_status = ''
        self._route_progress = (0, 0)   # (已到达点数, 航点总数)
        self._route_status_seq = 0
        self.create_subscription(
            String, config.ROUTE_STATUS_TOPIC, self._route_status_cb, 10)

        # 航向跟随的算法通道 (反控算法控制云台 + 机头跟随, 通道约定见
        # config): offboard 单写者原则下, 反控期间的偏航指令由算法节点
        # 自己注入, 地面站只提供师资与云台控制权。抓取器在界面侧构造,
        # 由界面经 set_gimbal_algo_forwarders() 挂转发槽
        self._gimbal_cmd_sink = None
        self._gimbal_follow_sink = None
        self._last_follow_req = None   # 最近一次跟随请求值 (日志只在变化时记)
        self.create_subscription(
            Float64MultiArray, config.GIMBAL_CMD_TOPIC, self._gimbal_cmd_cb, 10)
        self.create_subscription(
            Bool, config.GIMBAL_FOLLOW_REQ_TOPIC, self._gimbal_follow_cb, 10)

        # 跟随误差广播 (latched): 反卷后的云台偏航 (视线世界方位 − 航向,
        # 右+; NaN=未跟随)。算法订阅后 yaw_rate = KP × err 注入自身
        # sendVelocityFRDYawRate 即完成跟随接入, 后启动的节点一接入即
        # 拿到当前值
        self.gimbal_yaw_err_pub = self.create_publisher(
            Float64, config.GIMBAL_YAW_ERR_TOPIC, LATCHED_QOS)
        self._yaw_err_last = float('nan')
        self._yaw_err_was_none = True
        self._yaw_err_pub_t = 0.0   # 最近发布时刻 (保活节流)

    def get_logger(self):
        """覆盖 Node.get_logger: 返回分流日志器 (终端照常 + 界面日志框)。"""
        return self._tee_logger

    def set_log_sink(self, sink):
        """界面注册日志回调: 每条日志额外回调 sink(level, text)。
        可能从任意线程触发 (如抓取线程), 界面侧须投递到 GUI 线程。"""
        self._tee_logger.set_sink(sink)

    def _landing_status_cb(self, msg):
        self._landing_status = msg.data.strip()
        self._landing_status_seq += 1

    def _track_status_cb(self, msg):
        self._track_status = msg.data.strip()
        self._track_status_seq += 1

    def get_track_status(self):
        """返回 (最新反控状态, 事件序号); 序号变化 = 有新状态事件。"""
        return self._track_status, self._track_status_seq

    def publish_param(self, key, value):
        """按 latched 声明表发布参数 (key 见 latched_sync.LATCHED_PARAMS):
        算法信息面板/云台滑杆等界面控件统一的参数下发入口, 话题与编码
        由声明表决定。"""
        self._latched.publish(key, value)

    def publish_track_follow(self, on):
        """发布目标追踪反控机头跟随开关 (latched): True=机头跟随视线,
        False=机头保持航向仅转云台。仅目标追踪反控中由跟随按钮调用。"""
        self._latched.publish('track_follow', bool(on))

    def _teleop_status_cb(self, msg):
        self._teleop_status = msg.data.strip()
        self._teleop_status_seq += 1

    def _algo_info_cb(self, msg):
        """算法输出面板数据: JSON 解析失败静默 (节点端保证 schema)。"""
        try:
            data = json.loads(msg.data)
        except Exception:
            return
        src = data.get('src')
        if src:
            self.algo_info[src] = {'data': data, 't': time.monotonic()}

    def get_algo_info(self):
        """各来源 (src) 最新一条面板数据 {src: {data, t}}。"""
        return self.algo_info

    # ---------- 深度估计悬停读数 ----------

    def _depth_map_cb(self, msg):
        """深度图 (16UC1 毫米): 解码为 uint16 ndarray, 单槽缓存最新帧。
        编码不符/尺寸不齐静默丢弃 (节点端保证 schema)。"""
        if msg.encoding != '16UC1' or msg.width == 0 or msg.height == 0:
            return
        try:
            arr = np.frombuffer(msg.data, np.uint16)
        except Exception:
            return
        if arr.size != msg.width * msg.height:
            return
        self._depth_map = (
            arr.reshape(msg.height, msg.width), time.monotonic())

    def get_depth_at(self, x, y, frame_w, frame_h):
        """鼠标悬停查询: 显示帧像素 (x, y) 处的深度 (米), 无新鲜数据返回 None。

        深度图按 map_scale 缩小过, 坐标按显示帧尺寸折算后最近邻采样
        (半像素级偏差对悬停读数无影响); 超过 DEPTH_MAP_FRESH_SEC 未更新
        视为深度节点已停, 返回 None 让界面隐藏气泡。回调在 ROS 线程更新
        本槽、GUI 线程读取, ndarray 引用替换 + 元组不可变, 无需加锁。
        frame_w/h 为显示帧尺寸 (调用方保证有画面, 为正)。"""
        item = self._depth_map
        if item is None:
            return None
        arr, t = item
        if time.monotonic() - t > config.DEPTH_MAP_FRESH_SEC:
            return None
        mh, mw = arr.shape
        mx = int(x * mw / frame_w)
        my = int(y * mh / frame_h)
        if 0 <= mx < mw and 0 <= my < mh:
            return float(arr[my, mx]) / 1000.0
        return None

    def publish_teleop_twist(self, fwd, right, up, yaw_left):
        """发布归一化遥控量 (-1..1): fwd 前+ / right 右+ / up 升+ / yaw_left 左转+。
        teleop_node 侧按各自速度上限换算成机体系速度 + 偏航角速率。"""
        t = Twist()
        t.linear.x = float(fwd)
        t.linear.y = float(right)
        t.linear.z = float(up)
        t.angular.z = float(yaw_left)
        self.teleop_cmd_pub.publish(t)

    def get_teleop_status(self):
        """返回 (最新遥控状态, 事件序号); 序号变化 = 有新状态事件。"""
        return self._teleop_status, self._teleop_status_seq

    def publish_cbf_enable(self, on):
        """发布 CBF 安全滤波开关 (latched Bool): True=遥控指令防碰撞偏转。
        teleop_node 收 True 才启用内嵌滤波, 点云/速度数据不可用时自动直通。"""
        m = Bool()
        m.data = bool(on)
        self.cbf_enable_pub.publish(m)

    def _cbf_pc_cb(self, _msg):
        self._cbf_pc_t = time.monotonic()

    def get_cbf_pc_age(self):
        """障碍降采样点云距最近一帧的秒数; 从未收到过返回 None。
        供安全模式开启前确认激光雷达链路在线。"""
        if self._cbf_pc_t is None:
            return None
        return time.monotonic() - self._cbf_pc_t

    def publish_teleop_v_limit(self, v_xy, v_z):
        """发布遥控速度上限 (latched Float64MultiArray [v_xy, v_z], m/s):
        teleop_panel 限速滑杆拖动时下发, teleop_node 改写摇杆拉满时的
        换算上限。"""
        m = Float64MultiArray()
        m.data = [float(v_xy), float(v_z)]
        self.teleop_v_limit_pub.publish(m)

    def _route_status_cb(self, msg):
        """航线执行状态 (JSON {"state":..., "done":..., "total":...}):
        解析失败静默 (节点端保证 schema)。"""
        try:
            data = json.loads(msg.data)
            state = str(data.get('state', ''))
            done = int(data.get('done', 0))
            total = int(data.get('total', 0))
        except Exception:
            return
        self._route_status = state
        self._route_progress = (done, total)
        self._route_status_seq += 1

    def get_route_status(self):
        """返回 (最新航线执行状态, (已到达点数, 航点总数), 事件序号);
        序号变化 = 有新状态事件。"""
        return self._route_status, self._route_progress, self._route_status_seq

    def publish_route_waypoints(self, waypoints):
        """下发地图航点 (latched): waypoints 为 [[north, east, alt]] 世界
        坐标 (米) 列表, 编码为扁平数组发布。空列表 = 清除执行节点航线
        (latched 旧航线会一直投递给后启动节点, 清空须显式发布空数组)。"""
        m = Float64MultiArray()
        flat = []
        for wp in waypoints:
            flat.extend(float(v) for v in wp[:3])
        m.data = flat
        self.route_wp_pub.publish(m)

    # ---------- 航向跟随的算法通道 ----------

    def set_gimbal_algo_forwarders(self, cmd_sink, follow_sink):
        """界面注册算法通道转发槽 (抓取器方法, 回调在 GUI 线程执行):
        cmd_sink(yaw_rate, pitch_rate) / follow_sink(on)。"""
        self._gimbal_cmd_sink = cmd_sink
        self._gimbal_follow_sink = follow_sink

    def _gimbal_cmd_cb(self, msg):
        """算法云台指令 [yaw_rate, pitch_rate] (°/s): 转发抓取器 (复用
        摇杆速率通道与限位标红); 同时兼作算法 follow 的心跳。"""
        if self._gimbal_cmd_sink is None or not msg.data:
            return
        data = list(msg.data)
        self._gimbal_cmd_sink(float(data[0]),
                              float(data[1]) if len(data) > 1 else 0.0)

    def _gimbal_follow_cb(self, msg):
        """算法跟随请求 (Bool): 转发抓取器开/关相机侧反卷。请求含 0.5s
        保活重发 (算法侧自愈地面站悄悄退出的失步), 日志只在变化时记。"""
        if self._gimbal_follow_sink is None:
            return
        self._gimbal_follow_sink(bool(msg.data))
        if bool(msg.data) != self._last_follow_req:
            self._last_follow_req = bool(msg.data)
            self.get_logger().info(
                f'航向跟随请求 (算法来源): {"开启" if msg.data else "关闭"}')

    def publish_gimbal_yaw_err(self, err):
        """广播航向跟随误差 (度, 右+); err=None (未跟随/测量过期) 发 NaN。
        变化即发布, 未变化每 1s 保活重发 (算法侧据此判新鲜度 —— 地面站
        挂掉/轮询停摆不会留下永远"新鲜"的旧误差驱使飞机持续转向);
        latched 让后启动的算法即拿当前值。"""
        now_m = time.monotonic()
        keep = now_m - self._yaw_err_pub_t >= 1.0
        if err is None:
            if self._yaw_err_was_none and not keep:
                return
            self._yaw_err_was_none = True
            self._yaw_err_last = float('nan')
        else:
            val = float(err)
            if not self._yaw_err_was_none and \
                    val == self._yaw_err_last and not keep:
                return
            self._yaw_err_was_none = False
            self._yaw_err_last = val
        m = Float64()
        m.data = self._yaw_err_last
        self.gimbal_yaw_err_pub.publish(m)
        self._yaw_err_pub_t = now_m

    def _anno_cb(self, msg):
        parsed = parse_message(msg.data)
        if parsed is None:
            return
        algo, items = parsed
        self.anno_groups[algo] = items
        # 输出帧率: 每 0.5s 结算一次滑动窗口; 同时记最近到达时刻
        # (get_algo_fps 据此判流, 超过 1s 无消息 HUD 解算行隐藏)
        self._anno_count += 1
        now = time.monotonic()
        self._anno_last_rx = now
        if now - self._anno_t >= 0.5:
            self.anno_fps = self._anno_count / (now - self._anno_t)
            self._anno_count = 0
            self._anno_t = now

    def reset_session(self):
        """连接纪元 (0->1) 会话重置 (界面线程调用): 清算法标注缓存与深度
        悬停缓存。断连再连上视为换了飞机/UE 重启, 上一架飞机的叠加标注
        继续显示会误导; 新标注随算法节点输出自动回填。"""
        self.anno_groups.clear()
        self.anno_fps = 0.0
        # 标注最近到达时刻归零: get_algo_fps() 立即判断流 (HUD 解算行
        # 隐藏), 不留旧飞机的"新鲜"帧率
        self._anno_last_rx = 0.0
        self._depth_map = None

    # ---------- 供界面调用 ----------

    def get_annotations(self):
        """合并所有算法的标注 (每组独立替换, 无消息的组自然消失)。"""
        out = []
        for items in self.anno_groups.values():
            out.extend(items)
        return out

    def clear_annotations(self):
        """立即清空所有算法标注 (取消算法时界面先清, 不等节点响应)。"""
        self.anno_groups.clear()

    def clear_annotation_group(self, algo):
        """清除单个算法分组的标注 (算法停止/切换时立即清, 不等节点
        响应; 节点停止指令的异步 clear 到达前防止旧标注残屏)。"""
        self.anno_groups.pop(algo, None)

    def get_algo_fps(self):
        """算法输出帧率 (标注消息到达频率); 超过 1s 无消息视为 0。"""
        if time.monotonic() - self._anno_last_rx > 1.0:
            return 0.0
        return self.anno_fps

    def get_landing_status(self):
        """返回 (最新降落状态, 事件序号); 序号变化 = 有新状态事件。"""
        return self._landing_status, self._landing_status_seq

    def publish_cmd(self, cmd, quiet=False):
        """发布算法启停等字符串指令; quiet=True 不打日志 (重发指令降噪)。"""
        self.cmd_pub.publish(String(data=cmd))
        if not quiet:
            self.get_logger().info(f'发布指令: {cmd}')

    def publish_cam_orientation(self, q):
        """发布当前显示相机相对机体的姿态四元数 (x, y, z, w, 相机 NED 体约定)。
        q 为 None (非 AirSim 源 / 尚无位姿数据) 时不发布 —— 订阅方超时后
        自动回退刚性下视假设, 无需特殊处理。"""
        if q is None:
            return
        msg = Quaternion()
        msg.x, msg.y, msg.z, msg.w = q
        self.gimbal_pub.publish(msg)

    def publish_camera_fov(self, deg):
        """发布当前相机视场角 (度) 供算法节点同步估算内参。
        deg 为 None (尚未连上 AirSim / 非 AirSim 源) 时不发布 —— 连上后
        抓取线程已采纳相机真实 FOV, 节点启动即能同步。周期重发兜底由
        main_window 的 LatchedKeepalive 负责。"""
        if deg is not None:
            self._latched.publish('camera_fov', deg)

    def publish_track_roi(self, x, y, w, h):
        """发布追踪目标框选区域 (显示帧像素, 与转发帧同一坐标系),
        供 yolo_track_node 锁定目标外观。"""
        msg = String()
        msg.data = json.dumps({'roi': [int(x), int(y), int(w), int(h)]})
        self.track_roi_pub.publish(msg)

    def publish_track_roi_reset(self):
        """清除追踪目标框选: latched 话题上旧 ROI 会一直投递给后启动的
        节点, 停止追踪算法时发 reset 让节点同步清掉缓存。"""
        msg = String()
        msg.data = json.dumps({'reset': True})
        self.track_roi_pub.publish(msg)

    def set_display_frame(self, arr):
        """把当前显示的帧 (BGR ndarray) 交给转发线程 (O(1) 引用传递)。
        真正的 tobytes/序列化/publish 在 DisplayForwarder 线程完成。"""
        self.display_forwarder.set_frame(arr)

    def take_fwd_stats(self):
        """取统计窗口内的实际转发帧数 (取后清零, 供界面断流告警)。"""
        return self.display_forwarder.take_fwd_stats()

    def shutdown(self):
        """停止转发线程 (先于 rclpy.shutdown(), 等线程退出防止退出栈 RCLError)。"""
        forwarder = self.display_forwarder
        forwarder.stop()
        forwarder.join(timeout=1.0)

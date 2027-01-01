import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
import std_msgs.msg
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped, Point, PointStamped
from cv_bridge import CvBridge
from threading import Lock
from sensor_msgs.msg import PointCloud2, PointField, Image
from sensor_msgs_py import point_cloud2
from visualization_msgs.msg import Marker, MarkerArray


import cv2
import os
import time
import torch
import numpy as np
import argparse
from ruamel.yaml import YAML
from scipy.spatial.transform import Rotation as R

from quadrotor_msgs.msg import PositionCommand
from policy.uast_network import UASTNetworkTrack
from policy.poly_solver import *
from policy.state_transform import *

try:
    from torch2trt import TRTModule
except ImportError:
    print("tensorrt not found.")


class UASTNet(Node):
    def __init__(self, config, weight):
        self.config = config
        rclpy.init()
        super().__init__('uast_net2')
        self.tf_broadcaster = TransformBroadcaster(self)
        # load params
        base_dir = os.path.dirname(os.path.abspath(__file__))
        cfg = YAML().load(open(os.path.join(base_dir, "config/traj_opt.yaml"), 'r'))
        self.cfg = cfg
        self.height = cfg['image_height']
        self.width = cfg['image_width']
        self.mask_height = int(cfg["mask_height"])
        self.mask_width = int(cfg["mask_width"])
        self.min_dis, self.max_dis = 0.04, 20.0
        self.scale = {'435': 0.001, 'simulation': 1.0}.get(self.config['env'], 1.0)
        self.goal = np.array(self.config['goal'])
        self.plan_from_reference = self.config['plan_from_reference']
        self.use_trt = self.config['use_tensorrt']
        self.verbose = self.config['verbose']
        self.visualize = self.config['visualize']
        self.Rotation_bc = R.from_euler('ZYX', [0, self.config['pitch_angle_deg'], 0], degrees=True).as_matrix()
        self.device = "cuda" if torch.cuda.is_available() else "cpu"

        # variables
        self.bridge = CvBridge()
        self.odom = Odometry()
        self.odom_init = False
        self.last_yaw = 0.0
        self.ctrl_dt = 0.02
        self.ctrl_time = None
        self.desire_init = False
        self.arrive = False
        self.wait_mode = True   # 等待模式: 起飞后原地悬停, 直到地面站分割
                                # 点选生效 (首个有效掩膜) 才转入跟踪
        self.desire_pos = None
        self.desire_vel = None
        self.desire_acc = None
        self.optimal_poly_x = None
        self.optimal_poly_y = None
        self.optimal_poly_z = None
        self.lock = Lock()
        self.last_control_msg = None
        self.state_transform = StateTransform()
        self.lattice_primitive = LatticePrimitive.get_instance(cfg)
        self.traj_time = self.lattice_primitive.segment_time

        # eval
        self.time_forward = 0.0
        self.time_process = 0.0
        self.time_prepare = 0.0
        self.time_interpolation = 0.0
        self.time_visualize = 0.0
        self.count = 0
        self.pos = self.goal * 1.0
        self.noisy_goal = self.goal * 1.0
        # 目标位置估计滤波 (抗掩膜-深度错帧抖动, 见 update_target_goal):
        # EMA 低通 + 跳变门限。掩膜来自地面站显示流 (滞后深度 100~300ms),
        # 飞机一动掩膜就套在背景上, 单帧估计会乱跳, 不滤则航向/轨迹跟着抖
        self.goal_filtered = None    # 滤波后的目标位置估计
        self.goal_alpha = 0.35       # EMA 系数: 0.35 ≈ 3 帧时间常数
        self.goal_jump_gate = 3.0    # 与当前估计差 >3m 判为错帧, 丢弃
        self.goal_reject_n = 0       # 连续跳变拒绝计数 (≥5 判定目标真转移, 硬复位)

        # 目标掩膜 (地面站 yolo_segment_node 分割点选输出, /flylab/seg_target_mask):
        # 替代原人形种子注入 + RGB 认人 —— 掩膜即目标区域, 配合干净深度
        # 反推目标世界坐标; 断流 > mask_timeout 或全零帧视为丢失
        self.seg_mask = None            # 最新掩膜 (mono8, 原图分辨率)
        self.seg_mask_time = 0.0        # 最新掩膜到达时间 (time.time)
        self.last_mask_time = 0.0       # 最近一次"有效非零掩膜"时间 (丢失判定)
        self.mask_timeout = 0.5         # 丢失判定窗口 (秒)
        self.mask_lock = Lock()
        self.depth_share = None
        self.depth_mask = None
        self.depth_share_lock = Lock()

        if self.use_trt:
            self.policy = TRTModule()
            self.policy.load_state_dict(torch.load(weight))
        else:
            state_dict = torch.load(weight, weights_only=True)
            self.policy = UASTNetworkTrack()
            self.policy.load_state_dict(state_dict)
            self.policy = self.policy.to(self.device)
            self.policy.eval()
        self.warm_up()

        # ros publisher
        self.lattice_traj_pub = self.create_publisher(PointCloud2, "/uast/lattice_trajs_visual", 1)
        self.best_traj_pub = self.create_publisher(PointCloud2, "/uast/best_traj_visual", 1)
        self.all_trajs_pub = self.create_publisher(PointCloud2, "/uast/trajs_visual", 1)
        self.depth_vis_target_pub = self.create_publisher(Image, "/uast/depth_vis_target", 1)
        self.mask_vis_target_pub = self.create_publisher(Image, "/uast/mask_vis_target", 1)
        self.rgb_vis_target_pub = self.create_publisher(Image, "/uast/rgb_vis_target", 1)
        self.ctrl_pub = self.create_publisher(PositionCommand, self.config["ctrl_topic"], 1)
        # ros subscriber
        self.odom_sub = self.create_subscription(Odometry, self.config['odom_topic'], self.callback_odometry, 1)
        self.depth_sub = self.create_subscription(Image, self.config['depth_topic'], self.callback_depth, 1)
        self.rgb_sub = self.create_subscription(Image, self.config['rgb_topic'], self.callback_rgb, 1)
        # 目标实例掩膜 (地面站分割点选, flylab_vision yolo_segment_node 发布)。
        # QoS 必须 best_effort: 发布端是 KeepLast(1) best_effort 传感器流,
        # 默认 reliable 会 RELIABILITY 不兼容被拒收 (两端互发警告且收不到帧)
        self.mask_sub = self.create_subscription(
            Image, self.config['mask_topic'], self.callback_target_mask,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        # self.goal_sub = self.create_subscription(PoseStamped, "/move_base_simple/goal", self.callback_set_goal_point, 1)
        self.goal_sub = self.create_subscription(Odometry, self.config['target_topic'], self.callback_set_goal, 1)
        self.fov_pub = self.create_publisher(PointCloud2, "/sensor_fov", 1)
        # 添加目标点发布器
        self.goal_point_pub = self.create_publisher(PointStamped, "/uast/goal_point", 1)

        # 初始化可视化的FoV
        self.init_fov_visual()

        # 添加用于显示筛选后odom轨迹的publisher
        self.filtered_traj_pub = self.create_publisher(PointCloud2, "/uast/filtered_traj", 1)
        self.trajectory_points = []  # 存储轨迹点的列表
        # 初始化上次发布的位置和标记
        self.last_published_pos = None
        self.filtered_odom_first_pub = False
        self.position_threshold = 0.5  # 距离阈值，单位：米

        self.Rotation_wc = None

        # ros timer
        time.sleep(1.0)  # wait connection...
        self.timer_ctrl = self.create_timer(self.ctrl_dt, lambda: self.control_pub(None))
        self.create_timer(0.1, lambda: self.pub_goal_point(None))
        print("UAST Net Node Ready!")
        try:
            rclpy.spin(self)
        except KeyboardInterrupt:
            pass
        finally:
            self.destroy_node()
            rclpy.try_shutdown()
    
    def pub_goal_point(self,_timer):
        """发布目标点位置作为PointStamped消息"""
        goal_msg = PointStamped()
        goal_msg.header.stamp = self.get_clock().now().to_msg()
        goal_msg.header.frame_id = 'world'  # 使用与其他可视化相同的坐标系
        goal_msg.point.x = float(self.noisy_goal[0])
        goal_msg.point.y = float(self.noisy_goal[1])
        goal_msg.point.z = float(self.noisy_goal[2])
        self.goal_point_pub.publish(goal_msg)
    
    def init_fov_visual(self):
        # 从配置文件中读取相机参数
        fx = self.cfg['camera']['fx']
        fy = self.cfg['camera']['fy']
        cx = self.cfg['camera']['cx']
        cy = self.cfg['camera']['cy']
        image_width = self.cfg['camera']['image_width']
        image_height = self.cfg['camera']['image_height']
        max_depth_dist = self.cfg['camera']['max_depth_dist'] / 4  # 不直接看到最远的地方(20m)，直接只可视化20/4=5m的范围

        # 计算 FoV 顶点（相机坐标系下）
        self.fov_node = [
            np.array([0, 0, 0]),  # 相机位置
            np.array([max_depth_dist,(image_width - cx) * max_depth_dist / fx, (image_height - cy) * max_depth_dist / fy]),  # 左上角
            np.array([max_depth_dist, (0 - cx) * max_depth_dist / fx, (image_height - cy) * max_depth_dist / fy]),  # 右上角
            np.array([max_depth_dist, (0 - cx) * max_depth_dist / fx, (0 - cy) * max_depth_dist / fy]),  # 右下角
            np.array([max_depth_dist, (image_width - cx) * max_depth_dist / fx,  (0 - cy) * max_depth_dist / fy]),  # 左下角
        ]

        # 初始化 Marker
        self.markerNode_fov = Marker()
        self.markerNode_fov.header.frame_id = "uast"
        self.markerNode_fov.type = Marker.SPHERE_LIST
        self.markerNode_fov.ns = "fov_nodes"
        self.markerNode_fov.scale.x = 0.05
        self.markerNode_fov.scale.y = 0.05
        self.markerNode_fov.scale.z = 0.05
        self.markerNode_fov.color.r = 0.0
        self.markerNode_fov.color.g = 0.8
        self.markerNode_fov.color.b = 1.0
        self.markerNode_fov.color.a = 1.0

        self.markerEdge_fov = Marker()
        self.markerEdge_fov.header.frame_id = "uast"
        self.markerEdge_fov.type = Marker.LINE_LIST
        self.markerEdge_fov.ns = "fov_edges"
        self.markerEdge_fov.scale.x = 0.05
        self.markerEdge_fov.color.r = 0.5
        self.markerEdge_fov.color.g = 0.0
        self.markerEdge_fov.color.b = 0.0
        self.markerEdge_fov.color.a = 1.0

        # ROS 发布器
        self.fov_visual_pub = self.create_publisher(MarkerArray, "/sensor_fov_visual", 1)
    
    def pub_fov_visual(self):
        if not self.odom_init:
            return
        
        # 更新 Marker
        self.markerNode_fov.points = []
        self.markerEdge_fov.points = []
        for node in self.fov_node:
            point = Point()
            point.x, point.y, point.z = map(float, node)
            self.markerNode_fov.points.append(point)

        # 添加边界线
        edges = [
            (0, 1), (0, 2), (0, 3), (0, 4),
            (1, 2), (2, 3), (3, 4), (4, 1)
        ]
        for edge in edges:
            self.markerEdge_fov.points.append(self.markerNode_fov.points[edge[0]])
            self.markerEdge_fov.points.append(self.markerNode_fov.points[edge[1]])

        # 发布 MarkerArray
        marker_array = MarkerArray()
        marker_array.markers.append(self.markerNode_fov)
        marker_array.markers.append(self.markerEdge_fov)
        self.fov_visual_pub.publish(marker_array)


    def callback_set_goal(self, data):
        # self.goal = np.asarray([data.pose.pose.position.x, data.pose.pose.position.y, 1])
        self.goal = np.asarray([data.pose.pose.position.x, data.pose.pose.position.y, data.pose.pose.position.z])
        # 修改：降低触发到达状态的距离阈值，从4.5米改为2米
        if np.linalg.norm(self.pos - self.noisy_goal) > 4.0:
            self.arrive = False
        # print(f"New Goal: ({data.pose.pose.position.x:.1f}, {data.pose.pose.position.y:.1f})")

    # the first frame
    def callback_odometry(self, data):
        self.odom = data
        tf = TransformStamped()
        tf.header = data.header
        tf.child_frame_id = 'uast'
        pos = data.pose.pose.position
        tf.transform.translation.x = pos.x
        tf.transform.translation.y = pos.y
        tf.transform.translation.z = pos.z
        tf.transform.rotation = data.pose.pose.orientation
        self.tf_broadcaster.sendTransform(tf)
        if not self.desire_init:
            self.desire_pos = np.array((self.odom.pose.pose.position.x, self.odom.pose.pose.position.y, self.odom.pose.pose.position.z))
            self.desire_vel = np.array((self.odom.twist.twist.linear.x, self.odom.twist.twist.linear.y, self.odom.twist.twist.linear.z))
            self.desire_acc = np.array((0.0, 0.0, 0.0))
            ypr = R.from_quat([self.odom.pose.pose.orientation.x, self.odom.pose.pose.orientation.y,
                               self.odom.pose.pose.orientation.z, self.odom.pose.pose.orientation.w]).as_euler('ZYX', degrees=False)
            self.last_yaw = ypr[0]
        self.odom_init = True

        self.pos = np.array((self.odom.pose.pose.position.x, self.odom.pose.pose.position.y, self.odom.pose.pose.position.z))
        # 到达判定: 距离 + 速度双条件。只看距离时, 6m/s 逼近在 5m 处突然
        # 切悬停, 惯性继续前滑从目标身上冲过去 (出视野丢失) —— 即"冲过头";
        # 要求速度已收敛 (<1.5m/s) 才算到达, 滑行由 TRACKING 多项式自然刹车
        vel = self.odom.twist.twist.linear
        speed = float(np.linalg.norm([vel.x, vel.y, vel.z]))
        if (np.linalg.norm(self.pos - self.noisy_goal) < 5 and not self.arrive
                and speed < 1.5):
            # print("Arrive!")
            self.arrive = True
        
        # 发布筛选后的odom数据
        current_pos = np.array([self.odom.pose.pose.position.x, self.odom.pose.pose.position.y, self.odom.pose.pose.position.z])
        
        if not self.filtered_odom_first_pub or np.linalg.norm(current_pos - self.last_published_pos) >= self.position_threshold:
            # 添加点到累积列表
            self.trajectory_points.append(current_pos)
            # if self.last_published_pos is not None:
            #     self.dis_count += np.linalg.norm(current_pos - self.last_published_pos)
                
            # 更新上次发布位置和标记
            self.last_published_pos = current_pos.copy()
            self.filtered_odom_first_pub = True
        
        # 创建点云消息
        header = std_msgs.msg.Header()
        header.stamp = self.get_clock().now().to_msg()
        header.frame_id = 'world'  # 使用与odom相同的坐标系
        # 转换点列表为点云格式
        points_array = np.array(self.trajectory_points, dtype=np.float32)
        # 创建PointCloud2消息
        point_cloud_msg = point_cloud2.create_cloud_xyz32(header, points_array.astype(np.float32))
        # 发布点云消息
        self.filtered_traj_pub.publish(point_cloud_msg)
        # print(f"dis_count: {self.dis_count:.2f}")


    def process_odom(self):
        # Rwb -> Rwc -> Rcw
        Rotation_wb = R.from_quat([self.odom.pose.pose.orientation.x, self.odom.pose.pose.orientation.y,
                                   self.odom.pose.pose.orientation.z, self.odom.pose.pose.orientation.w]).as_matrix()
        self.Rotation_wc = np.dot(Rotation_wb, self.Rotation_bc)
        Rotation_cw = self.Rotation_wc.T

        # vel and acc
        vel_w = self.desire_vel if self.plan_from_reference else np.array([self.odom.twist.twist.linear.x, self.odom.twist.twist.linear.y, self.odom.twist.twist.linear.z])
        vel_c = np.dot(Rotation_cw, vel_w)
        acc_w = self.desire_acc
        acc_c = np.dot(Rotation_cw, acc_w)

        # goal_dir
        # 目标位置添加高斯白噪声
        # goal_noise_sigma = 0.2  # 噪声标准差，可根据需要调整
        # noisy_goal = self.goal + np.random.normal(0, goal_noise_sigma, size=self.goal.shape)
        # noisy_goal = self.goal
        # print("Noisy Goal:", noisy_goal)
        # print("self.goal:", self.goal)
        # if self.is_mask_vis:
        #     self.noisy_goal = noisy_goal

        goal_w = self.noisy_goal - self.desire_pos
        goal_c = np.dot(Rotation_cw, goal_w)

        obs = np.concatenate((vel_c, acc_c, goal_c), axis=0).astype(np.float32)
        obs_norm = self.state_transform.normalize_obs(torch.from_numpy(obs[None, :]))
        return obs_norm.to(self.device, non_blocking=True)
    
    @torch.inference_mode()
    def callback_depth_pointcloud(self):
        if not self.odom_init:
            return

        # 1. 深度图处理
        with self.depth_share_lock:
            if self.depth_share is None:
                return
        
        depth = self.depth_share 

        # 2. 生成点云
        fu, fv = self.cfg['camera']['fx'], self.cfg['camera']['fy']
        cu, cv = self.cfg['camera']['cx'], self.cfg['camera']['cy']
        rows, cols = depth.shape
        u, v = np.meshgrid(np.arange(cols), np.arange(rows))  # 图像坐标系（左上角为原点）
        v = rows - 1 - v  # 翻转 v，使其从图像的下方开始
        u = cols - 1 - u  # 翻转 u，使其从图像的下方开始
        x = depth
        y = (u - cu) * depth / fu
        z = (v - cv) * depth / fv
        points_camera = np.stack((x, y, z), axis=-1).reshape(-1, 3) 

        valid_depth = np.logical_and(points_camera[:, 0] > 0, points_camera[:, 0] < self.max_dis)
        points_camera = points_camera[valid_depth]

        # 4. 生成点云消息
        header = std_msgs.msg.Header()
        header.stamp = self.get_clock().now().to_msg()
        header.frame_id = "uast"
        point_cloud_msg = point_cloud2.create_cloud_xyz32(header, points_camera.astype(np.float32))

        # 5. 发布点云
        self.fov_pub.publish(point_cloud_msg)

    # 添加发布2D地图的方法
    @staticmethod
    def _cv2_to_imgmsg(img, encoding, stamp, frame_id):
        """手动构造 sensor_msgs/Image, 绕过 cv_bridge 的发布方向转换。
        环境 pip 安装的 opencv-python 5.0 遮蔽系统 cv2, 与按 OpenCV4 编译的
        cv_bridge 类型表不兼容 —— cv2_to_imgmsg 对多通道 8bit (bgr8) 抛
        KeyError: 16 (mono8/32FC1 尚可但无版本保证), 故全部改为直接填字段。
        要求输入转连续内存; 像素布局与 encoding 一致 (调用方保证)。"""
        img = np.ascontiguousarray(img)
        msg = Image()
        msg.header.stamp = stamp
        msg.header.frame_id = frame_id
        msg.height, msg.width = img.shape[:2]
        msg.encoding = encoding
        msg.is_bigendian = False
        msg.step = img.shape[1] * img.itemsize * (img.shape[2] if img.ndim == 3 else 1)
        msg.data = img.tobytes()
        return msg

    def callback_target_mask(self, data):
        """地面站分割目标掩膜 (yolo_segment_node /flylab/seg_target_mask):
        mono8 原图分辨率, 255=目标。丢失帧为全零, 未选定时不发布 (断流) ——
        两者都按丢失处理 (见 target_locked)。"""
        try:
            mask = self.bridge.imgmsg_to_cv2(data, "mono8")
        except Exception:
            return
        with self.mask_lock:
            self.seg_mask = mask
            self.seg_mask_time = time.time()

    def target_locked(self):
        """目标是否处于有效锁定: 掩膜流在线 (断流 < mask_timeout, 覆盖
        "未选定不发" 与 "节点崩溃停发"), 且用于跟踪的最新掩膜有效非零
        (节点丢失时发全零帧)。"""
        if self.wait_mode or self.last_mask_time <= 0.0:
            return False
        return (time.time() - self.last_mask_time) < self.mask_timeout

    def get_target_mask(self):
        """取当前帧可用的目标掩膜: 新鲜 (< mask_timeout) 且非零。
        @return (mask|None): None = 本帧无有效目标 (丢失/断流/未选定)"""
        with self.mask_lock:
            mask, t = self.seg_mask, self.seg_mask_time
        if mask is None or (time.time() - t) > self.mask_timeout:
            return None
        if not np.any(mask):   # 节点丢失帧: 全零
            return None
        return mask

    def update_target_goal(self, depth, depth_mask):
        """掩膜区域 + 干净深度反推目标世界坐标 (替代原 RGB "深度吻合" 认人):
        掩膜即分割真值区域, 深度取掩膜内中值抗噪; 按 callback_depth_pointcloud
        同款 u/v 翻转约定反投影。驱动网络的 goal 输入与 arrive 重臂。"""
        ys, xs = np.nonzero(depth_mask > 0.5)
        d = depth[ys, xs]
        valid = np.isfinite(d) & (d > self.min_dis) & (d < self.max_dis)
        if np.count_nonzero(valid) < 30:
            return   # 掩膜内深度无效 (目标 mesh 未渲染/超远), 放弃本帧
        dist = float(np.median(d[valid]))
        # 图像坐标 -> 相机坐标: 本链路深度图约定 u/v 双翻转 (同点云生成)
        u = (self.width - 1 - xs[valid]).astype(np.float32)
        v = (self.height - 1 - ys[valid]).astype(np.float32)
        uc, vc = float(u.mean()), float(v.mean())
        fx, fy = self.cfg['camera']['fx'], self.cfg['camera']['fy']
        cx, cy = self.cfg['camera']['cx'], self.cfg['camera']['cy']
        target_camera = np.array([dist, (uc - cx) * dist / fx, (vc - cy) * dist / fy])
        drone_position = np.array([self.odom.pose.pose.position.x,
                                   self.odom.pose.pose.position.y,
                                   self.odom.pose.pose.position.z])
        # 世界->相机旋转: 本函数在 process_odom (网络推理阶段) 之前调用,
        # 不能依赖那里的 self.Rotation_wc 赋值 (首帧为 None 会崩), 此处
        # 直接按当前姿态实时计算
        Rotation_wb = R.from_quat([self.odom.pose.pose.orientation.x, self.odom.pose.pose.orientation.y,
                                   self.odom.pose.pose.orientation.z, self.odom.pose.pose.orientation.w]).as_matrix()
        Rotation_wc = np.dot(Rotation_wb, self.Rotation_bc)
        target_world = np.dot(Rotation_wc, target_camera) + drone_position
        self.last_mask_time = time.time()

        # 到达重臂 / 等待解锁: 用原始估计且必须在滤波之前 —— 错帧拒绝路径
        # (下面的跳变门限) 不能跳过它们, 否则目标丢失走远再回来后, 新估计
        # 一直被旧滤波值拒绝, arrive 永不解除 / 目标点冻结在旧位置,
        # 飞机锁死原地悬停看着目标也不飞
        if np.linalg.norm(self.pos - target_world) > 4.0:
            self.arrive = False
        if self.wait_mode:
            self.wait_mode = False
            self.arrive = False
            print("目标掩膜生效, 等待悬停 -> 跟踪")

        # 滤波: 门限内 EMA 平滑 (抗掩膜-深度错帧抖动); 跳变连续多帧被拒则
        # 判定目标真的转移了 (丢失期间角色走动), 硬复位到新估计恢复跟随
        if self.goal_filtered is None:
            self.goal_filtered = target_world
            self.goal_reject_n = 0
        elif np.linalg.norm(target_world - self.goal_filtered) > self.goal_jump_gate:
            self.goal_reject_n += 1
            if self.goal_reject_n >= 5:   # ~0.2s (掩膜 15~30Hz), 确实走远了
                self.goal_filtered = target_world
                self.goal_reject_n = 0
            return   # 拒绝帧: 目标点保持滤波值 (等待复位或 EMA)
        self.goal_reject_n = 0
        a = self.goal_alpha
        self.goal_filtered = (1.0 - a) * self.goal_filtered + a * target_world
        self.noisy_goal = self.goal_filtered * 1.0

    @torch.inference_mode()
    def callback_depth(self, data):
        if not self.odom_init: return

        # 1. Depth Image Process
        try:
            depth = self.bridge.imgmsg_to_cv2(data, "32FC1")
        except:
            print("CV_bridge ERROR")

        time0 = time.time()
        if depth.shape[0] != self.height or depth.shape[1] != self.width:
            depth = cv2.resize(depth, (self.width, self.height), interpolation=cv2.INTER_NEAREST)
        depth = np.minimum(depth * self.scale, self.max_dis)

        # 2. 目标掩膜 (地面站分割点选输出, 与深度同相机像素对齐):
        #    resize 到深度帧尺寸并二值化, 替代原人形种子投影注入
        seg = self.get_target_mask()
        depth_mask = np.zeros_like(depth, dtype=np.float32)
        mask_valid = False
        if seg is not None:
            if seg.shape[0] != self.height or seg.shape[1] != self.width:
                seg = cv2.resize(seg, (self.width, self.height), interpolation=cv2.INTER_NEAREST)
            depth_mask = (seg > 127).astype(np.float32)
            mask_valid = np.any(depth_mask > 0.5)
        if mask_valid:
            # 位置估计对时间错配敏感: 掩膜太旧 (>0.2s) 时像素大概率已错位,
            # 只喂网络 (mask_valid 已真) 不做目标定位, 避免拿旧掩膜套新深度
            with self.mask_lock:
                mask_age = time.time() - self.seg_mask_time
            if mask_age < 0.2:
                self.update_target_goal(depth, depth_mask)

        with self.depth_share_lock:
            self.depth_share = depth * 1.0
            self.depth_mask = depth_mask * 1.0

        # 发布可视化 (RGB 回调同源): 掩膜可视化始终发布, 丢失帧为全零
        mask_msg = self._cv2_to_imgmsg(depth_mask, "32FC1",
                                       data.header.stamp, "uast")
        self.mask_vis_target_pub.publish(mask_msg)

        # 深度归一化 + nan 修补 (网络输入格式不变)
        depth_norm = depth / self.max_dis
        nan_mask = np.isnan(depth_norm) | (depth_norm < self.min_dis / self.max_dis)
        interpolated_image = cv2.inpaint(np.uint8(depth_norm * 255), np.uint8(nan_mask), 1, cv2.INPAINT_NS)
        interpolated_image = interpolated_image.astype(np.float32) / 255.0
        depth_norm = interpolated_image.reshape([1, 1, self.height, self.width])

        # 3. 丢失帧: 只更新深度共享/点云/可视化, 不推理不更新轨迹
        #    (控制层 target_locked 超时后转原地悬停)
        if not mask_valid:
            self.callback_depth_pointcloud()
            return

        depth_mask_input = cv2.resize(depth_mask, (self.mask_height, self.mask_width), interpolation=cv2.INTER_NEAREST)
        depth_mask_input = depth_mask_input.reshape([1, 1, self.mask_height, self.mask_width])

        # 4. UAST Network Inference
        time1 = time.time()
        depth_input = torch.from_numpy(depth_norm).to(self.device, non_blocking=True)  # (non_blocking: copying speed 3x)
        depth_mask_input = torch.from_numpy(depth_mask_input).to(self.device, non_blocking=True)  # (non_blocking: copying speed 3x)
        obs_norm = self.process_odom()
        obs_input = self.state_transform.prepare_input(obs_norm)
        obs_input = obs_input.to(self.device, non_blocking=True)
        # torch.cuda.synchronize()

        time2 = time.time()
        # Forward (TensorRT: inference speed increased by 5x)
        endstate_pred, score_pred = self.policy(depth_input, depth_mask_input, obs_input)
        endstate_pred, score_pred = endstate_pred.cpu().numpy(), score_pred.cpu().numpy()
        time3 = time.time()
        # Replacing PyTorch operation on CUDA with NumPy operation on CPU (speed increased by 10x)
        endstate, score = self.process_output(endstate_pred, score_pred, return_all_preds=self.visualize)
        # Vectorization: transform the prediction(P V A in body frame) to the world frame with the attitude (without the position)
        endstate_c = endstate.reshape(-1, 3, 3).transpose(0, 2, 1)  # [N, 9] -> [N, 3, 3] -> [px vx ax, py vy ay, pz vz az]
        endstate_w = np.matmul(self.Rotation_wc, endstate_c)

        action_id = np.argmin(score_pred) if self.visualize else 0
        with self.lock:  # Python3.8: threads are scheduled using time slices, add the lock to ensure safety
            start_pos = self.desire_pos if self.plan_from_reference else np.array((self.odom.pose.pose.position.x, self.odom.pose.pose.position.y, self.odom.pose.pose.position.z))
            start_vel = self.desire_vel if self.plan_from_reference else np.array((self.odom.twist.twist.linear.x, self.odom.twist.twist.linear.y, self.odom.twist.twist.linear.z))
            self.optimal_poly_x = Poly5Solver(start_pos[0], start_vel[0], self.desire_acc[0], endstate_w[action_id, 0, 0] + start_pos[0],
                                              endstate_w[action_id, 0, 1], endstate_w[action_id, 0, 2], self.traj_time)
            self.optimal_poly_y = Poly5Solver(start_pos[1], start_vel[1], self.desire_acc[1], endstate_w[action_id, 1, 0] + start_pos[1],
                                              endstate_w[action_id, 1, 1], endstate_w[action_id, 1, 2], self.traj_time)
            self.optimal_poly_z = Poly5Solver(start_pos[2], start_vel[2], self.desire_acc[2], endstate_w[action_id, 2, 0] + start_pos[2],
                                              endstate_w[action_id, 2, 1], endstate_w[action_id, 2, 2], self.traj_time)
            self.ctrl_time = 0.0
        time4 = time.time()
        self.visualize_trajectory(score_pred, endstate_w)
        time5 = time.time()
        self.pub_fov_visual()   # publish the sensor FOV visualization
        self.callback_depth_pointcloud()

        if self.verbose:
            self.time_interpolation = self.time_interpolation + (time1 - time0)
            self.time_prepare = self.time_prepare + (time2 - time1)
            self.time_forward = self.time_forward + (time3 - time2)
            self.time_process = self.time_process + (time4 - time3)
            self.time_visualize = self.time_visualize + (time5 - time4)
            self.count = self.count + 1
            print(f"Time Consuming:"
                  f"depth-interpolation: {1000 * self.time_interpolation / self.count:.2f}ms;"
                  f"data-prepare: {1000 * self.time_prepare / self.count:.2f}ms; "
                  f"network-inference: {1000 * self.time_forward / self.count:.2f}ms; "
                  f"post-process: {1000 * self.time_process / self.count:.2f}ms;"
                  f"visualize-trajectory: {1000 * self.time_visualize / self.count:.2f}ms")

    def callback_rgb(self, data):
        """RGB 回调: 仅做可视化 (叠加目标掩膜轮廓), 认人/定位已由
        callback_depth 的 update_target_goal (分割掩膜+深度) 取代。"""
        if not self.odom_init:
            return

        with self.depth_share_lock:
            if self.depth_share is None:
                return
            depth_share = self.depth_share

        # 转换RGB图像
        try:
            rgb_image = self.bridge.imgmsg_to_cv2(data, "8UC3")
        except Exception as e:
            self.get_logger().error(f"RGB图像转换错误: {e}")
            return

        if rgb_image.shape[0] != self.height or rgb_image.shape[1] != self.width:
            rgb_image = cv2.resize(rgb_image, (self.width, self.height), interpolation=cv2.INTER_NEAREST)

        # 叠加当前目标掩膜轮廓 (红), 便于核对掩膜与画面目标是否对齐
        seg = self.get_target_mask()
        if seg is not None:
            if seg.shape[0] != self.height or seg.shape[1] != self.width:
                seg = cv2.resize(seg, (self.width, self.height), interpolation=cv2.INTER_NEAREST)
            contours, _ = cv2.findContours(seg, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            cv2.drawContours(rgb_image, contours, -1, (0, 0, 255), 2)

        # 发布带掩膜轮廓的RGB图像
        rgb_msg = self._cv2_to_imgmsg(rgb_image, "bgr8", data.header.stamp, "uast")
        self.rgb_vis_target_pub.publish(rgb_msg)

        # 发布深度图 (干净深度, 已无注入)
        depth_msg = self._cv2_to_imgmsg(depth_share, "32FC1", data.header.stamp, "uast")
        self.depth_vis_target_pub.publish(depth_msg)

    def current_yaw(self):
        """当前实测航向 (odom 四元数 -> ENU yaw, 弧度)。悬停的航向保持
        每周期回读实测值 (同 tracker_mavros sendHover 的 currentYaw 语义):
        用节点启动时冻结的 last_yaw 时, 若与当前航向有偏差或初始帧姿态
        异常, PX4 会持续朝一个旧航向修正甚至来回打摆。"""
        q = self.odom.pose.pose.orientation
        return float(R.from_quat([q.x, q.y, q.z, q.w]).as_euler('ZYX')[0])

    def control_pub(self, _timer):
        # 未选定目标 (等待首个掩膜) 或掩膜丢失 (断流 >0.5s 或全零帧):
        # 持续发悬停指令 (丢失时朝最后已知目标方向)。悬停不依赖轨迹
        # 多项式, 须在下面的多项式有效性检查之前 —— 否则尚无规划
        # (ctrl_time None) 或 rollout 播完时悬停停发, tracker 只能保持
        # 最后一个目标点, 丢失朝向也不更新
        if self.wait_mode or not self.target_locked():
            if not self.odom_init:
                return
            self.desire_init = False   # ready for next rollout
            control_msg = PositionCommand()
            control_msg.header.stamp = self.get_clock().now().to_msg()
            control_msg.trajectory_flag = control_msg.TRAJECTORY_STATUS_EMPTY
            control_msg.position.x = self.odom.pose.pose.position.x
            control_msg.position.y = self.odom.pose.pose.position.y
            control_msg.position.z = self.odom.pose.pose.position.z
            if self.wait_mode:
                control_msg.yaw = self.current_yaw()   # 保持当前航向 (实测回读)
            else:
                goal_dir = self.noisy_goal - np.array([control_msg.position.x,
                                                       control_msg.position.y,
                                                       control_msg.position.z])
                control_msg.yaw = float(np.arctan2(goal_dir[1], goal_dir[0]))
            self.ctrl_pub.publish(control_msg)
            return

        if self.ctrl_time is None or self.ctrl_time > self.traj_time:
            return

        if self.arrive and self.last_control_msg is not None:
            self.desire_init = False   # ready for next rollout
            # self.last_control_msg.trajectory_flag = self.last_control_msg.TRAJECTORY_STATUS_EMPTY
            # self.ctrl_pub.publish(self.last_control_msg)
            
            # 目标在范围内时，始终朝向目标悬停
            control_msg = PositionCommand()
            control_msg.header.stamp = self.get_clock().now().to_msg()
            control_msg.trajectory_flag = control_msg.TRAJECTORY_STATUS_EMPTY
            control_msg.position.x = self.odom.pose.pose.position.x
            control_msg.position.y = self.odom.pose.pose.position.y
            control_msg.position.z = self.odom.pose.pose.position.z
            desire_pos = np.array([control_msg.position.x, control_msg.position.y, control_msg.position.z])
            goal_dir = self.noisy_goal - self.desire_pos
            goal_yaw = np.arctan2(goal_dir[1], goal_dir[0])
            control_msg.yaw = float(goal_yaw)
            self.ctrl_pub.publish(control_msg)

            return

        with self.lock:  # Python3.8: threads are scheduled using time slices, add the lock to ensure safety and publish frequency
            self.ctrl_time += self.ctrl_dt
            control_msg = PositionCommand()
            control_msg.header.stamp = self.get_clock().now().to_msg()
            control_msg.trajectory_flag = control_msg.TRAJECTORY_STATUS_READY
            control_msg.position.x = float(self.optimal_poly_x.get_position(self.ctrl_time))
            control_msg.position.y = float(self.optimal_poly_y.get_position(self.ctrl_time))
            control_msg.position.z = float(self.optimal_poly_z.get_position(self.ctrl_time))
            control_msg.velocity.x = float(self.optimal_poly_x.get_velocity(self.ctrl_time))
            control_msg.velocity.y = float(self.optimal_poly_y.get_velocity(self.ctrl_time))
            control_msg.velocity.z = float(self.optimal_poly_z.get_velocity(self.ctrl_time))
            control_msg.acceleration.x = float(self.optimal_poly_x.get_acceleration(self.ctrl_time))
            control_msg.acceleration.y = float(self.optimal_poly_y.get_acceleration(self.ctrl_time))
            control_msg.acceleration.z = float(self.optimal_poly_z.get_acceleration(self.ctrl_time))
            self.desire_pos = np.array([control_msg.position.x, control_msg.position.y, control_msg.position.z])
            self.desire_vel = np.array([control_msg.velocity.x, control_msg.velocity.y, control_msg.velocity.z])
            self.desire_acc = np.array([control_msg.acceleration.x, control_msg.acceleration.y, control_msg.acceleration.z])
            goal_dir = self.noisy_goal - self.desire_pos
            yaw, yaw_dot = calculate_yaw_track(self.desire_vel, goal_dir, self.last_yaw, self.ctrl_dt)
            self.last_yaw = yaw
            control_msg.yaw = float(yaw)
            control_msg.yaw_dot = float(yaw_dot)
            self.desire_init = True
            self.last_control_msg = control_msg
            self.ctrl_pub.publish(control_msg)
            # print("control_msg:",control_msg)

    def process_output(self, endstate_pred, score_pred, return_all_preds=False):
        endstate_pred = endstate_pred.reshape(9, self.lattice_primitive.traj_num).T
        score_pred = score_pred.reshape(self.lattice_primitive.traj_num)

        if not return_all_preds:
            action_id = np.argmin(score_pred)
            lattice_id = self.lattice_primitive.traj_num - 1 - action_id
            endstate = self.state_transform.pred_to_endstate_cpu(endstate_pred[action_id, :][np.newaxis, :], lattice_id)
            score = score_pred[action_id]
        else:
            score = score_pred
            endstate = self.state_transform.pred_to_endstate_cpu(endstate_pred, torch.arange(self.lattice_primitive.traj_num-1, -1, -1))

        return endstate, score

    def visualize_trajectory(self, pred_score, pred_endstate):
        dt = self.traj_time / 20.0
        start_pos = self.desire_pos if self.plan_from_reference else np.array((self.odom.pose.pose.position.x, self.odom.pose.pose.position.y, self.odom.pose.pose.position.z))
        start_vel = self.desire_vel if self.plan_from_reference else np.array((self.odom.twist.twist.linear.x, self.odom.twist.twist.linear.y, self.odom.twist.twist.linear.z))
        # best predicted trajectory
        if self.best_traj_pub.get_subscription_count() > 0:
            t_values = np.arange(0, self.traj_time, dt)
            points_array = np.stack((
                self.optimal_poly_x.get_position(t_values),
                self.optimal_poly_y.get_position(t_values),
                self.optimal_poly_z.get_position(t_values)
            ), axis=-1)
            header = std_msgs.msg.Header()
            header.stamp = self.get_clock().now().to_msg()
            header.frame_id = 'world'
            point_cloud_msg = point_cloud2.create_cloud_xyz32(header, points_array.astype(np.float32))
            self.best_traj_pub.publish(point_cloud_msg)
        # lattice primitive
        if self.visualize and self.lattice_traj_pub.get_subscription_count() > 0:
            lattice_endstate = self.lattice_primitive.lattice_pos_node.cpu().numpy()
            lattice_endstate = np.dot(lattice_endstate, self.Rotation_wc.T)
            zero_state = np.zeros_like(lattice_endstate)
            lattice_poly_x = Polys5Solver(start_pos[0], start_vel[0], self.desire_acc[0],
                                          lattice_endstate[:, 0] + start_pos[0], zero_state[:, 0], zero_state[:, 0], self.traj_time)
            lattice_poly_y = Polys5Solver(start_pos[1], start_vel[1], self.desire_acc[1],
                                          lattice_endstate[:, 1] + start_pos[1], zero_state[:, 1], zero_state[:, 1], self.traj_time)
            lattice_poly_z = Polys5Solver(start_pos[2], start_vel[2], self.desire_acc[2],
                                          lattice_endstate[:, 2] + start_pos[2], zero_state[:, 2], zero_state[:, 2], self.traj_time)
            t_values = np.arange(0, self.traj_time, dt)
            points_array = np.stack((
                lattice_poly_x.get_position(t_values),
                lattice_poly_y.get_position(t_values),
                lattice_poly_z.get_position(t_values)
            ), axis=-1)
            header = std_msgs.msg.Header()
            header.stamp = self.get_clock().now().to_msg()
            header.frame_id = 'world'
            point_cloud_msg = point_cloud2.create_cloud_xyz32(header, points_array.astype(np.float32))
            self.lattice_traj_pub.publish(point_cloud_msg)
        # all predicted trajectories
        if self.visualize and self.all_trajs_pub.get_subscription_count() > 0:
            all_poly_x = Polys5Solver(start_pos[0], start_vel[0], self.desire_acc[0],
                                      pred_endstate[:, 0, 0] + start_pos[0], pred_endstate[:, 0, 1], pred_endstate[:, 0, 2], self.traj_time)
            all_poly_y = Polys5Solver(start_pos[1], start_vel[1], self.desire_acc[1],
                                      pred_endstate[:, 1, 0] + start_pos[1], pred_endstate[:, 1, 1], pred_endstate[:, 1, 2], self.traj_time)
            all_poly_z = Polys5Solver(start_pos[2], start_vel[2], self.desire_acc[2],
                                      pred_endstate[:, 2, 0] + start_pos[2], pred_endstate[:, 2, 1], pred_endstate[:, 2, 2], self.traj_time)
            t_values = np.arange(0, self.traj_time, dt)
            points_array = np.stack((
                all_poly_x.get_position(t_values),
                all_poly_y.get_position(t_values),
                all_poly_z.get_position(t_values)
            ), axis=-1)
            scores = np.repeat(pred_score, t_values.size)
            points_array = np.column_stack((points_array, scores))
            header = std_msgs.msg.Header()
            header.stamp = self.get_clock().now().to_msg()
            header.frame_id = 'world'
            fields = [PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1), PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
                      PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1), PointField(name='intensity', offset=12, datatype=PointField.FLOAT32, count=1)]
            point_cloud_msg = point_cloud2.create_cloud(header, fields, points_array.astype(np.float32))
            self.all_trajs_pub.publish(point_cloud_msg)

    def warm_up(self):
        depth = torch.zeros((1, 1, self.height, self.width), dtype=torch.float32, device=self.device)
        depth_mask = torch.zeros((1, 1, self.mask_height, self.mask_width), dtype=torch.float32, device=self.device)
        obs = torch.zeros((1, 9), dtype=torch.float32, device=self.device)
        obs = self.state_transform.prepare_input(obs)
        endstate_pred, score_pred = self.policy(depth, depth_mask, obs)
        _ = self.state_transform.pred_to_endstate(endstate_pred)


def parser():
    parser = argparse.ArgumentParser()
    parser.add_argument("--use_tensorrt", type=int, default=0, help="use tensorrt or not")
    parser.add_argument("--trial", type=int, default=1, help="trial number")
    parser.add_argument("--epoch", type=int, default=50, help="epoch number")
    parser.add_argument("--config", type=str, default="", help="yaml file overriding the settings dict below")
    return parser


def main():
    args = parser().parse_args()
    base_dir = os.path.dirname(os.path.abspath(__file__))
    weight = base_dir + "/saved/epoch50.pth"
    print("load weight from:", weight)

    settings = {'use_tensorrt': args.use_tensorrt,
                'goal': [0, 0, 2],      # 初始目标位置 (跟踪启动前兜底, 真值到位后即被覆盖)
                'env': 'simulation',     # 深度图来源 ('435' or 'simulation', 和深度单位有关)
                'pitch_angle_deg': 0,   # 相机俯仰角(仰为负), 须与 settings.json 相机 Pitch 一致
                'target_topic': '/airsim/target/odom',              # 目标里程计 (仅用于设置初始 goal)
                'odom_topic': '/airsim/odom',                       # 本机真值里程计 (常驻传感层)
                'depth_topic': '/airsim/cam/uast_cam/depth_image',  # 深度图 (DepthPlanar 32FC1 米, uast 深度实例 remap)
                'rgb_topic': '/airsim/cam/uast_cam/image_raw',      # RGB (掩膜轮廓可视化, 同相机像素级对齐)
                'mask_topic': '/flylab/seg_target_mask',            # 目标实例掩膜 (地面站分割点选, flylab_vision)
                'ctrl_topic': '/planning/pos_cmd',                  # flylab_flight tracker 订阅
                'plan_from_reference': False,   # 从参考状态规划？位置控制器: True, 神经网络直接控制: False
                'verbose': False,               # 打印耗时？
                'visualize': True               # 可视化所有轨迹？(实飞改为False节省计算)
                }
    # flylab: 话题/目标初值等运行参数由外部 yaml 注入 (真源 flylab_flight/configs/uast/),
    # 未覆盖的键用上面默认值
    if args.config:
        settings.update(YAML().load(open(args.config)) or {})
    UASTNet(settings, weight)


if __name__ == "__main__":
    main()

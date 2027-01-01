#!/usr/bin/env python3
"""设备探测与机型同步 —— 机型配置轮询/采纳、连接纪元裁决、FOV 采集。

UE 侧机型热换装/重启会原地重建相机且 RPC 连接不断 (连接纪元不触发),
只能靠周期轮询察觉: 机型配置 (simGetVehicleConfig) 指纹比对 + 相机真实
FOV (simGetCameraInfo) 周期比对。本模块持有 GimbalController 引用读写
其共享状态 (controller 持锁, 仅云台线程调用), 与控制律
(gimbal_controller.py) 的边界: 探测层只回答"设备现在是什么/变没变",
采纳动作里对云台控制状态的复位经 ctl._reset_gimbal_locked() 触发。
"""
import json
import math
import time

try:
    import cosysairsim as airsim
except ImportError:
    import sys
    sys.path.insert(0, '/root/flylab/Cosys-AirSim/PythonClient')
    import cosysairsim as airsim

from .gimbal import MountNotReady, capture_mount

# AirSim 车辆名 (云台/抓取/探测共用同一目标)
VEHICLE = 'PX4'

# ---------- 设备表 (唯一相机清单, 新增相机只改这里) ----------
# 按拉图 ImageType 分组, 与 Windows 端 settings.json 各相机启用的类型一致
SCENE_CAMS = ['left_cam', 'front_cam', 'right_cam', 'uast_cam']  # 彩色 Scene
DEPTH_PLANAR_CAMS = ['depth_cam', 'ego_cam']             # z 深度 (米)
DEPTH_PERSPECTIVE_CAMS = ['yopo_cam']                    # 射线距离 (YOPO)
# 算法相机: 固定安装位, 不参与云台下发与机型重置
ALGO_CAMS = ['ego_cam', 'yopo_cam', 'uast_cam']

# 云台管理的相机 (人工视角语义): simSetCameraPose 按机体系下发, 首次同步
# 逐个下发一次 (供 UE 重玩检测), 切到某相机时指纹含相机名必失配
DEFAULT_CAMERAS = [c for c in SCENE_CAMS + DEPTH_PLANAR_CAMS
                   + DEPTH_PERSPECTIVE_CAMS if c not in ALGO_CAMS]

# 视频源菜单完整清单 (顺序 = 分组拼接; ImageType 派发见
# camera_grabber.camera_request_spec)
VIDEO_CAMERAS = SCENE_CAMS + DEPTH_PLANAR_CAMS + DEPTH_PERSPECTIVE_CAMS

# 相机真实 FOV 轮询周期 (秒): UE 侧机型热换装/配置改动原地重建相机,
# RPC 连接不断 (连接纪元不触发), 只能靠周期比对 simGetCameraInfo 察觉
FOV_POLL_INTERVAL = 1.0

# 安装基准校验阈值 (连接纪元后判定相机是否被重建): 新采位姿与参照
# (缓存基准 / 最近一次成功下发位姿) 姿态差 ≤2° 且位置差 ≤5cm 视为一致。
# 机型热切换在 UE 侧整体重建 SimMode 并按新机型 settings 重新生成相机,
# 安装位姿/FOV 与上一机型不同; 不校验的话旧基准会在下次下发瞬间
# (典型为起飞时机体姿态变化令下发指纹失配) 写到新相机上, 画面突变成
# 上一个机型的相机视角
MOUNT_RESYNC_ANGLE_DEG = 2.0
MOUNT_RESYNC_POS_M = 0.05


class VehicleProbe:
    """机型/相机/FOV 设备探测 (仅云台线程调用, 状态读写经 controller)。

    controller: GimbalController —— 提供共享状态 (_model/_cfg_fp/_cams/
    _gimbal_mount/_gimbal_applied_all/_epoch_pending/_fov/_fov_dirty/
    _camera) 与 _reset_gimbal_locked (机型重同步时复位云台控制状态)。
    """

    def __init__(self, ctl):
        self.ctl = ctl
        self._fov_poll_t = 0.0     # 最近一次 FOV 轮询时刻 (热换装检测)
        self._fov_adopt_t = 0.0    # 最近一次 FOV 采纳尝试时刻 (失败重试退避)
        self._epoch_retry_t = 0.0  # 纪元裁决重试退避 (MountNotReady 时 1s 重试)
        self._no_cam_logged = False  # "无启用相机" 日志去重 (采纳成功后复位)

    # ---------- 周期轮询入口 ----------

    def poll(self, client, cam):
        """周期设备轮询 (云台线程每拍调用, 内部按 FOV_POLL_INTERVAL 节流):
        相机真实 FOV 比对 (热换装检测) + 机型配置轮询。"""
        now = time.monotonic()
        if now - self._fov_poll_t < FOV_POLL_INTERVAL:
            return
        self._fov_poll_t = now
        self.poll_fov(client, cam)
        # 机型身份轮询: FOV 相同的热换装察觉不到, model 变化即整套重同步
        # (相机重置回安装位 + 新基准 + 回中)
        self.poll_model(client, cam)

    # ---------- 机型配置 (热换装检测与整套重同步) ----------

    @staticmethod
    def cfg_fingerprint(cfg):
        """机型配置指纹: model + 各相机参数 (顺序无关) 的稳定序列化。
        simGetVehicleConfig 的 JSON 浮点为 std::to_string 固定 6 位小数,
        同一配置重复查询结果逐字节一致, 字符串比对即可。"""
        cameras = cfg.get('cameras') or {}
        items = sorted((name, json.dumps(d, sort_keys=True))
                       for name, d in cameras.items())
        return json.dumps({'model': cfg.get('model'), 'cameras': items},
                          sort_keys=True)

    def poll_model(self, client, cam):
        """周期查询机型配置 (热换装检测): UE 侧热换装原地重建相机
        (RPC 连接不断, 连接纪元不触发), 只能靠轮询 simGetVehicleConfig
        察觉 —— 配置指纹 (model + 各相机安装位/FOV/enabled) 变化即整套
        重同步 (相机重置回新安装位 + 采纳新基准/FOV + 云台回中)。只比
        model 会漏掉"机型不变仅改相机参数"的热换装 (配置面板改相机位置
        后 Tab 重选同机型), 那样旧安装基准会在云台下发时把相机拖回旧
        位置 (画面跳变)。查询失败静默, 下拍重试。首次同步交给纪元机制
        (classify_epoch), 此处只在已有配置缓存后比对变化。"""
        if self.ctl._cfg_fp is None:
            return
        try:
            cfg = json.loads(client.simGetVehicleConfig(VEHICLE))
        except Exception:
            return
        if self.cfg_fingerprint(cfg) == self.ctl._cfg_fp:
            return
        self.adopt_vehicle_config(client, cfg, cam)

    def adopt_vehicle_config(self, client, cfg=None, cam=None):
        """机型同步 (安装基准的唯一来源): 查询 simGetVehicleConfig
        (model + 各相机 settings 参数), 逐相机 simResetCameraToSettings
        归位 (UE 按 settings 摆回安装位), 然后采纳返回的机体系安装位姿
        为基准、FOV 同步、云台回中。
        替代旧"从相机当前位姿测量反推安装基准"路线 —— UE 从不复位
        相机, 测量路线会被残留位姿污染 (画面转到机身方向/拍到机身)。
        cam: 当前相机 (FOV 随机型同步用); None 则经 controller 镜像取。
        返回是否采纳成功 (失败调用方下拍重试)。"""
        if cfg is None:
            try:
                cfg = json.loads(client.simGetVehicleConfig(VEHICLE))
            except Exception as e:
                self.ctl.log(f'云台: 机型配置查询失败, 保持现状: {e}')
                return False
        model = cfg.get('model')
        cameras = cfg.get('cameras') or {}
        if not model or not cameras:
            return False
        if cam is None:
            with self.ctl.lock:
                cam = self.ctl._camera
        mounts = {}
        for c in DEFAULT_CAMERAS:   # 固定顺序, 便于日志对比
            d = cameras.get(c) or {}
            if not d.get('enabled'):
                continue   # settings 禁用的相机不参与云台
            try:
                client.simResetCameraToSettings(c, VEHICLE)
            except Exception as e:
                self.ctl.log(f'云台: {c} 重置回安装位失败, 跳过: {e}')
                continue
            px, py, pz = d['pos']
            qx, qy, qz, qw = d['quat']
            mounts[c] = (airsim.Vector3r(px, py, pz),
                         airsim.Quaternionr(qx, qy, qz, qw))
        if not mounts:
            # 下拍重试会反复走到这里, 该日志只打一次 (采纳成功后复位),
            # 否则每个探测节拍刷一条淹掉其他日志
            if not self._no_cam_logged:
                self._no_cam_logged = True
                self.ctl.log('云台: 机型配置无启用相机, 保持现状')
            return False
        self._no_cam_logged = False   # 采纳成功, 允许下次失败重新告警
        with self.ctl.lock:
            old_model = self.ctl._model
            self.ctl._model = model
            self.ctl._cfg_fp = self.cfg_fingerprint(cfg)   # 采纳成功后记指纹
            self.ctl._cams = [c for c in DEFAULT_CAMERAS if c in mounts]
            self.ctl._gimbal_mount = mounts
            self.ctl._gimbal_last = {}
            self.ctl._gimbal_applied_all = {}
            self.ctl._gimbal_apply_key = None
            self.ctl._epoch_pending = False   # 本次采纳已解决任何待裁决
            self.ctl._reset_gimbal_locked()   # 云台角回中, 跟随/动画复位
            fov = (cameras.get(cam) or {}).get('fov')
            if fov is not None:
                self.ctl._fov = float(fov)    # 当前相机 FOV 随机型同步
                self.ctl._fov_dirty = False
        self.ctl.log(f'云台: 机型 {model} 已同步 ({len(mounts)} 相机重置回 '
                     '安装位, 云台回中)')
        # 机型真的变了 (热换装/UE 重启换机) 才通知界面层: 首次同步
        # (old_model None) 与仅改相机参数 (model 不变) 都是静默采纳
        hook = self.ctl.model_change_hook
        if hook is not None and old_model is not None and old_model != model:
            try:
                hook(old_model, model)
            except Exception as e:
                self.ctl.log(f'云台: 机型变更回调失败 (忽略): {e}')
        return True

    # ---------- 连接纪元裁决 (瞬态断连 vs 相机重建) ----------

    @staticmethod
    def pose_diff(a, b):
        """两个机体系位姿 (位置 Vector3r, 四元数 Vector3r) 的差:
        (位置差米, 姿态差度)。四元数取 |dot| 消除双覆盖符号。"""
        pa, qa = a
        pb, qb = b
        dist = math.sqrt((pa.x_val - pb.x_val) ** 2 + (pa.y_val - pb.y_val) ** 2
                         + (pa.z_val - pb.z_val) ** 2)
        dot = abs(qa.x_val * qb.x_val + qa.y_val * qb.y_val
                  + qa.z_val * qb.z_val + qa.w_val * qb.w_val)
        ang = 2.0 * math.degrees(math.acos(min(1.0, dot)))
        return dist, ang

    def classify_epoch(self, client):
        """连接纪元后的相机身份裁决: 用相机"当前位姿" (机体系) 区分瞬态
        断连与相机重建, 返回 'transient' / 'rebuild' / None (无法裁决,
        下拍重试)。

        背景: 连接纪元有两种成因, 旧实现一律回中清跟随, 瞬态断连 (如 UE
        游戏线程卡顿令全体 RPC 同时超时重连, 典型为 UE 侧切操控对象瞬间)
        会把正常飞行中的云台误转回安装位 (画面突变)。而 GCS 是这些相机
        位姿的唯一写者 (UE 原生云台稳定已关闭), 故相机当前位姿可精确反映
        其身份, 且机体系位姿与机体姿态无关, 比对不受飞行姿态影响:
        - 未被重建: 当前位姿 == 最近一次成功下发位姿 (_gimbal_applied_all)
          => 瞬态断连, 保留云台状态不回中;
        - 已被重建 (机型切换/UE 重启): 相机按 settings 在安装位重生,
          当前位姿 != 最近下发位姿 => 触发整套机型重同步 (相机重置回
          settings 安装位 + 采纳新基准/FOV + 云台回中, 旧角度属于旧
          相机, 见 adopt_vehicle_config);
        - 与安装基准一致但 != 最近下发位姿, 或两者都不匹配 => 同样按
          重建处理 (保守); 无任何比对参照 (从未下发过, 如首个会话) =>
          直接按重建处理 (无状态可保留)。
        任一相机判定重建即整机重建 (重建是原子事件)。None: 机体未稳
        (MountNotReady, 带 1s 退避)、全部相机采集失败或机型同步失败
        —— 调用方暂停下发, 相机保持现状, 下拍重试。"""
        with self.ctl.lock:
            has_history = bool(self.ctl._gimbal_mount) \
                and bool(self.ctl._gimbal_applied_all)
        if not has_history:
            return 'rebuild'   # 从未下发过: 无状态可保留, 直接按新会话处理
        verdicts = []
        for cam in list(self.ctl._gimbal_mount):
            try:
                fresh = capture_mount(client, cam)
            except MountNotReady:
                with self.ctl.lock:
                    if time.monotonic() - self._epoch_retry_t >= 1.0:
                        self._epoch_retry_t = time.monotonic()
                return None   # 机体未稳: 本拍不裁决, 下拍重试
            except Exception:
                continue   # 采集失败: 该相机跳过 (与 per-cam 采集异常同语义)
            with self.ctl.lock:
                last_applied = self.ctl._gimbal_applied_all.get(cam)
            if last_applied is not None:
                dist, ang = self.pose_diff(fresh, last_applied)
                if dist <= MOUNT_RESYNC_POS_M and ang <= MOUNT_RESYNC_ANGLE_DEG:
                    verdicts.append('transient')   # 位姿与下发记录一致: 相机未被重建
                    continue
            verdicts.append('rebuild')
        if not verdicts:
            return None   # 无可校验相机 (全部采集失败): 下拍重试
        if 'rebuild' in verdicts:
            # 相机已重建 (机型切换/UE 重启): 整套机型重同步 —— 相机重置回
            # settings 安装位 + 采纳新基准/FOV + 云台回中 (见
            # adopt_vehicle_config); 采纳失败则下拍重试 (相机保持现状)
            if self.adopt_vehicle_config(client):
                return 'rebuild'
            return None
        return 'transient'

    # ---------- 相机真实 FOV ----------

    @staticmethod
    def query_fov(client, cam):
        """查询相机当前真实 FOV (度); 失败/越界返回 None。"""
        try:
            info = client.simGetCameraInfo(cam, VEHICLE)
            fov = float(info['fov'] if isinstance(info, dict) else info.fov)
        except Exception:
            return None
        return fov if 0.0 < fov <= 180.0 else None

    def poll_fov(self, client, cam):
        """周期比对相机真实 FOV 与记忆值, 变化即采纳 (热换装检测):
        UE 侧机型热换装原地重建相机且 FOV 可能不同, RPC 连接不断、
        连接纪元不触发, 只能轮询 simGetCameraInfo 察觉 —— 滑条/算法
        同步随画面实际 FOV 刷新。用户刚拖动 (dirty) 时跳过防竞态
        (读到的还是下发前旧值, 会把用户新值改回去)。"""
        fov = self.query_fov(client, cam)
        if fov is None:
            return
        with self.ctl.lock:
            if self.ctl._fov_dirty or self.ctl._fov == fov:
                return
            self.ctl._fov = fov
        self.ctl.log(f'视场角: 检测到相机 {cam} FOV 变为 {fov:.0f}° '
                     '(滑条/算法节点同步)')

    def maybe_adopt_fov(self, client, cam):
        """接通画面/换源后采纳当前相机真实 FOV 的入口 (含 5s 退避),
        controller._apply_fov 发现 _fov 为 None 时调用。查询前先记尝试
        时刻 —— 此前查询前就清 dirty, 一次失败整个会话不再采纳/发布 FOV
        话题, 算法节点只能用 yaml 默认值, 距离解算全程偏差 (表现为"拖
        一次视场滑杆才准")。"""
        if time.monotonic() - self._fov_adopt_t < 5.0:
            return
        self._fov_adopt_t = time.monotonic()
        self.adopt_camera_fov(client, cam)

    def adopt_camera_fov(self, client, cam):
        """查询当前相机真实 FOV (settings.json 配置值) 采纳为当前值:
        只读不改相机, 不落盘 (下次接通按当时真实值重取, 不拿旧值覆盖
        settings.json 的改动)。采纳后 get_fov_applied 有值, 视场角话题
        即发布, ArUco 等算法节点启动即同步, 无需先拖一次滑杆; 界面滑杆
        也直接显示真实 FOV。"""
        fov = self.query_fov(client, cam)
        if fov is None:
            self.ctl.log(f'视场角查询失败 ({cam})')
            return
        with self.ctl.lock:
            if self.ctl._fov is None:
                self.ctl._fov = fov
        self.ctl.log(f'视场角: 采纳相机 {cam} 当前 FOV {fov:.0f}° (同步算法节点)')

# YOPO-Tracker（flylab 裁剪版）

来源：[TJU-Aerial-Robotics/YOPO-Tracker](https://github.com/TJU-Aerial-Robotics/YOPO-Tracker)
论文：YOPOv2-Tracker: An End-to-End Agile Tracking and Navigation Framework (IEEE T-RO 2026)

端到端目标追踪：RGBD（320×192，4 通道，640×384 采集后节点内 resize）+ 机体系速度/加速度 → 网络直接输出候选轨迹末状态（P/V/A）+ 目标 3D 位置 + 置信度 + 轨迹时长；节点内部对选中轨迹做五次多项式拟合，以 50Hz 发 `quadrotor_msgs/PositionCommand`（pos+vel+acc+yaw+yaw_dot），内置目标 EKF、目标丢失刹车转头搜索、目标静止悬停状态机。无需独立目标检测（目标位置由网络预测）。

## 裁剪说明

仅保留推理运行所需，已删除：`Controller/`（自带动力学仿真器 + SO3 姿态控制器，由本仓 PX4 + flylab_flight tracker 链路取代）、`UnityConnector/`（ROS-TCP-Endpoint，仅连他们的 Unity 模拟器）、`hardware/`（机架 CAD）、`docs/`、训练管线（`train_yopo.py`/`yopo_trainer.py`/`yopo_dataset.py`/`public_dataset.py`/`loss/`/`model_ema.py`/`scene_index.py`/`modality.py`/`yopo_trt_transfer.py`）、`yoto.yml`。需训练/TRT 转换回上游仓库取。

## 与 flylab 接入要点

- 一键启动：`ros2 launch flylab_flight yopo_tracker.launch.py`（tracker:=uxrce 可选 uXRCE 链路），地面站入口为 自主飞行 → 神经飞行 → YOPOv2 追踪（追踪接管模式：解锁后自动切 OFFBOARD，锁定目标前悬停等待，无需 RViz 点目标）；本节点随 flylab_flight 安装到 `share/flylab_flight/yopo/`，运行配置真源在 `flylab_flight/configs/yopo_tracker/yopo_tracker.yaml`（经 `--config` 注入，覆盖脚本内置默认）
- 输入话题：odom = `/airsim/odom`；depth/rgb = `/airsim/cam/<相机名>/image_raw`（depth 须 32FC1 或 16UC1，rgb 须 bgr8/rgb8；时间轴已统一，`ApproximateTimeSynchronizer(slop=0.05)` 可同步）
- 输出话题：`ctrl_topic` 指向 `/planning/pos_cmd`，复用 flylab_flight 现有 `tracker_mavros`/`tracker_uxrce` → PX4 offboard（flylab 的 `TrajectoryTracker` 不读 `trajectory_flag`，悬停语义由冻结 `desire_pos` 的位置定点近似；目标未锁定时本节点不发布，tracker 心跳悬停兜底；tracker 经 `chase_mode:=true` 启用追踪接管，禁用静态到达检测）
- 相机要求（BeimingSim settings.json）：front_cam（彩色 bgr8）+ yopo_cam（ImageType 2 DepthPerspective）同位姿、同 FOV 90°、同分辨率 640×384（5:3，与内参模型 320×192 resize 零畸变）；`pitch_angle_deg`（configs/yopo_tracker/yopo_tracker.yaml）与相机 Pitch 严格一致
- 预训练权重 `saved/epoch50.pth` 训练于 6m/s 速度域 + 固定相机俯角，AirSim 端须用匹配的小机型，否则动力学不匹配
- 依赖：torch(CUDA) + 系统 OpenCV（勿装 pip 版 opencv-python，与 Qt 冲突）+ numpy + scipy + ruamel-yaml + 工作区内 quadrotor_msgs；首次运行 backbone 经 torch.hub 联网下载 resnet18 ImageNet 权重

## 运行

```bash
# flylab 方式（推荐, 需先有传感层: ros2 launch flylab_flight sensors.launch.py）
ros2 launch flylab_flight yopo_tracker.launch.py

# 上游原方式（供参考）: 话题/参数走脚本内置默认
python test_yopo_ros.py            # 可选 --weight=saved/epoch50.pth
rviz2 -d ../flylab_flight/rviz/yopo_tracker/yopo_tracker.rviz
```

## 引用

```bibtex
@article{YOPOv2,
  title={YOPOv2-Tracker: An End-to-End Agile Tracking and Navigation Framework},
  author={Lu, Junjie and Hui, Yulin and Zhang, Xuewei and Feng, Wencan and Shen, Hongming and Li, Zhiyu and Tian, Bailing},
  journal={IEEE Transactions on Robotics},
  year={2026},
  publisher={IEEE}
}
```

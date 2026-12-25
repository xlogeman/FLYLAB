# YOPO-Tracker（flylab 裁剪版）

来源：[TJU-Aerial-Robotics/YOPO-Tracker](https://github.com/TJU-Aerial-Robotics/YOPO-Tracker)
论文：YOPOv2-Tracker: An End-to-End Agile Tracking and Navigation Framework (IEEE T-RO 2026)

端到端目标追踪：RGBD（480×270，4 通道）+ 机体系速度/加速度 → 网络直接输出候选轨迹末状态（P/V/A）+ 目标 3D 位置 + 置信度 + 轨迹时长；节点内部对选中轨迹做五次多项式拟合，以 50Hz 发 `quadrotor_msgs/PositionCommand`（pos+vel+acc+yaw+yaw_dot），内置目标 EKF、目标丢失刹车转头搜索、目标静止悬停状态机。无需独立目标检测（目标位置由网络预测）。

## 裁剪说明

仅保留推理运行所需，已删除：`Controller/`（自带动力学仿真器 + SO3 姿态控制器，由本仓 PX4 + flylab_flight tracker 链路取代）、`UnityConnector/`（ROS-TCP-Endpoint，仅连他们的 Unity 模拟器）、`hardware/`（机架 CAD）、`docs/`、训练管线（`train_yopo.py`/`yopo_trainer.py`/`yopo_dataset.py`/`public_dataset.py`/`loss/`/`model_ema.py`/`scene_index.py`/`modality.py`/`yopo_trt_transfer.py`）、`yoto.yml`。需训练/TRT 转换回上游仓库取。

## 与 flylab 接入要点

- 输入话题：odom = `/airsim/odom`；depth/rgb = `/airsim/cam/<相机名>/image_raw`（depth 须 32FC1 或 16UC1，rgb 须 bgr8/rgb8；时间轴已统一，`ApproximateTimeSynchronizer(slop=0.05)` 可同步）
- 输出话题：`ctrl_topic` 指向 `/planning/pos_cmd`，复用 flylab_flight 现有 `tracker_mavros`/`tracker_uxrce` → PX4 offboard（`TRAJECTORY_STATUS_EMPTY` 悬停语义与 super_cmd_bridge 已处理的一致）
- 相机参数：`config/traj_opt.yaml` 硬编码 FOV/分辨率，`pitch_angle_deg` 为相机下俯角——AirSim 端相机须与之完全一致，或改造节点订阅 `/camera_info` 取内参（推荐）
- 预训练权重 `saved/epoch50.pth` 训练于 6m/s 速度域 + 固定相机俯角，AirSim 端须用匹配的小机型，否则动力学不匹配
- 依赖：torch(CUDA) + 系统 OpenCV（勿装 pip 版 opencv-python，与 Qt 冲突）+ numpy + scipy + ruamel-yaml + 工作区内 quadrotor_msgs；首次运行 backbone 经 torch.hub 联网下载 resnet18 ImageNet 权重

## 运行（上游原方式，供参考）

```bash
cd YOPO
python test_yopo_ros.py            # 可选 --weight=saved/epoch50.pth
rviz2 -d yopo.rviz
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

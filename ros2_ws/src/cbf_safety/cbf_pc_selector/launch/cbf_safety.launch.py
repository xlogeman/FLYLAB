# 安全模式链路 (地面站"安全模式"按钮经 commands.CBF_PC_SELECTOR_CMD 拉起)。
#
# 遥控接管会自动退出避障飞行链路 (teleop_panel._takeover), 而 airsim_lidar
# 在飞行链路里 —— 纯遥控时点云会断流。本 launch 把雷达采集与降采样一并
# 托管, 让 CBF 安全滤波在纯遥控下也有障碍输入:
#   airsim_lidar      原始点云 /airsim/lidar/points_raw (传感器系 NED)
#                     use_gpu_lidar=true 优先走 RaycastLidar (SensorType 12,
#                     对齐 UE 端 Lidar1), 拿不到时回退 GPULidar
#   pc_selector_node  角度 bin 降采样 → /cbf_pc_selector/output_pc (CBF 障碍输入)
# 配置 sim_flylab.yaml 视场须与 Windows 端 settings.json Lidar1 对齐。
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    params_file = os.path.join(
        get_package_share_directory('cbf_pc_selector'),
        'config', 'sim_flylab.yaml')

    airsim_lidar = Node(
        package='flylab_flight',
        executable='airsim_lidar',
        name='airsim_lidar',
        output='screen',
        parameters=[{'use_gpu_lidar': True,
                     'lidar_period_ms': 50}])

    pc_selector = Node(
        package='cbf_pc_selector',
        executable='pc_selector_node',
        name='cbf_pc_selector',
        output='screen',
        parameters=[params_file])

    return LaunchDescription([airsim_lidar, pc_selector])

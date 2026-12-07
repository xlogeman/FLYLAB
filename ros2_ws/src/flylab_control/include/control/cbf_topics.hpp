// Copyright 2026 flylab
#ifndef CBF_TOPICS_HPP_
#define CBF_TOPICS_HPP_

/// CBF 安全滤波话题名单一来源 —— 执行层装饰器 (cbf_offboard_client.hpp)
/// 默认值与 flylab_control 的 control/gcs_topics.hpp 均引用此处, 改名只改这一处。
/// (flylab_gcs/flylab_gcs/config/topics.py 侧为 Python 常量, 需人工保持一致)

namespace flylab_control
{
namespace cbf_topics
{

/// CBF 安全滤波开关 (std_msgs/Bool, latched): 地面站安全模式按钮下发
constexpr const char * ENABLE_TOPIC = "/flylab/cbf_enable";
/// CBF 障碍降采样点云 (sensor_msgs/PointCloud2, 机体系, cbf_pc_selector 输出)
constexpr const char * OBSTACLE_TOPIC = "/cbf_pc_selector/output_pc";

}  // namespace cbf_topics
}  // namespace flylab_control

#endif  // CBF_TOPICS_HPP_

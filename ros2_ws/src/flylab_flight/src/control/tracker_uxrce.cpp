// tracker_uxrce —— 规划轨迹跟踪节点 (uXRCE-DDS 链路薄壳)
//
// 可执行名: tracker_uxrce (与避障链路 launch 对接, 保持不变)
// 链路与控制逻辑全在 flylab_control: 本文件只选链路 (Px4OffboardClientUxrce,
// /fmu 直发, 依赖 MicroXRCEAgent udp4 -p 8888) 并挂上通用 TrajectoryTracker
#include <memory>

#include <rclcpp/rclcpp.hpp>

#include <flylab_control/offboard/px4_offboard_client.hpp>
#include <flylab_control/trajectory/trajectory_tracker.hpp>

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("tracker_uxrce_node");

    flylab_control::Px4OffboardClientUxrce px4(*node);
    flylab_control::TrajectoryTracker tracker(
        *node, px4, 50.0,
        "PX4 + 轨迹跟踪混合控制节点已启动！(QGC 起飞后，在 RViz 中点击 2D Goal Pose 即接管，"
        "到达目标点后自动切回 AUTO_LOITER 交还 QGC)");

    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}

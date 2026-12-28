// tracker_mavros —— 规划轨迹跟踪节点 (MAVROS 链路薄壳)
//
// 可执行名: tracker_mavros (与避障链路 launch 对接, 保持不变)
// 链路与控制逻辑全在 flylab_control: 本文件只选链路 (Px4OffboardClientMavros,
// fcu_url:=udp://:14542@ 专属实例, 14580 会被 AirSim 抢占勿用) 并挂上通用
// TrajectoryTracker
#include <memory>

#include <rclcpp/rclcpp.hpp>

#include <flylab_control/offboard/px4_offboard_client.hpp>
#include <flylab_control/trajectory/trajectory_tracker.hpp>

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("tracker_mavros_node");

    flylab_control::Px4OffboardClientMavros px4(*node);
    flylab_control::TrajectoryTracker tracker(
        *node, px4, 20.0,
        "MAVROS + 轨迹跟踪混合控制节点已启动！(QGC 起飞后，在 RViz 中点击 2D Goal Pose 即接管，"
        "到达目标点后自动切回 AUTO.LOITER 交还 QGC)");

    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}

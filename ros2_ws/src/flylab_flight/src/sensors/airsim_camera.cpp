// airsim_camera —— 通用相机采集节点 (算法无关, 可插拔)
//
// RPC 直连 Cosys-AirSim, 按参数采集一路或多路相机发布。深度/双目/单目均
// 由参数配置, 各算法的 launch 启动实例按需配置; 多相机同一次 RPC 采集
// (硬件同步), 共用同一时间戳。
// 参数:
//   camera_names    相机名列表, 逗号分隔 (默认 "left_cam,front_cam,right_cam",
//                   需与 UE 端 settings.json 中的相机名一致)
//   image_type      AirSim ImageType 枚举值 (0=Scene 1=DepthPlanar
//                   2=DepthPerspective 3=DepthVis ...), 对所有相机生效
//   pixels_as_float -1=自动 (Scene 用 uint8, 深度类用 float32), 或显式 0/1
//   grayscale       Scene 图转灰度 (mono8) 输出, 供 ORB-SLAM3/OpenVINS 等使用
//   period_ms       采集周期 (默认 33ms = 30Hz)
//   enable_tf       广播相机安装静态 TF (默认 true)
//   tf_parent       静态 TF 父坐标系 (默认 base_link = airsim_odom 的机体系)
//   vehicle_name    默认 PX4
// 发布: /airsim/cam/<相机名>/image_raw
//       编码: 深度类 32FC1 (单位米); Scene 类 bgr8, grayscale=true 时 mono8
//       frame_id: <vehicle>/<相机名>_optical (相机光学坐标系, 与安装 TF 子系一致)
//       /airsim/cam/<相机名>/camera_info
//       针孔内参 (K/P 由 FOV + 实际分辨率计算, 零畸变, 与官方 wrapper 同公式);
//       FOV 1Hz 复查, GCS 视场滑杆/机型热换装改 FOV 后内参自动跟随
// TF:   <tf_parent> -> <vehicle>/<相机名>_body     安装位姿 (机体系)
//       <tf_parent> -> <vehicle>/<相机名>_optical  光学系 (z 前 x 右 y 下)
//       位姿来自 simGetCameraInfo (机载相机 = settings.json 安装位姿, 机体系
//       NED, 见 Cosys PawnSimApi::getCameraInfo 机载分支), 按官方 wrapper 的
//       NED->ROS 转换发布 (供 depth_mapping 的 octomap / RViz 等用 TF 的环节)
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <std_msgs/msg/float64.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_ros/static_transform_broadcaster.h>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>

#include <chrono>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "airsim_common.hpp"

class AirsimCameraNode : public rclcpp::Node {
public:
    AirsimCameraNode() : Node("airsim_camera_node") {
        // 1. 参数
        vehicle_name_ = this->declare_parameter<std::string>("vehicle_name", "PX4");
        const std::string names_str =
            this->declare_parameter<std::string>("camera_names", "left_cam,front_cam,right_cam");
        const int image_type = this->declare_parameter<int>("image_type", 0);  // 0 = Scene
        const int pixels_as_float = this->declare_parameter<int>("pixels_as_float", -1);
        grayscale_ = this->declare_parameter<bool>("grayscale", false);
        const int period_ms = this->declare_parameter<int>("period_ms", 33);
        enable_tf_ = this->declare_parameter<bool>("enable_tf", true);
        tf_parent_ = this->declare_parameter<std::string>("tf_parent", "base_link");

        // 解析相机名列表 (去空白)
        for (size_t pos = 0; pos <= names_str.size(); ++pos) {
            const size_t begin = names_str.find_first_not_of(" ,", pos);
            if (begin == std::string::npos) break;
            const size_t end = names_str.find(',', begin);
            const size_t stop = (end == std::string::npos) ? names_str.size() : end;
            camera_names_.push_back(names_str.substr(begin, stop - begin));
            pos = stop;
        }
        if (camera_names_.empty()) {
            throw std::runtime_error("camera_names 参数为空, 至少需要一个相机名");
        }

        // pixels_as_float 自动判定: 深度类需要 float 返回
        const bool is_depth = (image_type != 0);  // 非 Scene 视为深度/测距类
        const bool as_float = (pixels_as_float < 0) ? is_depth : (pixels_as_float != 0);

        // 2. 发布者 (QoS reliable, 与各算法订阅端匹配)
        auto qos = rclcpp::QoS(rclcpp::KeepLast(5)).reliable();
        for (const auto& name : camera_names_) {
            pubs_.push_back(this->create_publisher<sensor_msgs::msg::Image>(
                "/airsim/cam/" + name + "/image_raw", qos));
            info_pubs_.push_back(this->create_publisher<sensor_msgs::msg::CameraInfo>(
                "/airsim/cam/" + name + "/camera_info", qos));
        }

        // 3. 锁定 odom 节点广播的时钟基准 (与 airsim_lidar 同一机制):
        //    若依赖本节点 EMA 自校准, 相机 RPC 轮询延迟 (几十 ms, 随负载波动)
        //    会被逐渐吸收进 offset, 深度图时间轴与 odom 慢慢分叉, 跑一段时间后
        //    grid_map 的 ApproximateTime 配对失败 -> "Depth Lost!" EMERGENCY_STOP
        sub_offset_ = this->create_subscription<std_msgs::msg::Float64>(
            "/sim_clock_offset", rclcpp::QoS(rclcpp::KeepLast(1)).reliable(),
            [this](std_msgs::msg::Float64::ConstSharedPtr msg) {
                clock_sync_.lock_offset(msg->data);
                if (!offset_locked_) {
                    offset_locked_ = true;
                    RCLCPP_INFO(this->get_logger(),
                                "已锁定共享时钟基准 offset=%.3fs (来自 airsim_odom)",
                                msg->data);
                }
            });

        // 未锁定共享时钟基准告警 (与 airsim_lidar 同一机制): 相机深度图时间轴与
        // odom 分叉会导致 grid_map 配对失败, 周期性检查并显式告警 (10s 首报, 每 60s)
        lock_check_timer_ = this->create_wall_timer(std::chrono::seconds(10), [this]() {
            if (clock_sync_.is_locked() || ++lock_check_cnt_ % 6 != 1) {
                return;
            }
            RCLCPP_WARN(this->get_logger(),
                        "未收到 /sim_clock_offset, 时钟基准自校准中 (时间轴可能错位, 请启动 airsim_odom)");
        });

        // 4. 连接 AirSim
        const std::string ip = flylab::airsim_host();
        RCLCPP_INFO(this->get_logger(), "相机采集节点启动 (IP: %s, 相机: [%s], image_type=%d%s)",
                    ip.c_str(), names_str.c_str(), image_type,
                    grayscale_ ? ", 灰度输出" : "");
        try {
            client_ = flylab::connect_airsim(ip);
        } catch (const rpc::rpc_error& e) {
            RCLCPP_ERROR(this->get_logger(), "连接失败: %s", e.what());
            throw std::runtime_error("AirSim Connection Failed");
        }

        // 5. 图像请求: 所有相机打包进同一次 simGetImages 调用 (硬件同步)
        for (const auto& name : camera_names_) {
            requests_.push_back(msr::airlib::ImageCaptureBase::ImageRequest(
                name,
                static_cast<msr::airlib::ImageCaptureBase::ImageType>(image_type),
                as_float, false));
        }

        // 5.5 相机元数据 (camera_info 内参 + 安装静态 TF): simGetCameraInfo
        //     对机载相机返回 settings.json 的安装位姿 (机体系 NED) 与当前 FOV。
        //     查询失败不阻塞采集 (启动后 1Hz 定期重试补齐)
        if (enable_tf_) {
            tf_pub_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(*this);
        }
        for (const auto& name : camera_names_) {
            msr::airlib::CameraInfo info;
            bool valid = false;
            try {
                info = client_->simGetCameraInfo(name, vehicle_name_);
                valid = info.fov > 0.0f;
            } catch (const rpc::rpc_error& e) {
                RCLCPP_WARN(this->get_logger(), "查询相机 %s 元数据失败: %s (周期重试)",
                            name.c_str(), e.what());
            }
            cam_infos_.push_back(info);
            cam_info_valid_.push_back(valid);
            empty_warned_.push_back(false);
            if (valid) {
                publish_camera_tf(name, info);
            }
        }
        fov_timer_ = this->create_wall_timer(std::chrono::seconds(1),
                                             std::bind(&AirsimCameraNode::refresh_camera_meta, this));

        // 6. 采集定时器
        timer_ = this->create_wall_timer(std::chrono::milliseconds(period_ms),
                                         std::bind(&AirsimCameraNode::grab_images, this));
    }

private:
    // 相机安装静态 TF (wrapper 同款数学): 位姿为机体系 NED, 转 ROS 时
    // NED->ROS 翻转 (平移/四元数 y、z 取负); 光学系 = body_q * q(0.5,-0.5,0.5,-0.5)
    // 子坐标系带机型前缀 (<vehicle>/<名>_body|_optical), 与官方 wrapper 命名一致
    // (depth_mapping 的 RViz 参考系 PX4/depth_cam_body、octomap base_frame
    // PX4/depth_cam_optical 依赖此命名)
    void publish_camera_tf(const std::string& name, const msr::airlib::CameraInfo& info) {
        if (!tf_pub_) {
            return;
        }
        geometry_msgs::msg::TransformStamped body;
        body.header.frame_id = tf_parent_;
        body.header.stamp = this->now();
        body.child_frame_id = vehicle_name_ + "/" + name + "_body";
        body.transform.translation.x = info.pose.position.x();
        body.transform.translation.y = -info.pose.position.y();
        body.transform.translation.z = -info.pose.position.z();
        body.transform.rotation.x = info.pose.orientation.x();
        body.transform.rotation.y = -info.pose.orientation.y();
        body.transform.rotation.z = -info.pose.orientation.z();
        body.transform.rotation.w = info.pose.orientation.w();
        tf_pub_->sendTransform(body);

        geometry_msgs::msg::TransformStamped optical = body;
        optical.child_frame_id = vehicle_name_ + "/" + name + "_optical";
        const msr::airlib::Quaternionr q_body(
            body.transform.rotation.w, body.transform.rotation.x,
            body.transform.rotation.y, body.transform.rotation.z);
        const msr::airlib::Quaternionr q_opt =
            q_body * msr::airlib::Quaternionr(0.5, -0.5, 0.5, -0.5);
        optical.transform.rotation.x = q_opt.x();
        optical.transform.rotation.y = q_opt.y();
        optical.transform.rotation.z = q_opt.z();
        optical.transform.rotation.w = q_opt.w();
        tf_pub_->sendTransform(optical);
    }

    // FOV/元数据 1Hz 复查: GCS 视场滑杆 (simSetCameraFov) 与机型热换装会改
    // FOV, camera_info 内参必须跟随 (安装位姿是静态 mounting, 不复查);
    // 首次查询成功时补发 TF (启动时 RPC 未就绪的兜底)
    void refresh_camera_meta() {
        for (size_t i = 0; i < camera_names_.size(); ++i) {
            try {
                const auto info = client_->simGetCameraInfo(camera_names_[i], vehicle_name_);
                if (info.fov <= 0.0f) {
                    continue;
                }
                if (!cam_info_valid_[i]) {
                    cam_info_valid_[i] = true;
                    publish_camera_tf(camera_names_[i], info);
                }
                if (std::abs(info.fov - cam_infos_[i].fov) > 1e-3f) {
                    RCLCPP_INFO(this->get_logger(), "相机 %s FOV 变为 %.1f°, camera_info 内参已同步",
                                camera_names_[i].c_str(), info.fov);
                }
                cam_infos_[i] = info;
            } catch (const rpc::rpc_error&) {
                // RPC 抖动静默重试
            }
        }
    }

    // 针孔内参 (官方 wrapper generate_cam_info 同公式): fx=fy=(w/2)/tan(fov/2),
    // 零畸变; 宽高取实际响应尺寸 (与当帧图像严格一致)
    sensor_msgs::msg::CameraInfo build_camera_info(size_t idx, uint32_t w, uint32_t h) {
        sensor_msgs::msg::CameraInfo ci;
        ci.width = w;
        ci.height = h;
        const double fx = (w / 2.0) / std::tan(cam_infos_[idx].fov * M_PI / 360.0);
        ci.k = {fx, 0.0, w / 2.0, 0.0, fx, h / 2.0, 0.0, 0.0, 1.0};
        ci.p = {fx, 0.0, w / 2.0, 0.0, 0.0, fx, h / 2.0, 0.0, 0.0, 0.0, 1.0, 0.0};
        ci.d = {0.0, 0.0, 0.0, 0.0, 0.0};
        ci.r = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 0.0};
        return ci;
    }

    void grab_images() {
        try {
            const auto& responses = client_->simGetImages(requests_, vehicle_name_);
            if (responses.size() != requests_.size()) {
                return;
            }
            // 多相机共用同一时间戳, 经 SimClockSync 映射到统一时间轴 (未填时退回墙钟)
            const double wall_s = this->now().seconds();
            rclcpp::Time stamp = this->now();
            if (responses[0].time_stamp > 0) {
                const double mapped =
                    clock_sync_.to_ros(responses[0].time_stamp * 1e-9, wall_s);
                stamp = rclcpp::Time(static_cast<int64_t>(mapped * 1e9), RCL_ROS_TIME);
            }
            for (size_t i = 0; i < responses.size(); ++i) {
                const auto& resp = responses[i];
                std_msgs::msg::Header header;
                header.stamp = stamp;
                header.frame_id = vehicle_name_ + "/" + camera_names_[i] + "_optical";

                // 空响应 (相机已从 settings 移除/深度类 pixels_as_float 未开启):
                // 图像与 camera_info 一并跳过 —— camera_info 与图像必须成对
                // (订阅端 depth_image_proc 等要求同帧配对), 零尺寸元数据单独
                // 发出去还会让 GCS 传感心跳误判"相机在线"
                if (resp.image_data_float.empty() && resp.image_data_uint8.empty()) {
                    // 只在首次告警: 4+ 个相机 × 2s 节流也会刷满 GCS 日志,
                    // 空响应是持续性状态 (settings 移除/深度未开启), 打一次够定位
                    if (!empty_warned_[i]) {
                        empty_warned_[i] = true;
                        RCLCPP_WARN(this->get_logger(),
                                    "相机 %s 返回空图像 (相机已移除或深度类"
                                    " pixels_as_float 未开启?), camera_info 同步跳过"
                                    " (后续不再重复打印)",
                                    camera_names_[i].c_str());
                    }
                    continue;
                }
                empty_warned_[i] = false;   // 恢复出图后重新允许下次告警

                // camera_info 与图像同戳同帧发布 (订阅端 depth_image_proc
                // 等要求两者成对; FOV 元数据未就绪时跳过, 下轮补齐)
                if (cam_info_valid_[i]) {
                    auto ci = build_camera_info(i, resp.width, resp.height);
                    ci.header = header;
                    info_pubs_[i]->publish(ci);
                }

                if (!resp.image_data_float.empty()) {
                    // 深度图: 32 位浮点 (米)
                    cv::Mat img(resp.height, resp.width, CV_32FC1,
                                (void*)resp.image_data_float.data());
                    pubs_[i]->publish(*cv_bridge::CvImage(header, "32FC1", img).toImageMsg());
                } else if (!resp.image_data_uint8.empty()) {
                    // Scene 图: BGR, 可选灰度
                    cv::Mat img(resp.height, resp.width, CV_8UC3,
                                (void*)resp.image_data_uint8.data());
                    if (grayscale_) {
                        cv::Mat gray;
                        cv::cvtColor(img, gray, cv::COLOR_BGR2GRAY);
                        pubs_[i]->publish(*cv_bridge::CvImage(header, "mono8", gray).toImageMsg());
                    } else {
                        pubs_[i]->publish(*cv_bridge::CvImage(header, "bgr8", img).toImageMsg());
                    }
                }
            }
        } catch (const rpc::rpc_error& e) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                                 "抓取图像失败: RPC 通信异常! (%s)", e.what());
        }
    }

    std::unique_ptr<flylab::AirSimClient> client_;
    std::vector<rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr> pubs_;
    std::vector<rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr> info_pubs_;
    std::vector<msr::airlib::CameraInfo> cam_infos_;    // 各相机安装位姿+FOV (RPC 查询)
    std::vector<bool> cam_info_valid_;
    std::vector<bool> empty_warned_;    // 空图像告警每相机只打一次 (恢复出图复位)
    std::unique_ptr<tf2_ros::StaticTransformBroadcaster> tf_pub_;
    rclcpp::TimerBase::SharedPtr fov_timer_;
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr sub_offset_;
    rclcpp::TimerBase::SharedPtr lock_check_timer_;
    int lock_check_cnt_ = 0;
    bool offset_locked_ = false;
    std::vector<msr::airlib::ImageCaptureBase::ImageRequest> requests_;
    std::vector<std::string> camera_names_;
    rclcpp::TimerBase::SharedPtr timer_;
    std::string vehicle_name_;
    bool grayscale_ = false;
    bool enable_tf_ = true;
    std::string tf_parent_ = "base_link";
    flylab::SimClockSync clock_sync_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<AirsimCameraNode>());
    rclcpp::shutdown();
    return 0;
}

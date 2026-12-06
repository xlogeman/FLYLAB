// coord_frames.hpp —— 坐标系换算公共设施 (纯 tf2, 不依赖 AirSim 库)
//
// AirSim 原生 NED/FRD <-> ROS 标准 ENU/FLU 的向量/矩阵/四元数换算,
// 供传感器节点 (src/sensors/) 与桥接节点 (src/bridges/) 及后续
// safety_bridge 等共用。仅包含与 AirSim 坐标约定相关的纯数学函数;
// RPC/时钟等带依赖的设施仍在 airsim_common.hpp。
#pragma once

#include <cmath>

#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Vector3.h>

namespace flylab {
namespace frames {

// =========================================================================
// 坐标约定 (与 airsim_common.hpp 原注释一致):
// 绝对姿态: q_enu_flu = q_ned_to_enu * q_raw * q_frd_to_flu
//   (左乘参考系旋转, 右乘机体系旋转)
// 相对量 (机体分量 FRD->FLU): x 不变, y/z 取反
// 位置 (NED->ENU): (X,Y,Z)_enu = (Y,X,-Z)_ned
// =========================================================================

// 参考系旋转四元数: NED (x北,y东,z下) -> ENU (x东,y北,z上)
inline tf2::Quaternion q_ned_to_enu() {
    tf2::Quaternion q;
    q.setRPY(M_PI, 0, M_PI / 2.0);
    return q;
}

// 机体系反射四元数: FRD (x前,y右,z下) -> FLU (x前,y左,z上)
inline tf2::Quaternion q_frd_to_flu() {
    tf2::Quaternion q;
    q.setRPY(M_PI, 0, 0);
    return q;
}

// 绝对姿态换算: AirSim 原生四元数 (NED 参考/FRD 机体) -> ROS (ENU/FLU)
inline tf2::Quaternion quat_nedfrd_to_enuflu(const tf2::Quaternion& q_raw) {
    return q_ned_to_enu() * q_raw * q_frd_to_flu();
}

// 机体系向量 FRD -> FLU: (X,Y,Z)_flu = (X, -Y, -Z)
inline tf2::Vector3 vec_frd_to_flu(const tf2::Vector3& v_frd) {
    return tf2::Vector3(v_frd.x(), -v_frd.y(), -v_frd.z());
}

// 位置/世界向量 NED -> ENU: (X,Y,Z)_enu = (Y, X, -Z)
inline tf2::Vector3 vec_ned_to_enu(const tf2::Vector3& v_ned) {
    return tf2::Vector3(v_ned.y(), v_ned.x(), -v_ned.z());
}

// 旋转矩阵 FRD -> FLU: R_flu = M * R_ned * M^T, M = diag(1,-1,-1)
inline tf2::Matrix3x3 rot_frd_to_flu(const tf2::Matrix3x3& r_ned) {
    const tf2::Matrix3x3 m(1, 0, 0, 0, -1, 0, 0, 0, -1);
    return m * r_ned * m.transpose();
}

}  // namespace frames
}  // namespace flylab

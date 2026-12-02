# probe_kinematics.py —— 在飞行/旋转时对比 "物理真值 kinematics" 与 "IMU 输出"
# 用途: 甄别 FAST-LIO 输入 IMU 全零的层级:
#   A) simGetGroundTruthKinematics().twist.angular 非零, 但 getImuData().angular_velocity 全零
#      -> 传感器 ground_truth 指针/绑定问题 (UE 端 IMU 传感器没接到物理真值)
#   B) 两者都全零, 但 pose.orientation 仍在变化
#      -> 物理引擎没在积分 twist, pose 被外部只写位姿不改速度
#   C) 两者一致且非零
#      -> IMU 链路正常, 问题在桥接/ROS 侧
# 运行 (WSL, 你们的 airsim python 环境):
#   python3 probe_kinematics.py [可选:AirSim主机IP]
import sys, time, math

try:
    import cosysairsim as airsim
except ImportError:
    import airsim  # 旧命名兜底

def quat_to_degps(q0, q1, t0, t1):
    # 返回: 两次调用之间姿态转角 (deg) 与 dt
    dq = abs(q0 * q1)  # |w0*w1 + x0*x1 + y0*y1 + z0*z1| -> cos(theta/2)
    angle = 2.0 * math.degrees(math.acos(max(-1.0, min(1.0, dq))))
    return angle, (t1 - t0)

def main():
    import os
    # 与 flylab 桥接节点同逻辑: PX4_SIM_HOST_ADDR 环境变量优先, 缺省 172.28.144.1
    ip = sys.argv[1] if len(sys.argv) > 1 else os.environ.get("PX4_SIM_HOST_ADDR", "172.28.144.1")
    client = airsim.MultirotorClient(ip=ip)
    client.confirmConnection()
    print("connected:", ip)
    print(f"{'sim_t':>9} {'gyro_deg/s(物理GT)':>18} {'gyro_deg/s(IMU)':>16} {'quat旋转deg/s':>14} {'姿态变化':>10}")
    prev = None
    while True:
        k = client.simGetGroundTruthKinematics()
        imu = client.getImuData()
        q = k.orientation
        w = k.angular_velocity
        iw = imu.angular_velocity
        gt_dps = math.degrees(math.sqrt(w.x_val**2 + w.y_val**2 + w.z_val**2))
        imu_dps = math.degrees(math.sqrt(iw.x_val**2 + iw.y_val**2 + iw.z_val**2))
        line = f"{client.getMultirotorState().timestamp*1e-9 % 1000:9.2f} {gt_dps:18.2f} {imu_dps:16.2f}"
        if prev is not None:
            q0, t0 = prev
            # |dot(q0,q1)| = cos(dtheta/2)
            dot = abs(q0.w_val*q.w_val + q0.x_val*q.x_val + q0.y_val*q.y_val + q0.z_val*q.z_val)
            dtheta = 2.0 * math.degrees(math.acos(max(-1.0, min(1.0, dot))))
            dt = 0.2
            line += f" {dtheta/dt:14.2f} {'变化' if dtheta > 0.5 else '不动':>10}"
        else:
            line += f" {'':14} {'':>10}"
        print(line, flush=True)
        prev = (q, client.getMultirotorState().timestamp * 1e-9)
        time.sleep(0.2)

if __name__ == "__main__":
    main()

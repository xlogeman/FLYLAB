/**
* This file is part of SUPER
*
* Copyright 2025 Yunfan REN, MaRS Lab, University of Hong Kong, <mars.hku.hk>
* Developed by Yunfan REN <renyf at connect dot hku dot hk>
* for more information see <https://github.com/hku-mars/SUPER>.
* If you use this code, please cite the respective publications as
* listed on the above website.
*
* SUPER is free software: you can redistribute it and/or modify
* it under the terms of the GNU Lesser General Public License as published by
* the Free Software Foundation, either version 3 of the License, or
* (at your option) any later version.
*
* SUPER is distributed in the hope that it will be useful,
* but WITHOUT ANY WARRANTY; without even the implied warranty of
* MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
* GNU General Public License for more details.
*
* You should have received a copy of the GNU Lesser General Public License
* along with SUPER. If not, see <http://www.gnu.org/licenses/>.
*/

#include <cmath>
using std::isnan;
#include <fsm/fsm.h>
#include <utils/header/print_throttle.hpp>
#include <super_core/status_board.hpp>
#include <memory>

using namespace super_utils;

namespace fsm {
    Fsm::~Fsm() {
        StatusBoard::instance().shutdown();
        write_time_.close();
    }

    void Fsm::WriteTimeToLog() {
        write_time_ << (ros_ptr_->getSimTime() - system_start_time_) << ", ";
        for (long unsigned int i = 0; i < log_module_time.size(); i++) {
            write_time_ << log_module_time[i];
            if (i != log_module_time.size() - 1) {
                write_time_ << ", ";
            }
        }
        write_time_ << endl;
    }

    void Fsm::callReplanOnce() {
        if (stop) {
            return;
        }

        if (machine_state_ != FOLLOW_TRAJ) {
            return;
        }

        if (finish_plan) {
            return;
        }

        if (plan_from_rest_) {
            plan_from_rest_ = false;
            return;
        }

        planner_ptr_->getMap()->getNearestInfCellNot(GridType::OCCUPIED, gi_.goal_p, gi_.goal_p, 3.0);

        TimeConsuming replan_once_time("replan_once_time", false);

        RET_CODE ret_code = planner_ptr_->ReplanOnce(gi_.goal_p, gi_.goal_yaw, gi_.new_goal);
        // 状态板: 记录一次重规划结果 (成功/失败计数 + 返回码 + 走廊段数 + 耗时)
        {
            auto &sb = StatusBoard::instance();
            if (sb.active()) {
                const auto &log = planner_ptr_->getLatestReplanLog();
                int sfc = log.getSfcPieces();
                double ms = log.getTotalCompT() * 1000.0;
                if (ret_code == SUCCESS || ret_code == FINISH) {
                    sb.setReplan(true, RET_CODE_STR[ret_code], sfc, ms);
                } else if (ret_code == FAILED || ret_code == EMER) {
                    sb.setReplan(false, RET_CODE_STR[ret_code], sfc, ms);
                } else {
                    // NEW_TRAJ / NO_NEED 等中性结果: 只刷新显示, 不计数
                    sb.setLastRet(RET_CODE_STR[ret_code], sfc, ms);
                }
            }
        }
        if (ret_code == FAILED) {
//            cout << YELLOW << " -- [Fsm] ReplanOnce failed." << RESET << endl;
        } else if (!StatusBoard::instance().active()) {
            LOG_THROTTLE([&] {
                cout << GREEN << " -- [Fsm] ReplanOnce succeed." << RESET << endl;
            });
        }

        if (ret_code == EMER) {
            ChangeState("ReplanTimerCallback", EMER_STOP);
        } else if (ret_code == NEW_TRAJ) {
            ChangeState("ReplanTimerCallback", GENERATE_TRAJ);
        } else if (ret_code == SUCCESS || ret_code == FINISH) {
            gi_.new_goal = false;
            publishPolyTraj();
        }

        planner_ptr_->getModuleTimeConsuming(log_module_time);
        log_module_time[log_module_time.size() - 2] = replan_once_time.stop();
        // save on log
        replan_logs_.push_back(planner_ptr_->getLatestReplanLog());
        WriteTimeToLog();
    }

    void Fsm::callMainFsmOnce() {
        if (stop) {
            return;
        }
        static double fsm_start_time = ros_ptr_->getSimTime();
        double cur_t = (ros_ptr_->getSimTime() - fsm_start_time);
        static double last_print_t = 0.0;
        planner_ptr_->getRobotState(robot_state_);

        // 状态板: 每次回调更新里程计/位姿/速度字段
        {
            auto &sb = StatusBoard::instance();
            if (sb.active()) {
                bool odom_ok = robot_state_.rcv
                               && (ros_ptr_->getSimTime() - robot_state_.rcv_time) <= 0.1;
                sb.setOdomOk(odom_ok);
                sb.setRobot(robot_state_.p.x(), robot_state_.p.y(), robot_state_.p.z(),
                            robot_state_.v.norm());
            }
        }

        if (cur_t - last_print_t > 1.0) {
            last_print_t = cur_t;
            if ((!robot_state_.rcv || (ros_ptr_->getSimTime() - robot_state_.rcv_time) > 0.1)) {
                if (!StatusBoard::instance().active()) {
                    cout << YELLOW << " -- [Fsm] No odom." << RESET << endl;
                }
                return;
            }
            if (!started_ && !StatusBoard::instance().active()) {
                cout << YELLOW << " -- [Fsm] Wait for goal." << RESET << endl;
            }
            if (!StatusBoard::instance().active()) {
                cout << std::fixed << std::setprecision(3);
                cout << GREEN << " -- [Fsm " << cur_t << "] Current state: " << MACHINE_STATE_STR[machine_state_]
                     << RESET << endl;
            }
        }

        switch (machine_state_) {
            case INIT: {
                if (!started_) {
                    return;
                }
                // "No odom" 已由 callMainFsmOnce 顶部 1Hz 节流块打印, 此处不再重复
                ChangeState("MainFsmCallback", WAIT_GOAL);
                break;
            }
            case WAIT_GOAL: {
                if (!gi_.new_goal) {
                    return;
                } else {
                    ChangeState("MainFsmCallback", GENERATE_TRAJ);
                }
                resetVisualizedPath();
                break;
            }
            case GENERATE_TRAJ: {
                if (closeToGoal(0.1)) {
                    ChangeState("MainFsmCallback", WAIT_GOAL);
                    gi_.new_goal = false;
                    finish_plan = true;
                    return;
                }
                int retcode = planner_ptr_->PlanFromRest(gi_.goal_p, gi_.goal_yaw, gi_.new_goal);
                if (!planner_ptr_->goalValid()) {
                    LOG_THROTTLE([&] {
                        auto &sb = StatusBoard::instance();
                        if (sb.active()) {
                            sb.event(StatusBoard::Level::WARN,
                                     "[Fsm] 目标失效, 放弃本次目标. 当前 [{:.2f} {:.2f} {:.2f}], "
                                     "目标 [{:.2f} {:.2f} {:.2f}]",
                                     robot_state_.p.x(), robot_state_.p.y(), robot_state_.p.z(),
                                     gi_.goal_p.x(), gi_.goal_p.y(), gi_.goal_p.z());
                        } else {
                            cout << YELLOW << " -- [Fsm] Goal is invalid, skip this goal. cur ["
                                 << std::fixed << std::setprecision(2) << robot_state_.p.transpose()
                                 << "], goal [" << gi_.goal_p.transpose() << "]" << RESET << endl;
                        }
                    });
                    ChangeState("MainFsmCallback", WAIT_GOAL);
                    return;
                }
                if (retcode == SUCCESS || retcode == FINISH) {
                    gi_.new_goal = false;
                    plan_from_rest_ = true;
                    finish_plan = false;
                    if (retcode == FINISH) {
                        finish_plan = true;
                    }

                    publishPolyTraj();

                    ChangeState("MainFsmCallback", FOLLOW_TRAJ);
                } else {
                    LOG_THROTTLE([&] {
                        auto &sb = StatusBoard::instance();
                        if (sb.active()) {
                            sb.event(StatusBoard::Level::WARN,
                                     "[Fsm] 静止规划失败 [{}], 当前 [{:.2f} {:.2f} {:.2f}], 重试中.",
                                     RET_CODE_STR[retcode], robot_state_.p.x(),
                                     robot_state_.p.y(), robot_state_.p.z());
                        } else {
                            cout << YELLOW << " -- [Fsm] PlanFromRest failed [" << RET_CODE_STR[retcode]
                                 << "], cur [" << std::fixed << std::setprecision(2) << robot_state_.p.transpose()
                                 << "], goal [" << gi_.goal_p.transpose() << "], try replan." << RESET << endl;
                        }
                    });
                    // ros::Duration(0.1).sleep();
                }
                replan_logs_.push_back(planner_ptr_->getLatestReplanLog());
                break;
            }
            case FOLLOW_TRAJ: {
                publishCurPoseToPath();
                break;
            }
            case EMER_STOP: {
                ChangeState("MainFsmCallback", WAIT_GOAL);
                break;
            }
            default:
                break;
        }
    }

    bool Fsm::closeToGoal(const double &thresh_dis) {
        /// The close to goal should consider the the local shift
        /// All goal should be in the known free on inf map.
        /// The intermedia points should be in free space.
        double dis = (robot_state_.p - gi_.goal_p).norm();
        return dis < thresh_dis;
    }

    void Fsm::setGoalPosiAndYaw(const Vec3f &p, const Quatf &q) {

        auto click_point = p;
        if (cfg_.click_height > -5) {
            click_point.z() = cfg_.click_height;
        }

        if (planner_ptr_->getMap()->getNearestInfCellNot(GridType::OCCUPIED, click_point, gi_.goal_p, 3.0)) {
            if (!StatusBoard::instance().active()) {
                cout << GREEN << " -- [Fsm] Get goal at " << RESET << gi_.goal_p.transpose() << endl;
            }
        } else {
            if (StatusBoard::instance().active()) {
                StatusBoard::instance().event(StatusBoard::Level::ERROR,
                                              "[Fsm] Goal is deeply occupied, skip this goal.");
            } else {
                fmt::print(fg(fmt::color::indian_red), "Goal is deeply occupied, skip this goal.\n");
            }
            return;
        }

        if ((robot_state_.p - gi_.goal_p).norm() <
            0.1) {
            //                print(fg(color::gray), " -- [Rviz] Too close to goal, skip this target.\n");
            return;
        }

        if (cfg_.click_yaw_en) {
            if (isnan(q.w()) || isnan(q.x()) || isnan(q.y()) || isnan(q.z())) {
                gi_.goal_yaw = NAN;
                ros_ptr_->info(" -- [Fsm] Receive click goal at: [{}, {}, {}]; goal yaw disabled",
                               gi_.goal_p.x(), gi_.goal_p.y(), gi_.goal_p.z());
            } else {
                gi_.goal_yaw = geometry_utils::get_yaw_from_quaternion(q);
                if (!StatusBoard::instance().active()) {
                    cout << GREEN << " -- [Fsm] Receive click goal at: [" << gi_.goal_p.transpose()
                         << "]; goal yaw: " << gi_.goal_yaw * 57.3 << " deg" << RESET << endl;
                }
            }

        } else {
            gi_.goal_yaw = NAN;
            if (!StatusBoard::instance().active()) {
                cout << GREEN << " -- [Fsm] Receive click goal at: [" << gi_.goal_p.transpose()
                     << "]; goal yaw disabled" << RESET << endl;
            }
        }

        // 状态板: 记录新目标
        if (StatusBoard::instance().active()) {
            auto &sb = StatusBoard::instance();
            sb.setGoal(gi_.goal_p.x(), gi_.goal_p.y(), gi_.goal_p.z(), gi_.goal_yaw);
            if (std::isnan(gi_.goal_yaw)) {
                sb.event(StatusBoard::Level::INFO, "[Fsm] 新目标 [{:.2f} {:.2f} {:.2f}], yaw 随速度方向",
                         gi_.goal_p.x(), gi_.goal_p.y(), gi_.goal_p.z());
            } else {
                sb.event(StatusBoard::Level::INFO, "[Fsm] 新目标 [{:.2f} {:.2f} {:.2f}], yaw {:.1f}°",
                         gi_.goal_p.x(), gi_.goal_p.y(), gi_.goal_p.z(), gi_.goal_yaw * 57.2957795);
            }
        }

        started_ = true;
        gi_.new_goal = true;
    }

    void Fsm::ChangeState(const string &call_func, const MACHINE_STATE &new_state) {
        auto &sb = StatusBoard::instance();
        if (sb.active()) {
            sb.setFsmState(MACHINE_STATE_STR[int(new_state)]);
            sb.event(StatusBoard::Level::INFO, "[Fsm] 状态 {} → {} ({})",
                     MACHINE_STATE_STR[int(machine_state_)],
                     MACHINE_STATE_STR[int(new_state)], call_func);
        } else {
            fmt::print(fg(fmt::color::green), " -- [Fsm]: [{}] change state from [{}] to [{}].\n", call_func,
                       MACHINE_STATE_STR[int(machine_state_)], MACHINE_STATE_STR[int(new_state)]);
        }
        machine_state_ = new_state;
    }
}

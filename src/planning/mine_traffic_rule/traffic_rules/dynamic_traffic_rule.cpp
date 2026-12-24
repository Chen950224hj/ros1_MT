/*!
 * @file dynamic_traffic_rule.cpp
 * @brief 动态交通规则处理
 * @author HuPeiLin
 * @date 2025-07-30
 * @version 1.0
 * @copyright Copyright (C) 2025 The Zpollo Authors. All Rights Reserved.
 */

#include "dynamic_traffic_rule.h"
#include "common/TrajectoryPoint.h"
#include "common/Configs.h"
#include "../../planner/follow_stop_recovery.h"

extern Param_Configs Config_;

namespace zpollo
{
    namespace planning
    {

        bool DynamicTrafficRule::ApplyRule(std::shared_ptr<Frame> &frame)
        {
            auto beforeTime = std::chrono::steady_clock::now(); // 计时开始
            // 获取当前参考线索引
            const auto ref_index = frame->planning_status.ref_index;
            // std::cout << "ref_index:--------------------" << ref_index << std::endl;
            const auto total_refs = frame->reference_lines.size();

            // 检查参考线索引有效性
            if (ref_index < 0 || ref_index >= total_refs)
            {
                // std::cout << "Invalid reference line index: " << ref_index;
                return false;
            }

            // 获取当前的参考线
            frame->current_reference_line = frame->reference_lines[ref_index];
            auto afterreference_lineTime = std::chrono::steady_clock::now(); // 计时结束
            double durationreference_line_millsecond = std::chrono::duration<double, std::milli>(afterreference_lineTime - beforeTime).count();
            // std::cout << "reference_line compute time:" << durationreference_line_millsecond << "ms" << std::endl;
            // int ref_gear = frame->current_reference_line.get_direction();
            // current_gear = next_gear;
            // next_gear = frame->chassis.ActualGear;
            // if (current_gear == 1 && next_gear == 0)
            // {
            //   gear_trigger = 1;
            // }
            // else if (current_gear == 2 && next_gear == 0)
            // {
            //   gear_trigger = 2;
            // }
            // else
            // {
            //   gear_trigger = 0;
            // }
            const auto &cur_ref = frame->current_reference_line;
            if (!cur_ref)
            {
                // std::cout << "Null ReferenceLine at index: " << ref_index;
                return false;
            }

            // 获取当前的车辆位置状态
            PathPoint ego_cur_state;
            ego_cur_state.x = frame->localization.e;
            ego_cur_state.y = frame->localization.n;
            ego_cur_state.v = std::abs(frame->localization.vel);
            ego_cur_state.theta = normalizeYawToRadian(frame->localization.Heading);
            // 计算当前的S，L值
            // auto ego_cur_sl = cur_ref->GetFrenetPoint(ego_cur_state);
            auto ego_cur_sl = PathMatcher::GetPathFrenetCoordinate(cur_ref->reference_points(),
                                                                   ego_cur_state.x, ego_cur_state.y);

            // ###########剩余路径计算####################
            size_t cur_index = frame->reference_lines[ref_index]->GetNearestReferenceIndex(ego_cur_sl.first);
            double accumlate_s = 0.0;
            double last_s = ego_cur_sl.first;
            std::vector<common::TrajectoryPoint> unreached_trajectory;

            auto aftersl_lineTime = std::chrono::steady_clock::now(); // 计时结束
            double durationsl_millsecond = std::chrono::duration<double, std::milli>(aftersl_lineTime - afterreference_lineTime).count();
            // std::cout << "s,l compute time:" << durationsl_millsecond << "ms" << std::endl;

            for (int i = ref_index; i < frame->reference_lines.size(); i++)
            {
                auto ref_line = frame->reference_lines[i];
                for (size_t j = cur_index; j < ref_line->Length() - 30;)
                {
                    auto ref_line_poits = ref_line->path_reference()[j];
                    common::TrajectoryPoint traj_point;
                    // traj_point.x = frame->reference_lines[i]->path_reference().at(j).get_x();
                    // traj_point.y = frame->reference_lines[i]->path_reference().at(j).get_y();
                    // traj_point.yaw = frame->reference_lines[i]->path_reference().at(j).heading();
                    traj_point.x = ref_line_poits.get_x();
                    traj_point.y = ref_line_poits.get_y();
                    traj_point.yaw = ref_line_poits.heading();
                    unreached_trajectory.emplace_back(traj_point);
                    // double delta_s = frame->reference_lines[i]->get_accumulated_s().at(j) - last_s;
                    double cur_s = frame->reference_lines[i]->get_accumulated_s()[j];
                    double delta_s = cur_s - last_s;

                    accumlate_s += delta_s;
                    // last_s = frame->reference_lines[i]->get_accumulated_s().at(j);
                    last_s = cur_s;
                    if (accumlate_s > 50.0)
                        break;
                    j = j + 30;
                }
                last_s = 0.0;
                cur_index = 0;
                if (accumlate_s > 50.0)
                    break;
            }
            frame->mqtt_status_info.vehicle_info.unreached_trajectory = unreached_trajectory;
            // ##########################################

            auto afterunreached_trajectory_lineTime = std::chrono::steady_clock::now(); // 计时结束
            double durationunreached_trajectory_millsecond = std::chrono::duration<double, std::milli>(afterunreached_trajectory_lineTime - aftersl_lineTime).count();
            // std::cout << "unreached_trajectory compute time:" << durationunreached_trajectory_millsecond << "ms" << std::endl;

            const auto cur_ref_speed = cur_ref->GetSpeedLimitFromS(ego_cur_sl.first);
            frame->des_status_info.plan_status.current_road_limit.limit_vel = cur_ref_speed;


            // 临时限速: 与动作互补的连续参数, 每周期生效且只降不升, <=0 表示不限速。
            const double cmd_limit_vel = frame->current_param.limit_vel;
            if (std::isfinite(cmd_limit_vel) && cmd_limit_vel > 0.0)
            {
                const double cmd_limit_vel_mps = cmd_limit_vel / 3.6;
                if (frame->planning_target.cruise_speed() > cmd_limit_vel_mps)
                {
                    frame->planning_target.set_cruise_speed(cmd_limit_vel_mps);
                }
            }
            
            double effective_follow_distance = Config_.FLAGS_follow_distance;
            const double cmd_follow_distance = frame->current_param.follow_distance;
            if (std::isfinite(cmd_follow_distance) && cmd_follow_distance > 0.0)
                effective_follow_distance = cmd_follow_distance;

            // 障碍消失 / 跟车前车拉开 → 自动恢复行驶（须在 pause 清零 cruise 之前）。
            // const bool obstacle_stop_recovered = ApplyObstacleStopRecovery(
            //     frame, effective_follow_distance,
            //     Config_.FLAGS_follow_distance_hysteresis, nullptr);
            const bool obstacle_stop_recovered = false;

            // 任务进行中
            if (frame->chassis.ActualGear != 0)
            {
            // 任务完成(3)是终态，不被"在档"覆盖；只有重新驶离终点才允许降回
                if (frame->des_status_info.task_status != 3)
                {
                    frame->des_status_info.task_status = 1;
                }
            }
            else
            {
                // 任务暂停：距参考线终点仍大于到达阈值
                if (!obstacle_stop_recovered &&
                    frame->des_status_info.task_status == 1 &&
                    cur_ref->get_accumulated_s().back() - ego_cur_sl.first >
                        Config_.FLAGS_goal_reached_threshold)
                {
                    frame->des_status_info.task_status = 2;
                }
                if (!obstacle_stop_recovered &&
                    frame->des_status_info.primary_fault == 19)
                {
                    frame->des_status_info.task_status = 2;
                }
            }

            // 更新参考线以及任务完成状态
            // std::cout << "------------------cur_ref->get_accumulated_s().back()----------------------------:" << cur_ref->get_accumulated_s().back() << std::endl;
            // std::cout << "------------------ego_cur_sl.first----------------------------:" << ego_cur_sl.first << std::endl;

            if (cur_ref->get_accumulated_s().back() - ego_cur_sl.first <
                    Config_.FLAGS_goal_reached_threshold &&
                frame->chassis.ActualGear == 0)
            {
                // if (frame->planning_status.ref_index == frame->reference_lines.size() - 1)
                // {
                //     frame->des_status_info.task_status = 3;
                // }
                // else
                // {
                //     frame->planning_status.ref_index += 1;
                // }
            }
            // 获取静态交通规则停止点信息（限速已在上方写入 plan_status）
            auto cur_ref_stop_point = cur_ref->get_accumulated_s().back();
            double ego_cur_s;
            // std::cout << "------------------ego_cur_sl.first----------------------------:" << ego_cur_sl.first << std::endl;
            // std::cout << "------------------cur_ref_stop_point----------------------------:" << cur_ref_stop_point << std::endl;
            // std::cout << "------------------cur_ref_first_point----------------------------:" << cur_ref->get_accumulated_s().front() << std::endl;

            if (ego_cur_sl.first < 0.5)
            {
                ego_cur_s = 0.5;
            }
            else if (ego_cur_sl.first > cur_ref_stop_point)
            {
                ego_cur_s = cur_ref_stop_point;
            }
            else
            {
                ego_cur_s = ego_cur_sl.first;
            }
            // frame->planning_status.path_type = cur_ref->GetPathTypeFromS(ego_cur_s);
            auto cur_type = cur_ref->GetPathTypeFromS(ego_cur_s);
            auto end_type = cur_ref->GetPathTypeFromS(cur_ref_stop_point - 1.0);
            frame->planning_status.path_type = (end_type == "DRIVING") ? end_type : cur_type;
            auto start_type = cur_ref->GetPathTypeFromS(cur_ref->get_accumulated_s().front() + 1.0 );
            // frame->planning_status.path_type = (end_type == "PARKING") ? end_type : cur_type;
            if(start_type == "DRIVING" ){
                frame->planning_status.path_type = "DRIVING";
            }

            // ###########子任务反馈####################
            // 反馈"当前子任务下标 + 最近完成的子任务下标", 完成判据是 ego 驶过该子任务区间的末端 s。
            // 完成状态做成单调只增的水平量: 相邻子任务区间连续时, 完成与切换发生在同一帧,
            // 瞬时的 bool 会直接被翻回去, 上层按各自周期采样必然漏掉; 水平量则随时可读。
            // 参考线区间表由 GlobalRouting 的路段 sub_task_index 带下来。
            const int cur_sub_task_index = cur_ref->GetSubTaskIndexFromS(ego_cur_s);
            if (cur_sub_task_index > frame->planning_status.current_sub_task_index)
            {
                // 进入下一个子任务 → 上一个子任务必定已驶过其区间末端 s
                if (frame->planning_status.current_sub_task_index >= 0)
                {
                    frame->planning_status.finished_sub_task_index =
                        frame->planning_status.current_sub_task_index;
                }
                frame->planning_status.current_sub_task_index = cur_sub_task_index;
            }
            // 末端 s 判定: 当前子任务在本参考线上的区间末端已被驶过 → 记入完成下标
            if (frame->planning_status.current_sub_task_index >= 0 &&
                frame->planning_status.finished_sub_task_index <
                    frame->planning_status.current_sub_task_index)
            {
                const double sub_task_end_s =
                    cur_ref->GetSubTaskEndS(frame->planning_status.current_sub_task_index);
                if (sub_task_end_s >= 0.0 && ego_cur_s >= sub_task_end_s)
                {
                    frame->planning_status.finished_sub_task_index =
                        frame->planning_status.current_sub_task_index;
                }
            }
            // 任务整体完成: 当前(最后一个)子任务一并置完成
            if (frame->des_status_info.task_status == 3 &&
                frame->planning_status.current_sub_task_index >= 0)
            {
                frame->planning_status.finished_sub_task_index =
                    frame->planning_status.current_sub_task_index;
            }
            frame->des_status_info.current_sub_task_index = frame->planning_status.current_sub_task_index;
            frame->des_status_info.finished_sub_task_index = frame->planning_status.finished_sub_task_index;

            // std::cout << "------------------path_type----------------------------:" << frame->planning_status.path_type << std::endl;

            auto afterpathrulemsgTime = std::chrono::steady_clock::now(); // 计时结束
            double durationpathrulemsg_millsecond = std::chrono::duration<double, std::milli>(afterpathrulemsgTime - afterunreached_trajectory_lineTime).count();
            // std::cout << "pathrulemsg compute time:" << durationpathrulemsg_millsecond << "ms" << std::endl;
            // PlanningTarget planning_target(cur_ref_speed,
            //     cur_ref_stop_point, cur_ref->get_accumulated_s());
            // frame->planning_target = std::move(planning_target);
            //    frame->planning_target.set     //加接口和初始化
            if (frame->des_status_info.task_status == 1 && !frame->planning_target.enable_detour())
            {
                frame->planning_target.set_cruise_speed(cur_ref_speed);

                // 恢复行驶时，若停点仍停在“暂停瞬间的车位”，必须复位为当前参考线终点。
                // 成因：空档瞬间 ActualGear==0 → 下面把 task_status 置 2 → 该分支写入
                //   stop_point = ego 当前 s（车下）；档位恢复后只恢复了 cruise，停点无人复位。
                // 后果：Lattice 停点闸（lon_end_s + buffer > stop_point）把纵向采样全部过滤
                //   → 空轨迹 → 102，车辆在运动（倒车）中被强行保持（现场 stop_dis=0 的那批帧）。
                // 显式停车指令（4 定点停车 / 6 急停 / 9 关闭任务）不在此处复位，避免打断真实停车。
                const bool explicit_stop_cmd =
                    command_.type == 4 || command_.type == 6 || command_.type == 9;
                if (!explicit_stop_cmd &&
                    frame->planning_target.stop_point() <= ego_cur_sl.first + 0.05)
                {
                    std::cout << "[traffic_rule.recover_stop_point] stop_point="
                              << frame->planning_target.stop_point()
                              << " <= ego_s=" << ego_cur_sl.first
                              << " → restore to ref_end=" << cur_ref_stop_point << std::endl;
                    frame->planning_target.set_stop_point(true, cur_ref_stop_point);
                }
            }
            // frame->planning_target.set_cruise_speed(cur_ref_speed);
            // frame->planning_target.set_stop_point(false, cur_ref_stop_point);
            frame->planning_target.set_accumulated_s(cur_ref->get_accumulated_s());

            if (frame->des_status_info.task_status != 1)
            {
                // 默认设置规划目标为速度0，停止点为当前位置
                // std::cout << "------------------frame->planning_target.set_enable_detour(false);-------------------------------- status:" << frame->des_status_info.task_status << std::endl;
                frame->planning_target.set_cruise_speed(0.0);
                frame->planning_target.set_stop_point(true, ego_cur_sl.first);
                frame->planning_target.set_enable_detour(false);
            }

            // if (frame->des_status_info.task_status == 3)
            // {
            //     frame->has_new_command = false; // 重置标志
            //     // 清空全局路由
            //     frame->routing_infos.clear();
            //     // 清空参考线
            //     frame->reference_lines.clear();
            //     frame->planning_status.ref_index = 0;

            //     frame->des_status_info.primary_fault = 0;

                // frame->des_status_info.task_id = "";
            // }
            // std::cout << "当前命令为：+++++++++++++++++++++" << command_.type << std::endl;
            // std::cout << "当前状态为：+++++++++++++++++++++" << frame->des_status_info.task_status << ";  enable:" << frame->planning_target.enable_detour() << std::endl;

            if (frame->has_new_command)
            { // 仅在有新命令时执行
                // frame->has_new_command = false;  // 重置标志

                command_ = frame->current_command.active_command;
                /*
                    根据当前s设置巡航速度
                */

                /*
                    动作指令类型, 0(默认): 无动作, 1: 开启任务, 2: (暂停后)继续行驶,
                                3: 停障后绕障行驶, 4: 停止点停车, 5: 缓速停车,
                                6: 急停, 7: 衔接任务, 8: 强行超车, 9: 关闭任务
                */
                switch (command_.type)
                {
                case 1:
                    // 设置静态交通规则下的规划目标
                    frame->planning_target.set_cruise_speed(cur_ref_speed);
                    frame->planning_target.set_stop_point(true, cur_ref_stop_point);
                    break;

                case 2:
                    if (frame->des_status_info.task_status == 2)
                    {
                        // 恢复静态交通规则下的规划目标
                        frame->planning_target.set_cruise_speed(cur_ref_speed);
                        frame->planning_target.set_stop_point(true, cur_ref_stop_point);
                    }
                    break;

                case 3:
                    if (frame->des_status_info.task_status == 2 && !frame->planning_target.enable_detour())
                    {
                        // 恢复静态交通规则下的规划目标
                        // std::cout << "set_enable_detour:" << frame->planning_target.enable_detour() << std::endl;
                        frame->planning_target.set_enable_detour(true);
                        // 决策下发的普通绕障: 反馈走 detour_flag
                        frame->planning_status.detour_source =
                            static_cast<int>(DetourSource::DETOUR);
                        // 普通绕障与超车一致：保持路段巡航速度，不再压低速(原 1.6)
                        frame->planning_target.set_cruise_speed(cur_ref_speed);
                        frame->planning_target.set_stop_point(true, cur_ref_stop_point);
                    }
                    break;

                case 4:
                {
                    auto stop_point = command_.stop_pose;
                    auto ego_stop_sl = PathMatcher::GetPathFrenetCoordinate(cur_ref->reference_points(),
                                                                            stop_point.position_x, stop_point.position_y);

                    frame->planning_target.set_enable_detour(false);
                    frame->planning_status.detour_source = static_cast<int>(DetourSource::NONE);
                    frame->planning_target.set_cruise_speed(0.0);
                    frame->planning_target.set_stop_point(true, ego_stop_sl.first);

                    break;
                }
                case 5:
                    frame->planning_target.set_cruise_speed(0.0);
                    break;

                case 6:
                    // 默认设置规划目标为速度0，停止点为当前位置
                    frame->planning_target.set_cruise_speed(0.0);
                    frame->planning_target.set_stop_point(true, ego_cur_sl.first);
                    frame->planning_target.set_enable_detour(false);
                    frame->planning_status.detour_source = static_cast<int>(DetourSource::NONE);
                    break;

                case 7:
                    /* code */
                    break;

                case 8:
                    // 强行超车: 不要求先停障/暂停，行驶中直接开启绕障；与停车类指令互斥。
                    frame->planning_target.set_enable_detour(true);
                    // 超车底层使用绕障逻辑，按来源单独反馈：
                    frame->planning_status.detour_source = static_cast<int>(DetourSource::OVERTAKING);
                    // 超车速度使用当前路段巡航速度，并设置路段终点为停止点：
                    frame->planning_target.set_cruise_speed(cur_ref_speed);
                    frame->planning_target.set_stop_point(true, cur_ref_stop_point);
                    // std::cout << "------强行超车指令：不停车直接绕障-----" << std::endl;
                    break;

                case 9:
                    // 默认设置规划目标为速度0，停止点为当前位置
                    frame->planning_target.set_cruise_speed(0.0);
                    frame->planning_target.set_stop_point(true, ego_cur_sl.first);
                    frame->planning_target.set_enable_detour(false);
                    frame->planning_status.detour_source = static_cast<int>(DetourSource::NONE);

                    // 清空全局路由
                    frame->routing_infos.clear();
                    // 清空参考线
                    // frame->reference_lines.clear();

                    // 重置任务状态
                    frame->des_status_info.task_status = 0;
                    frame->des_status_info.primary_fault = 0;

                    frame->des_status_info.task_id = "";

                    frame->planning_status.ref_index = 0;
                    break;

                default:
                    break;
                }

            }
            return true;
        }

        double DynamicTrafficRule::normalizeYawToRadian(double yaw)
        {
            double radian = yaw * M_PI / 180.0;
            while (radian > M_PI)
            {
                radian -= 2 * M_PI;
            }
            while (radian < -M_PI)
            {
                radian += 2 * M_PI;
            }
            return radian;
        }
    } // namespace planning
} // namespace zpollo

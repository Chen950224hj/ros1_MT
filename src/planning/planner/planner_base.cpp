/*!
 * @file planner_base.cpp
 * @brief 规划器基类实现：车态/参考线/场景更新、轨迹拼接、结果回写
 *
 * @author HuPeiLin
 * @date 2025-08-04
 * @version 1.3
 * @copyright Copyright (C) 2025 The Zpollo Authors. All Rights Reserved.
 */

#include "planner_base.h"

#include <cmath>
#include <chrono>
#include <ctime>
#include <iomanip>
#include <iostream>

namespace zpollo
{
    namespace planning
    {
        namespace
        {
            bool HasValidObstacleId(const std::string &obs_id)
            {
                return !obs_id.empty() && obs_id != "NAN";
            }

            const Obstacle *FindObstacleById(const std::string &obs_id)
            {
                for (const auto &obstacle : all_obs_)
                {
                    if (obstacle.obstacle_id == obs_id)
                    {
                        return &obstacle;
                    }
                }
                return nullptr;
            }

        } // namespace

        PlannerBase::PlannerBase()
        {
            // 默认：Lattice + 横向 QP
            use_what_planner = 2;
            FLAGS_lateral_optimization = true;

            waypoints_vis_pub_ = n.advertise<nav_msgs::Path>("/xsj/planning/dynamic_waypoints_vis", 10);
            detour_obs_pub_ = n.advertise<vehicle_plan::DetourObs>("/planning/detour_obs", 10);
            ctrl_pub = n.advertise<vehicle_plan::Plan_2_ctrl>("plan_info_ctrl", 1);

            gear = 22;
            ego_is_running = false;
            set_reference = false;
            default_cruise_speed = 0.0;
            ptr_path_time_graph_ = std::make_shared<PathTimeGraph>();
        }

        void PlannerBase::UpdateVehicleState(const GPS &gps, const Chassis &can)
        {
            // --- 位姿 / 速度 ---
            gps_status = gps.Status;
            vehicle_state.x = gps.e;
            vehicle_state.y = gps.n;
            // 速度来源按车型配置（configs_<车型>.yaml 的 speed_source）：
            //   gps     → 矿卡：/gps_data 的 vel，单位已是 m/s
            //   chassis → 物流小车：/chassis_state 的 ActualSpeed，单位 km/h，需换算
            if (Config_.speed_source == "chassis")
            {
                vehicle_state.v = std::abs(can.ActualSpeed) / 3.6;
            }
            else
            {
                vehicle_state.v = std::abs(gps.vel);
            }
            vehicle_state.theta = normalizeYawToRadian(gps.Heading);
            if (reference_direction == 2)
            {
                // 倒车参考线：航向取反 180°
                vehicle_state.theta = normalizeYawToRadian(gps.Heading + 180.0);
            }

            // --- 档位边沿（0↔1 / 0↔2）---
            current_gear = next_gear;
            next_gear = can.ActualGear;
            if (current_gear == 0 && next_gear == 1)
            {
                gear_trigger = 1;
            }
            if (current_gear == 0 && next_gear == 2)
            {
                gear_trigger = 2;
            }
            if (current_gear == 1 && next_gear == 0)
            {
                gear_trigger = 0;
            }
            if (current_gear == 2 && next_gear == 0)
            {
                gear_trigger = 0;
            }
            gear = can.ActualGear;

            if (reference_direction == 2)
            {
                vehicle_state.kappa = -vehicle_state.kappa;
            }
        }

        void PlannerBase::UpdateReferenceLine(const std::shared_ptr<ReferenceLine> &ref_line)
        {
            if (ref_line == nullptr)
            {
                return;
            }
            if (gear == 0)
            {
                if (bound_reference_line_.get() != ref_line.get())
                {
                    // 新参考线安装(新任务/新路段/前进↔倒车)：上一段的泊车冻结轨迹与停点
                    // 缓存基于旧线几何，已失效；清掉避免 FillParkingModeTrajectory 的
                    // stop_ref 复用分支把旧线点拼进新线轨迹。
                    stop_ref_points.clear();
                    stop_ref_line = ReferenceLine();
                    last_obs_stop_s = 1000000.0;
                    last_obs_speed = 1000.0;
                    bound_reference_line_ = ref_line;
                }
                reference_points = ref_line->reference_points();
                accumulated_s = ref_line->get_accumulated_s();
                reference_direction = ref_line->get_direction();
            }
        }

        void PlannerBase::UpdateScenario(const std::vector<int> &region_ids, const std::string &type)
        {
            (void)region_ids;
            // 行车 / 泊车切换横向缓冲与 plan_mode（泊车 FLAGS_plan_mode=true）
            if (type == "DRIVING")
            {
                scenario_type_ = "DRIVING";
                Config_.FLAGS_plan_mode = false;
                // Config_.FLAGS_lateral_ignore_buffer = 1.0;
                // Config_.FLAGS_default_reference_line_width = 1.74;
            }
            else if (type == "PARKING")
            {
                scenario_type_ = "PARKING";
                Config_.FLAGS_plan_mode = true;
                // Config_.FLAGS_lateral_ignore_buffer = 1.0;
                // Config_.FLAGS_default_reference_line_width = 1.74;
            }
            else if (type == "UNKNOWN")
            {
                scenario_type_ = "UNKNOWN";
                Config_.FLAGS_plan_mode = false;
                // Config_.FLAGS_lateral_ignore_buffer = 1.0;
                // Config_.FLAGS_default_reference_line_width = 1.74;
                std::cout << "------------------UNKNOWN-------------------------" << std::endl;
            }
            else
            {
                scenario_type_ = "UNKNOWN";
                Config_.FLAGS_plan_mode = false;
            }
        }

        void PlannerBase::UpdatePlannerResult(std::shared_ptr<Frame> &frame)
        {
            // 障碍摘要 → 决策
            frame->des_status_info.obs_status.per_start_s = local_result.peception_obstacles_min_s;
            frame->des_status_info.obs_status.per_end_s = local_result.peception_obstacles_max_s;
            frame->des_status_info.obs_status.per_start_l = local_result.peception_obstacles_min_l;
            frame->des_status_info.obs_status.per_end_l = local_result.peception_obstacles_max_l;

            frame->des_status_info.obs_status.mqtt_start_s = local_result.mqtt_obstacles_min_s;
            frame->des_status_info.obs_status.mqtt_end_s = local_result.mqtt_obstacles_max_s;
            frame->des_status_info.obs_status.mqtt_start_l = local_result.mqtt_obstacles_min_l;
            frame->des_status_info.obs_status.mqtt_end_l = local_result.mqtt_obstacles_max_l;
            frame->des_status_info.obs_status.obs_dis =
                std::min(local_result.peception_obstacles_min_s, local_result.mqtt_obstacles_min_s);

            // 规划状态 → 决策
            frame->des_status_info.plan_status.goal_dis = local_result.goal_dis;
            frame->des_status_info.plan_status.control_lat_error = local_result.lateral_mpc_error;
            frame->des_status_info.plan_status.plan_lat_error = local_result.lateral_lane_error;
            frame->des_status_info.plan_status.reference_offset = local_result.ego_lane_error;
            frame->des_status_info.plan_status.meet_flag = local_result.meeting_flag;
            frame->des_status_info.plan_status.car_following_model = local_result.car_following_model;
            const bool is_overtaking = frame->planning_status.detour_source == static_cast<int>(DetourSource::OVERTAKING);
            frame->des_status_info.plan_status.overtaking_flag = local_result.detour_flag && is_overtaking;
            frame->des_status_info.plan_status.detour_flag = local_result.detour_flag && !is_overtaking;
            frame->des_status_info.plan_status.computing_time = local_result.computing_time;
            frame->des_status_info.plan_status.yaw_error = local_result.yaw_error;
            frame->des_status_info.plan_status.stop_dis = local_result.stop_dis;
            frame->des_status_info.current_speed_limit = local_result.cruise_v;
            frame->des_status_info.plan_status.travelled_distance = local_result.plan_s;

            // 监控用障碍计数（保留在 planning_status 中）
            frame->planning_status.obs_num = local_result.obs_num;
            frame->planning_status.original_obs_num = local_result.original_obs_num;

            // 挡路障碍物详细信息写入 des_status_info.obs_status.outline_obs（供决策和监控使用）
            frame->des_status_info.obs_status.outline_obs.id = local_result.obs_id;
            frame->des_status_info.obs_status.outline_obs.semantic.type = local_result.obs_type;
            frame->des_status_info.obs_status.outline_obs.shape.type = -1;
            frame->des_status_info.obs_status.outline_obs.state.twist_covariance.twist.linear.x = 0.0;
            frame->des_status_info.obs_status.outline_obs.state.pose_covariance.pose.orientation.x = 0.0;
            frame->des_status_info.obs_status.outline_obs.state.pose_covariance.pose.orientation.y = 0.0;
            frame->des_status_info.obs_status.outline_obs.state.pose_covariance.pose.orientation.z = 0.0;
            frame->des_status_info.obs_status.outline_obs.state.pose_covariance.pose.orientation.w = 1.0;

            // 记录当前挡路障碍的形状、速度和航向。
            if (HasValidObstacleId(local_result.obs_id))
            {
                const Obstacle *obstacle = FindObstacleById(local_result.obs_id);
                if (obstacle != nullptr)
                {
                    frame->des_status_info.obs_status.outline_obs.shape.type = obstacle->obstacle_shape;
                    frame->des_status_info.obs_status.outline_obs.state.twist_covariance.twist.linear.x = obstacle->obstacle_velocity;
                    // std::cout << "obstacle->obstacle_velocity: " << obstacle->obstacle_velocity << std::endl;
                    obs_type_ = obstacle->obstacle_type;
                    obs_speed_ = obstacle->obstacle_velocity;
                    double half_yaw = obstacle->obstacle_theta * 0.5;
                    frame->des_status_info.obs_status.outline_obs.state.pose_covariance.pose.orientation.z = std::sin(half_yaw);
                    frame->des_status_info.obs_status.outline_obs.state.pose_covariance.pose.orientation.w = std::cos(half_yaw);
                }
                else
                {
                    // id 有效但对象已不在本周期障碍列表：同样清类型/速度，防旧值沿用
                    obs_type_ = -100;
                    obs_speed_ = 0.0;
                }
            }
        }

        void PlannerBase::RearCenteredKinematicBicycleModel(const double predicted_time_horizon,
                                                            const PlanningTrajectoryPoint & /*cur_vehicle_state*/)
        {
            double dt = 0.05;
            double cur_x = vehicle_state.x;
            double cur_y = vehicle_state.y;
            double cur_phi = vehicle_state.theta;
            double cur_v = vehicle_state.v;
            double cur_a = vehicle_state.a;
            double next_x = cur_x;
            double next_y = cur_y;
            double next_phi = cur_phi;
            double next_v = cur_v;
            if (dt >= predicted_time_horizon)
            {
                dt = predicted_time_horizon;
            }

            double countdown_time = predicted_time_horizon;
            bool finish_flag = false;
            static constexpr double kepsilon = 1e-8;
            while (countdown_time > kepsilon && !finish_flag)
            {
                countdown_time -= dt;
                if (countdown_time < kepsilon)
                {
                    dt = countdown_time + dt;
                    finish_flag = true;
                }
                const double intermidiate_phi = cur_phi + 0.5 * dt * cur_v * vehicle_state.kappa;
                next_phi = cur_phi + dt * (cur_v + 0.5 * dt * cur_a) * vehicle_state.kappa;
                next_x = cur_x + dt * (cur_v + 0.5 * dt * cur_a) * std::cos(intermidiate_phi);
                next_y = cur_y + dt * (cur_v + 0.5 * dt * cur_a) * std::sin(intermidiate_phi);
                next_v = cur_v + dt * cur_a;
                cur_x = next_x;
                cur_y = next_y;
                cur_phi = next_phi;
                cur_v = next_v;
            }

            x_init = next_x;
            y_init = next_y;
            v_init = next_v;
            a_init = vehicle_state.a;
            theta_init = next_phi;
            kappa_init = vehicle_state.kappa;
            init_relative_time = (ros::Time::now() - init_time_).toSec();
        }

        void PlannerBase::ComputeTrajectoryPointFromVehicleState(const double /*planning_cycle_time*/,
                                                                 const PlanningTrajectoryPoint &vs)
        {
            x_init = vs.x;
            y_init = vs.y;
            v_init = vs.v;
            a_init = vs.a;
            theta_init = vs.theta;
            kappa_init = vs.kappa;
            init_relative_time = (ros::Time::now() - init_time_).toSec();
        }

        void PlannerBase::ComputeReinitStitchingTrajectory(const double planning_cycle_time,
                                                           const PlanningTrajectoryPoint &vs)
        {
            static constexpr double kEpsilon_v = 0.1;
            static constexpr double kEpsilon_a = 0.4;
            if (std::abs(vs.v) < kEpsilon_v && std::abs(vs.a) < kEpsilon_a)
            {
                ComputeTrajectoryPointFromVehicleState(planning_cycle_time, vs);
            }
            else
            {
                RearCenteredKinematicBicycleModel(planning_cycle_time, vs);
            }
        }

        std::pair<double, double> PlannerBase::ComputePositionProjection(const double x, const double y,
                                                                         const PlanningTrajectoryPoint &p)
        {
            Vec2d v(x - p.path_point().x, y - p.path_point().y);
            Vec2d n_dir(std::cos(p.path_point().theta), std::sin(p.path_point().theta));
            return {v.InnerProd(n_dir) + p.path_point().s, v.CrossProd(n_dir)};
        }

        void PlannerBase::ComputeStitchingTrajectory(
            const PlanningTrajectoryPoint &vs, const double current_timestamp_gap,
            const double planning_cycle_time, const size_t preserved_points_num,
            const bool replan_by_offset, const DiscretizedTrajectory prev_trajectory)
        {
            global_result.replan_required = true;
            std::vector<PlanningTrajectoryPoint> stitching_trajectory;

            const size_t prev_trajectory_size = prev_trajectory.NumOfPoints();
            if (prev_trajectory_size == 0)
            {
                auto now = std::chrono::system_clock::now();
                std::time_t now_time_t = std::chrono::system_clock::to_time_t(now);
                std::tm now_tm = *std::localtime(&now_time_t);
                std::cout << "Current system time: "
                          << std::put_time(&now_tm, "%Y-%m-%d %H:%M:%S")
                          << " Projected trajectory size is zero! Previous planning not exist or failed. Use "
                             "origin car status instead."
                          << std::endl;
                ComputeReinitStitchingTrajectory(planning_cycle_time, vs);
                return;
            }

            const double veh_rel_time = current_timestamp_gap;
            const size_t time_matched_index = prev_trajectory.QueryLowerBoundPoint(veh_rel_time);
            auto time_matched_point =
                prev_trajectory.TrajectoryPointAt(static_cast<uint32_t>(time_matched_index));
            const size_t position_matched_index =
                prev_trajectory.QueryNearestPointWithBuffer({vs.x, vs.y}, 1.0e-6);
            auto frenet_sd = ComputePositionProjection(
                vs.x, vs.y,
                prev_trajectory.TrajectoryPointAt(static_cast<uint32_t>(position_matched_index)));

            auto assign_stitch_window = [&]() {
                stitching_trajectory.clear();
                stitching_trajectory.assign(
                    prev_trajectory.begin() +
                        std::max(0, static_cast<int>(position_matched_index - preserved_points_num)),
                    std::min(prev_trajectory.end(),
                             prev_trajectory.begin() + static_cast<int>(position_matched_index) + 1 + s_gap));
                if (stitching_trajectory.size() > 20000)
                {
                    stitching_trajectory.erase(
                        stitching_trajectory.begin(),
                        stitching_trajectory.begin() + (stitching_trajectory.size() - 20000));
                }
            };

            auto reinit_from_stitch = [&]() {
                ComputeReinitStitchingTrajectory(planning_cycle_time, vs);
                if (v_init < stitching_trajectory.back().path_point().v && v_init > 0.2)
                {
                    v_init = std::min(stitching_trajectory.back().path_point().v, v_init + 0.2);
                }
            };

            if (replan_by_offset)
            {
                const auto lon_diff = time_matched_point.path_point().s - frenet_sd.first;
                const auto lat_diff = frenet_sd.second;
                plan_2ctrl_msg.latError_dis = -lat_diff;
                global_result.lateral_mpc_error = -lat_diff;
                global_result.longitudinal_error = lon_diff;

                double lat_diff_threshold = 100000.0;
                if (Config_.FLAGS_plan_mode == true)
                {
                    lat_diff_threshold = 10.0;
                }

                if (std::fabs(lat_diff) > lat_diff_threshold)
                {
                    std::cout << "the distance between matched point and actual position is too "
                                 "large. Replan is triggered. lat_diff = "
                              << -lat_diff << std::endl;
                    assign_stitch_window();
                    reinit_from_stitch();
                    return;
                }

                if (std::fabs(lon_diff) >= 100000.0)
                {
                    std::cout << "the distance between matched point and actual position is too "
                                 "large. Replan is triggered. lon_diff ="
                              << lon_diff << std::endl;
                    assign_stitch_window();
                    reinit_from_stitch();
                    return;
                }
            }
            else
            {
                std::cout << "replan according to certain amount of lat and lon offset is "
                             "disabled"
                          << std::endl;
            }

            // 正常拼接：沿上一周期轨迹取窗口作为本周期起点
            global_result.replan_required = false;
            assign_stitch_window();
            x_init = stitching_trajectory.back().path_point().get_x();
            y_init = stitching_trajectory.back().path_point().get_y();
            v_init = stitching_trajectory.back().path_point().v;
            a_init = stitching_trajectory.back().path_point().a;
            theta_init = stitching_trajectory.back().path_point().theta;
            kappa_init = stitching_trajectory.back().path_point().kappa;
            init_relative_time = stitching_trajectory.back().relative_time;

            const double dx = vs.x - x_init;
            const double dy = vs.y - y_init;
            std::cout << "position_matched_dis:" << std::sqrt(dx * dx + dy * dy) << std::endl;
        }

        double PlannerBase::normalizeYawToRadian(double yaw)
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
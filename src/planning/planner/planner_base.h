/*!
 * @file planner_base.h
 * @brief 规划器基类：车态 / 参考线 / 场景 / 拼接起点 / 结果回写
 *
 * 数据流（LaneFollow / Valet 共用）：
 *   Frame 输入 → UpdateReferenceLine / UpdateVehicleState / UpdateScenario
 *            → ComputeStitchingTrajectory（规划起点）
 *            → 子类 RunOnce 求解
 *            → UpdatePlannerResult 回写 Frame
 *
 * 控制输出由子类经 ctrl_pub（plan_info_ctrl）发布。
 *
 * @author HuPeiLin
 * @date 2025-08-04
 * @version 1.3
 * @copyright Copyright (C) 2025 The Zpollo Authors. All Rights Reserved.
 */

#pragma once

#include <memory>
#include <string>
#include <vector>

#include "../planning_base/common/frame.h"
#include "reference_line.h"
#include "lattice_planner.h"
#include "Obstacle.h"
#include "planner_result.h"
#include "global_path_struct.h"

#include "gpscom/Gpscom.h"
#include "cansensor/chassis_state.h"
#include "vehicle_plan/Plan_2_ctrl.h"
#include "vehicle_plan/DetourObs.h"

#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/Path.h>

namespace zpollo
{
    namespace planning
    {
        using GPS = gpscom::Gpscom;
        using Chassis = cansensor::chassis_state;

        /*!
         * @brief 规划器基类：共享输入更新、轨迹拼接与状态回写
         */
        class PlannerBase
        {
        public:
            PlannerBase();
            virtual ~PlannerBase() = default;

            // ---- 子类可覆写接口 ----
            virtual bool Init() { return true; }
            virtual void Stop(std::shared_ptr<Frame> frame) { (void)frame; }
            virtual bool RunOnce(std::shared_ptr<Frame> frame) = 0;
            /// 19 首次出现后的强制保持是否激活（默认无）
            virtual bool IsObstacleStop19HoldActive() const { return false; }
            virtual bool setAllObstacles(const double len = 0)
            {
                (void)len;
                return false;
            }

            // ---- 周期输入更新（编排层 / 子类调用）----
            void UpdateVehicleState(const GPS &gps, const Chassis &can);
            void UpdateReferenceLine(const std::shared_ptr<ReferenceLine> &ref_line);
            void UpdateScenario(const std::vector<int> &region_ids, const std::string &type);
            void UpdatePlannerResult(std::shared_ptr<Frame> &frame);

            // ---- 规划起点拼接 ----
            // 内部轨迹点用 PlanningTrajectoryPoint，与 ROS 的 common::TrajectoryPoint 区分
            void ComputeStitchingTrajectory(
                const PlanningTrajectoryPoint &vehicle_state, const double current_timestamp_gap,
                const double planning_cycle_time, const size_t preserved_points_num,
                const bool replan_by_offset, const DiscretizedTrajectory prev_trajectory);

            double normalizeYawToRadian(double yaw);

            // ---- 运行时依赖（障碍 / ST 图 / ROS）----
            std::shared_ptr<PathTimeGraph> ptr_path_time_graph_;
            std::unique_ptr<GetObstacle> gob_ = std::make_unique<GetObstacle>(false, "role_name");

        protected:
            // ---- 拼接内部步骤 ----
            void RearCenteredKinematicBicycleModel(const double predicted_time_horizon,
                                                   const PlanningTrajectoryPoint &cur_vehicle_state);
            void ComputeTrajectoryPointFromVehicleState(const double planning_cycle_time,
                                                        const PlanningTrajectoryPoint &vehicle_state);
            void ComputeReinitStitchingTrajectory(const double planning_cycle_time,
                                                 const PlanningTrajectoryPoint &vehicle_state);
            std::pair<double, double> ComputePositionProjection(const double x, const double y,
                                                                const PlanningTrajectoryPoint &p);

            // ========== 数据流：参考线 ==========
            std::vector<ReferencePoint> reference_points; ///< 当前参考线点列
            std::vector<double> accumulated_s;            ///< 参考线累计 s [m]
            int reference_direction = 0; ///< 1 前进 / 2 倒车
            ReferenceLine narrow_road_;  ///< 局部窄道参考线工具

            // ========== 数据流：车态 / 档位 ==========
            PlanningTrajectoryPoint vehicle_state;
            int gps_status = 0;
            int gear = 0;
            int current_gear = 0;
            int next_gear = 0;
            int gear_trigger = 0;

            // ========== 数据流：规划起点（拼接输出）==========
            double d0 = 0.0;               ///< 横向偏移 [m]
            double dd0 = 0.0;              ///< 横向速度 [m/s]
            double ddd0 = 0.0;             ///< 横向加速度 [m/s^2]
            double init_lon_state = 0.0;   ///< 纵向 s [m]
            double ds0 = 0.0;              ///< 纵向速度 [m/s]
            double dds0 = 0.0;             ///< 纵向加速度 [m/s^2]
            double init_relative_time = 0.0;
            double x_init = 0.0;
            double y_init = 0.0;
            double z_init = 0.0;
            double v_init = 0.0;
            double a_init = 0.0;
            double theta_init = 0.0;
            double kappa_init = 0.0;
            double dkappa_init = 0.0;
            int s_gap = 0; ///< 拼接向前多取点数（短轨迹累计，供上层判断「走不动」）
            ros::Time init_time_;

            // ========== 数据流：求解与轨迹 ==========
            LatticePlanner LP;
            DiscretizedTrajectory best_path;
            bool FLAGS_lateral_optimization = true; ///< Lattice 横向 QP
            int use_what_planner = 2;               ///< 2=lattice，100=抑制规划（见 lane_follow_constants）

            // ========== 数据流：场景决策状态 ==========
            std::string scenario_type_ = "UNKNOWN"; ///< UpdateScenario 入参：DRIVING / PARKING / UNKNOWN
            bool set_reference = false;
            bool ego_is_running = false;
            double default_cruise_speed = 0.0;
            double default_reverse_cruise_speed = 0.0;
            double obs_speed_ = 0.0;  // 障碍物速度（无挡路障碍时为 0，由 UpdateObstacleStopInfo 维护）
            int obs_type_ = -100;     // 障碍物类型（无挡路障碍时为 -100，与 PathTimeGraph 哨兵一致）
            int detour_count = 0;
            int recover_count = 0;
            std::vector<std::vector<Vec2d>> detour_obs_vec_;
            ros::Time obs_park_time_;
            ros::Time detour_park_time_;
            std::vector<ReferencePoint> stop_ref_points;
            ReferenceLine stop_ref_line;
            double last_obs_stop_s = 1000000.0;
            double last_obs_speed = 0.0;
            double last_cruise_speed = 0.0;
            std::shared_ptr<ReferenceLine> bound_reference_line_; ///< 最近一次实际绑定的参考线(切段检测)


            // ========== 数据流：输出 ==========
            vehicle_plan::Plan_2_ctrl plan_2ctrl_msg;
            PlannerResult local_result; ///< 回写 Frame 用的结果副本
            nav_msgs::Path traj_points_;

            // ========== ROS I/O ==========
            ros::NodeHandle n;
            ros::Publisher ctrl_pub;            ///< plan_info_ctrl
            ros::Publisher waypoints_vis_pub_;  ///< 轨迹可视化
            ros::Publisher detour_obs_pub_;     ///< 绕障轮廓
        };

    } // namespace planning
} // namespace zpollo

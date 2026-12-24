/*!
 * @file parking_path_generator.h
 * @brief 泊车路径生成器
 * @author HuPeiLin
 * @date 2025-07-30
 * @version 1.0
 * @copyright Copyright (C) 2025 The Zpollo Authors. All Rights Reserved.
 */

#pragma once

#include <ros/ros.h>
#include <ros/time.h>
#include <fstream>
#include <iostream>
#include <sys/stat.h>
#include <iomanip>
#include "../planning_base/common/routing_info.h"
#include "Obstacle/obs_math.h"
#include "Obstacle/Obstacle.h"
#include "Obstacle/path_detection.h"
#include "Hybrid_a_star/hybrid_a_star.h"
#include "../planning_base/common/frame.h"
#include "common/ParkingPlan.h"
#include "common/VehiclePose.h"
#include "common/TrajectoryPoint.h"
#include "hybrid_a_star_planner.h"
#include "routing_fault.h"

namespace zpollo
{
    namespace planning
    {
        using common::ParkingPlan;
        using common::VehiclePose;

        class ParkingPathGenerator
        {
        public:
            /**
             * @brief 构造函数：必须传入 PathDetection 所需参数
             */
            //    ParkingPathGenerator(double vehicle_width, double rear_to_back, double rear_to_front, double min_speed, double max_speed);

            // Math::GeometricMethod math_;
            //  生成泊车路径段（返回多个方向变化的段）
            ParkingPathGenerator();
            ~ParkingPathGenerator() = default;
            std::vector<RoutingSegment> GenerateParkingSegments(
                const ParkingPlan &parking_plan,
                const std::vector<std::vector<Vec2d>> &areas,
                const gpscom::Gpscom &gps);
            int get_op_planning_status_()
            {
                return planning_status_;
            }

            void set_is_turn(bool is_turn){
                is_turn_ = is_turn;
            }

        private:
            double vehicle_length_ = 0.0;
            double vehicle_width_ = 0.0;
            double rear_to_back_ = 0.0;
            double rear_to_front_ = 0.0;
            bool isCenterInParkingArea(const std::vector<Vec2d> &outline, const std::vector<double> &XYbounds);
            bool isPointInPolygon(const VehiclePose &point, const std::vector<Vec2d> &polygon);
            bool isPointInDrivableArea(const VehiclePose &point,
                                       const std::vector<std::vector<Vec2d>> &boundaries);

            double cal_min_x(const std::vector<std::vector<Vec2d>> &polygons);
            double cal_max_x(const std::vector<std::vector<Vec2d>> &polygons);
            double cal_min_y(const std::vector<std::vector<Vec2d>> &polygons);
            double cal_max_y(const std::vector<std::vector<Vec2d>> &polygons);

            double Mod2Pi(const double &x);
            void SetPathPointFromTrajectory(const common::TrajectoryPoint &traj_pt, PathPoint &path_pt);
            std::vector<common::TrajectoryPoint> ConvertToCommonTrajectory(const DiscretizedTrajectory &discretized_traj);
            std::vector<RoutingSegment> ConvertToRoutingSegments(const std::vector<common::TrajectoryPoint> &trajectory_points, const double forward_speed_limit, const double backward_speed_limit);
            std::vector<common::TrajectoryPoint> ConvertToCommonTrajectory(
                const VectorVec4d &path, double origin_x, double origin_y);
            std::vector<common::TrajectoryPoint> ConvertToCommonTrajectory_Adjust(
                const VectorVec4d &path, double origin_x, double origin_y, std::vector<common::VehiclePose> &straight_line);
            // int get_op_planning_status_()
            // {
            //     return planning_status_;
            // }
            common::TrajectoryPoint trajectory_points;
            common::Planning2Decision des_status_info;

            ros::Time timestamp_;
            std::vector<PathPoint> path_points_;
            std::vector<RoutingSegment> routing_segments_;
            PathDetection path_detection_;
            // HybridAStar hybrid_astar_;
            // std::shared_ptr<HybridAStarPlanner> hybrid_astar_simple_;
            // HybridAStarPlanner hybrid_astar_simple_(16.0, 1, 1.5, 8, 4.725, 1.0, 1.0, 5.0, 45.0);

            Param_Configs Config_; // 参数

            int planning_status_ = 0; // 故障状态

            std::vector<double> XYbounds_;
            double Grid_x_start = 0;
            double Grid_y_start = 0;
            double Grid_x_end = 0;
            double Grid_y_end = 0;

            int parking_type_; // 0: 泊入 1: 泊出
            bool is_turn_;
        };

    } // namespace planning
} // namespace zpollo
extern std::vector<Obstacle> all_obs_;

/*!
 * @file parking_path_generator.cpp
 * @brief 泊车路径生成器
 * @author HuPeiLin
 * @date 2025-07-30
 * @version 1.0
 * @copyright Copyright (C) 2025 The Zpollo Authors. All Rights Reserved.
 */

#include <ros/ros.h>
#include "common/VehiclePose.h"
#include "parking_path_generator.h"
#include "Obstacle/obs_math.h"
#include "tf/transform_datatypes.h"
#include <nav_msgs/Path.h>

// extern std::vector<Obstacle> all_obs_;

namespace zpollo
{
    namespace planning
    {

        using common::ParkingPlan;
        using common::TrajectoryPoint;
        using common::VehiclePose;

        ParkingPathGenerator::ParkingPathGenerator()
            : path_detection_(std::vector<common::TrajectoryPoint>(), 0.0, 0.0, 0.0, 0.0, 0.0)
        {
            // hybrid_astar_simple_ = std::make_shared<HybridAStarPlanner>(
            //     16, 1, 1.5, 8, 4.725,
            //     1.0, 1.0, 5.0, 45.0);

        }

        // ParkingPathGenerator::ParkingPathGenerator()
        // {}

        bool ParkingPathGenerator::isCenterInParkingArea(const std::vector<Vec2d> &outline,
                                                         const std::vector<double> &XYbounds)
        {
            if (XYbounds.empty())
                return false;

            std::vector<double> xy_bounds_;
            xy_bounds_.clear();
            xy_bounds_ = XYbounds;
            double sum_x = 0.0, sum_y = 0.0;
            for (const auto &p : outline)
            {
                sum_x += p.x();
                sum_y += p.y();
            }

            const double center_x = sum_x / outline.size();
            const double center_y = sum_y / outline.size();

            return (center_x >= xy_bounds_[0] && center_x <= xy_bounds_[1] &&
                    center_y >= xy_bounds_[2] && center_y <= xy_bounds_[3]);
        }

        bool ParkingPathGenerator::isPointInPolygon(const VehiclePose &point, const std::vector<Vec2d> &polygon)
        {
            if (polygon.size() < 3)
                return false;

            bool inside = false;
            for (size_t i = 0, j = polygon.size() - 1; i < polygon.size(); j = i++)
            {
                const Vec2d &p1 = polygon[j];
                const Vec2d &p2 = polygon[i];

                // 检查点是否在多边形顶点上
                if (point.position_x == p1.x() && point.position_y == p1.y())
                    return true;

                // 检查水平射线与边的交点
                bool y_in_range = (p1.y() > point.position_y) != (p2.y() > point.position_y);
                if (y_in_range)
                {
                    // 计算交点X坐标
                    double intersect_x = (p2.x() - p1.x()) * (point.position_y - p1.y()) / (p2.y() - p1.y()) + p1.x();

                    // 如果点在交点的左侧
                    if (point.position_x < intersect_x)
                    {
                        inside = !inside;
                    }
                }
            }
            return inside;
        }

        // 检查点是否在可行驶区域内
        bool ParkingPathGenerator::isPointInDrivableArea(const VehiclePose &point,
                                                         const std::vector<std::vector<Vec2d>> &boundaries)
        {
            std::cout << "boundaries.size(): " << boundaries.size() << std::endl;
            if (boundaries.empty())
                return false;

            // 必须在外部边界内
            if (!isPointInPolygon(point, boundaries[0]))
            {
                std::cout << "isPointInPolygon()------------" << std::endl;

                return false;
            }

            // 不能在内部障碍物内
            for (size_t i = 1; i < boundaries.size(); i++)
            {
                if (isPointInPolygon(point, boundaries[i]))
                {
                    return false;
                }
            }

            return true;
        }

        // 添加边界计算工具函数
        double ParkingPathGenerator::cal_min_x(const std::vector<std::vector<Vec2d>> &polygons)
        {
            double min_x = std::numeric_limits<double>::max();
            for (const auto &poly : polygons)
            {
                for (const auto &point : poly)
                {
                    if (point.x() < min_x)
                        min_x = point.x();
                }
            }
            return min_x;
        }

        double ParkingPathGenerator::cal_max_x(const std::vector<std::vector<Vec2d>> &polygons)
        {
            double max_x = std::numeric_limits<double>::min();
            for (const auto &poly : polygons)
            {
                for (const auto &point : poly)
                {
                    if (point.x() > max_x)
                        max_x = point.x();
                }
            }
            return max_x;
        }

        double ParkingPathGenerator::cal_min_y(const std::vector<std::vector<Vec2d>> &polygons)
        {
            double min_y = std::numeric_limits<double>::max();
            for (const auto &poly : polygons)
            {
                for (const auto &point : poly)
                {
                    if (point.y() < min_y)
                        min_y = point.y();
                }
            }
            return min_y;
        }

        double ParkingPathGenerator::cal_max_y(const std::vector<std::vector<Vec2d>> &polygons)
        {
            double max_y = std::numeric_limits<double>::min();
            for (const auto &poly : polygons)
            {
                for (const auto &point : poly)
                {
                    if (point.y() > max_y)
                        max_y = point.y();
                }
            }
            return max_y;
        }

        double ParkingPathGenerator::Mod2Pi(const double &x)
        {
            double v = fmod(x, 2 * M_PI);

            if (v < -M_PI)
            {
                v += 2.0 * M_PI;
            }
            else if (v > M_PI)
            {
                v -= 2.0 * M_PI;
            }

            return v;
        }

        /**
         * @brief 将 PlanningTrajectoryPoint 路径转换为 RoutingSegment 列表
         * @param trajectory_points 输入路径点（来自 Hybrid A*）
         * @return std::vector<RoutingSegment>
         */

        /**
         * @brief 将 common::TrajectoryPoint 转换为 PathPoint
         */
        void ParkingPathGenerator::SetPathPointFromTrajectory(
            const common::TrajectoryPoint &traj_pt,
            PathPoint &path_pt)
        {
            path_pt.set_x(traj_pt.x);
            path_pt.set_y(traj_pt.y);
            path_pt.set_z(traj_pt.z);
            path_pt.set_s(traj_pt.s);
            path_pt.set_theta(traj_pt.yaw);
            path_pt.set_kappa(traj_pt.kappa);
            path_pt.set_dkappa(traj_pt.dkappa);
            path_pt.set_v(traj_pt.speed);
            path_pt.set_a(traj_pt.a);
        }
        std::vector<RoutingSegment> ParkingPathGenerator::ConvertToRoutingSegments(
            const std::vector<common::TrajectoryPoint> &trajectory_points, const double forward_speed_limit, const double backward_speed_limit)
        {
            std::vector<RoutingSegment> segments;
            if (trajectory_points.empty())
            {
                return segments;
            }

            //  const double speed_limit = 1.39; // 5 km/h in m/s

            RoutingSegment current_segment;
            current_segment.type = "PARKING";
            //  current_segment.road_speed_limit = speed_limit;
            current_segment.path.clear();

            // 起始方向
            int current_dir = trajectory_points[0].direction;
            current_segment.direction = (current_dir > 0) ? 1 : 2;

            if (current_dir > 0)
            {
                current_segment.road_speed_limit = forward_speed_limit;
            }
            else
            {
                current_segment.road_speed_limit = backward_speed_limit;
            }
            // 添加第一个点
            PathPoint start_point;
            SetPathPointFromTrajectory(trajectory_points[0], start_point);
            current_segment.start_point = start_point;
            current_segment.path.push_back(start_point);

            // 遍历剩余点，检测方向变化
            for (size_t i = 1; i < trajectory_points.size(); ++i)
            {
                const auto &traj_pt = trajectory_points[i];
                int point_dir = traj_pt.direction;
                int point_dir_str = (point_dir > 0) ? 1 : 2;

                bool direction_changed =
                    (current_dir > 0 && point_dir < 0) ||
                    (current_dir < 0 && point_dir > 0);

                // 获取当前点
                PathPoint path_point;
                SetPathPointFromTrajectory(traj_pt, path_point);

                if (direction_changed)
                {
                    // 结束当前段
                    current_segment.end_point = current_segment.path.back();
                    segments.push_back(current_segment);

                    // 开始新段
                    current_segment = zpollo::planning::RoutingSegment();
                    current_segment.type = "PARKING";
                    current_segment.direction = point_dir_str;
                    if (point_dir > 0)
                    {
                        current_segment.road_speed_limit = forward_speed_limit;
                    }
                    else
                    {
                        current_segment.road_speed_limit = backward_speed_limit;
                    }
                    current_segment.path.clear();

                    current_dir = point_dir;

                    // 计算当前段起点
                    current_segment.start_point = path_point;
                }

                // 添加当前点到当前段
                // PathPoint path_point;
                // SetPathPointFromTrajectory(traj_pt, path_point);
                current_segment.path.push_back(path_point);
            }

            // 处理最后一段
            if (!current_segment.path.empty())
            {
                current_segment.start_point = current_segment.path.front();
                current_segment.end_point = current_segment.path.back();
                segments.push_back(current_segment);
            }

            return segments;
        }

        std::vector<common::TrajectoryPoint> ParkingPathGenerator::ConvertToCommonTrajectory(
            const DiscretizedTrajectory &discretized_traj)
        {
            std::vector<common::TrajectoryPoint> common_traj;
            common_traj.reserve(discretized_traj.size());

            std::string log_dir = "logs/plan/";
            std::string log_path = log_dir + "global_plan.log";
            std::fstream g_log;
            g_log.open(log_path, std::ios::out | std::ios::app);
            if (!g_log.is_open())
            {
                std::cerr << "无法打开日志文件: " << log_path << std::endl;
                return common_traj;
            }

            for (const auto &pt : discretized_traj)
            {
                common::TrajectoryPoint common_pt;

                // --- 世界坐标系 ---
                common_pt.x = pt.x;       // float64 x
                common_pt.y = pt.y;       // float64 y
                common_pt.z = 0.0;        // float64 z（默认为 0）
                common_pt.yaw = pt.theta; // float64 yaw（theta 即航向）

                // --- 路径几何 ---
                common_pt.kappa = pt.kappa; // float64 kappa（曲率）
                common_pt.dkappa = 0.0;     // float64 dkappa（若无数据可设 0）
                common_pt.ddkappa = 0.0;    // float64 ddkappa
                common_pt.s = 0.0;          // float64 s（可后续根据 accumulated_s 填充）

                // --- 导数 ---
                // x_derivative, y_derivative 可根据 yaw 计算（可选）
                double speed = pt.v;
                common_pt.x_derivative = speed * cos(pt.theta);
                common_pt.y_derivative = speed * sin(pt.theta);

                // --- 运动学状态 ---
                common_pt.speed = speed;       // float64 speed
                common_pt.a = pt.a;            // float64 a（加速度）
                common_pt.relative_time = 0.0; // float64 relative_time
                common_pt.da = 0.0;            // float64 da（加加速度，若无数据为 0）

                // --- 转向与横向 ---
                common_pt.angle = 0.0; // float64 angle（转向角，若无数据为 0）
                common_pt.d = 0.0;     // float64 d（横向偏移，若无数据为 0）

                // --- 类型与方向 ---
                common_pt.type = 0;                          // int32 type（默认 0）
                common_pt.direction = (speed >= 0) ? 1 : -1; // int32 direction（1: 前进, -1: 后退）

                double discrete_steer = -57.3 * std::atan(Config_.wheel_base * pt.kappa);

                common_traj.push_back(common_pt);
                g_log << std::fixed << std::setprecision(8) << "x:" << common_pt.x << "，y:" << common_pt.y << "，航向:" << common_pt.yaw * 57.3 << "，速度：" << common_pt.speed << "，转角：" << discrete_steer << "，档位：" << common_pt.direction << std::endl;
            }
            g_log.close();
            return common_traj;
        }

        std::vector<RoutingSegment> ParkingPathGenerator::GenerateParkingSegments(
            const ParkingPlan &parking_plan,
            const std::vector<std::vector<Vec2d>> &areas,
            const gpscom::Gpscom &gps)
        {
            double vehicle_length_ = Config_.FLAGS_vehicle_length;
            double vehicle_width_ = Config_.FLAGS_vehicle_width;
            double rear_to_back_ = Config_.back_edge_to_center;
            double rear_to_front_ = Config_.front_edge_to_center;
            double min_speed = 5.0 / 3.6;
            double max_speed = 10.0 / 3.6;
            std::cout << "vehicle_length_ = " << vehicle_length_ << std::endl;
            std::cout << "vehicle_width_ = " << vehicle_width_ << std::endl;
            std::cout << "rear_to_back_ = " << rear_to_back_ << std::endl;
            std::cout << "rear_to_front_ = " << rear_to_front_ << std::endl;
            std::vector<RoutingSegment> routing_segments;
            std::vector<Obstacle> obstacles = all_obs_;
            int type;
            type = parking_plan.type;
            std::cout << "target_type_ = " << type << std::endl;
            parking_type_ = type;
            double backward_vel_limit = parking_plan.backward_limit_vel / 3.6;
            double forward_vel_limit = parking_plan.forward_limit_vel / 3.6;
            std::vector<std::vector<Vec2d>> trucks_current_corner;
            std::vector<std::vector<Vec2d>> trucks_end_corner;

            std::vector<std::vector<Vec2d>> obstacles_list; // 所有障碍物的顶点
            VehiclePose current_pose;
            VehiclePose start_pose;
            VehiclePose end_pose;
            planning_status_ = RoutingFault::NORMAL;
            start_pose.position_x = gps.e;
            start_pose.position_y = gps.n;
            start_pose.heading = gps.Heading;

            end_pose = parking_plan.target_pose;
            // //针对泊入场景调整终点
            // if (type == 1)
            // {
            //     end_pose.position_x = end_pose.position_x + 2.0*cos(end_pose.heading* M_PI / 180.0);
            //     end_pose.position_y = end_pose.position_y + 2.0*sin(end_pose.heading* M_PI / 180.0);
            // }

            current_pose.position_x = gps.e;
            current_pose.position_y = gps.n;
            current_pose.heading = Mod2Pi(gps.Heading * M_PI / 180.0);
            double sx = start_pose.position_x;
            double sy = start_pose.position_y;
            double sphi = Mod2Pi(start_pose.heading * M_PI / 180.0);
            double ex = end_pose.position_x;
            double ey = end_pose.position_y;
            double ephi = Mod2Pi(end_pose.heading * M_PI / 180.0);

            PPose cur_ppose(current_pose.position_x, current_pose.position_y, current_pose.heading * M_PI / 180.0);
            PPose start_ppose(sx, sy, sphi);

            std::cout << "start_pose.position_x: " << start_pose.position_x << std::endl;
            std::cout << "start_pose.position_y: " << start_pose.position_y << std::endl;
            std::cout << "start_pose.heading: " << start_pose.heading << std::endl;
            std::cout << "end_pose.position_x: " << end_pose.position_x << std::endl;
            std::cout << "end_pose.position_y: " << end_pose.position_y << std::endl;
            std::cout << "end_pose.heading: " << end_pose.heading << std::endl;
            std::cout << "backward_vel_limit: " << backward_vel_limit << std::endl;
            std::cout << "forward_vel_limit: " << forward_vel_limit << std::endl;

            std::cout << "----------------------parking  obstacles size :" << obstacles.size() << std::endl;

            time_t curtime;
            time(&curtime);
            tm *nowtime = localtime(&curtime);
            // 检查并创建日志目录
            std::string log_dir = "logs/plan/";
            struct stat info;
            if (stat(log_dir.c_str(), &info) != 0 || !(info.st_mode & S_IFDIR))
            {
                std::cerr << "日志目录不存在，尝试创建..." << std::endl;
                if (mkdir(log_dir.c_str(), 0777) != 0)
                {
                    std::cerr << "无法创建日志目录: " << log_dir << std::endl;
                }
            }
            // 打开日志文件
            std::string log_path = log_dir + "global_plan.log";
            std::fstream g_log;
            g_log.open(log_path, std::ios::out | std::ios::app);
            g_log << 1900 + nowtime->tm_year << "-" << 1 + nowtime->tm_mon << "-" << nowtime->tm_mday << "-" << nowtime->tm_hour << ":" << nowtime->tm_min << ":" << nowtime->tm_sec << std::endl;

            g_log << "-->泊车区域:" << parking_plan.region_id << std::endl;
            g_log << "-->泊车类型:" << parking_plan.type << std::endl;
            g_log << "规划起点：" << std::fixed << std::setprecision(8) << sx << "," << sy << "," << start_pose.heading << std::endl;
            g_log << "规划终点：" << std::fixed << std::setprecision(8) << ex << "," << ey << "," << end_pose.heading << std::endl;
            g_log.close();

            for (const auto &obs : obstacles)
            {
                if (!obs.start_polygon_points.empty() && !obs.is_moving)
                {
                    std::vector<Vec2d> corner = obs.start_polygon_points;
                    corner.emplace_back(obs.polygon_points[0]);
                    // 增加对角线
                   double add_idx = static_cast<int>(corner.size() / 2);
                   corner.emplace_back(corner[add_idx]);

                    trucks_current_corner.emplace_back(corner);
                    std::cout << "moveable0: " << obs.is_moving << std::endl;
                    std::fstream g_log;
                    g_log.open(log_path, std::ios::out | std::ios::app);
                    g_log << "车辆：" << obs.obstacle_id << "，静止中，当前位置：" << std::fixed << std::setprecision(8) << obs.obstacle_pose_x << "," << obs.obstacle_pose_y << "," << obs.obstacle_theta << std::endl;
                    g_log.close();
                }

                if (!obs.end_polygon_points.empty() && obs.is_moving)
                {
                    std::vector<Vec2d> end_corner = obs.end_polygon_points;
                    end_corner.emplace_back(obs.end_polygon_points[0]);
                    trucks_end_corner.emplace_back(end_corner);
                    std::cout << "moveable1: " << obs.is_moving << std::endl;
                    std::fstream g_log;
                    g_log.open(log_path, std::ios::out | std::ios::app);
                    g_log << "车辆：" << obs.obstacle_id << "，移动中，终点位置：" << std::fixed << std::setprecision(8) << obs.obstacle_pose_x << "," << obs.obstacle_pose_y << "," << obs.obstacle_theta << std::endl;
                    g_log.close();
                }
            }

            if (Math::GeometricMethod::distanceBetweenPoints(cur_ppose, start_ppose) > 0.2)
            {
                std::cout << "自车位置发生移动，规划起始点与当前点距离超过20cm" << std::endl;
                // 发布错误
                planning_status_ = RoutingFault::POSITION_MOVED; // 位置偏移错误码
                return {};                                       // 返回空路径
            }
            else
            {
                if (!areas.empty())
                {
                    // 检查起点和终点是否在边界内
                    bool start_in_area = isPointInDrivableArea(start_pose, areas);
                    bool end_in_area = isPointInDrivableArea(end_pose, areas);

                    // 暂时取消判断
                    start_in_area = true;
                    end_in_area = true;

                    std::cout << "start_in_area: " << start_in_area << std::endl;
                    std::cout << "end_in_area: " << end_in_area << std::endl;

                    // 计算区域边界
                    double Grid_x_start = cal_min_x(areas);
                    double Grid_x_end = cal_max_x(areas);
                    double Grid_y_start = cal_min_y(areas);
                    double Grid_y_end = cal_max_y(areas);

                    std::cout << "Grid_x_start: " << Grid_x_start << std::endl;
                    std::cout << "Grid_x_end: " << Grid_x_end << std::endl;
                    std::cout << "Grid_y_start: " << Grid_y_start << std::endl;
                    std::cout << "Grid_y_end: " << Grid_y_end << std::endl;

                    // 设置规划边界
                    std::vector<double> XYbounds_;
                    XYbounds_.push_back(sx - 200.0);
                    XYbounds_.push_back(sx + 200.0);
                    XYbounds_.push_back(sy - 200.0);
                    XYbounds_.push_back(sy + 200.0);

                    for (const auto &bound : areas)
                    {
                        obstacles_list.push_back(bound);
                    }
                    std::cout << "obstacles_list size: " << obstacles_list.size() << std::endl;
                    std::cout << "trucks_current_corner size: " << trucks_current_corner.size() << std::endl;
                    std::cout << "trucks_end_corner size: " << trucks_end_corner.size() << std::endl;
                    if (!start_in_area || !end_in_area)
                    {
                        std::cerr << "路径规划中止: ";
                        if (!start_in_area)
                        {
                            std::cerr << "起点 (" << std::fixed << std::setprecision(8) << start_pose.position_x << ", " << start_pose.position_y << ") 不在可行驶区域内. ";
                            planning_status_ = RoutingFault::START_POINT_OUTSIDE_BOUNDARY;
                            g_log.open(log_path, std::ios::out | std::ios::app);
                            g_log << "warning:当前起点不在可行驶区域内" << std::endl;
                            g_log.close();
                        }
                        if (!end_in_area)
                        {
                            std::cerr << "终点 (" << end_pose.position_x << ", " << end_pose.position_y << ") 不在可行驶区域内.";
                            planning_status_ = RoutingFault::END_POINT_OUTSIDE_BOUNDARY;
                            std::fstream g_log;
                            g_log.open(log_path, std::ios::out | std::ios::app);
                            g_log << "目标点不在可行驶区域内" << std::endl;
                            g_log.close();
                        }

                        std::cerr << std::endl;
                        return {};
                    }
                    else
                    {
                        // 1. 生成自车轮廓
                        std::vector<Vec2d> ego_outline = Math::GeometricMethod::calVehicleBox(cur_ppose, rear_to_back_, rear_to_front_, vehicle_width_);

                        if (!trucks_current_corner.empty())
                        {
                            // 处理当前轮廓
                            for (const auto &outline : trucks_current_corner)
                            {
                                bool curisinarea = isCenterInParkingArea(outline, XYbounds_);
                                std::cout << "curisinarea: " << curisinarea << std::endl;
                                // 检查是否在区域内（部分重叠即视为在区域内）
                                if (curisinarea)
                                {
                                    // obstacles_list.emplace_back(outline);
                                }
                            }
                        }

                        if (!trucks_end_corner.empty())
                        {
                            for (const auto &outline : trucks_end_corner)
                            {
                                bool endisinarea = isCenterInParkingArea(outline, XYbounds_);
                                std::cout << "endisinarea: " << endisinarea << std::endl;
                                if (endisinarea)
                                {
                                    if (Math::GeometricMethod::checkBoxCollision(ego_outline, outline))
                                    {
                                        //     std::cout << "车辆与目标车辆重合，不进行规划" << std::endl;
                                        //  //   planning_status_ = 5;
                                        //     return {};
                                    }
                                    else
                                    {
                                        // obstacles_list.push_back(outline);
                                    }
                                }
                            }
                        }

                        std::cout << "obstacles_list.size(): " << obstacles_list.size() << std::endl;

                        // results是原始路径，discretized_trajectory是优化路径
                        // HybridAStartResult result;
                        // DiscretizedTrajectory discretized_trajectory;

                        // //    type= 0;
                        // planning_status_ = hybrid_astar_.Plan(type, sx, sy, sphi, ex, ey, ephi, XYbounds_, obstacles_list, &result, &discretized_trajectory);

                        // auto hybrid_astar_simple_ = std::make_shared<HybridAStarPlanner>(
                        //     16, 1, 1.5, 8, 4.725,
                        //     1.0, 1.0, 5.0, 45.0);
                        double reversing_penalty = 1.0;
                        double shot_distance = 45.0;
                        if(parking_plan.region_id == 3 || parking_plan.region_id == 1){
                            shot_distance = 100.0;
                            reversing_penalty = 2.0;
                        }
                        // reversing_penalty = 1.0;
                        // HybridAStarPlanner hybrid_astar_simple_(
                        //     Config_.max_steer_angle * 57.3, 1, 1.6, 8, Config_.wheel_base,
                        //     1.0, reversing_penalty, 1.0, 5.0);
                        HybridAStarPlanner hybrid_astar_simple_(
                            Config_.max_steer_angle * 57.3, 1, 2.5, 8, Config_.wheel_base,
                            1.0, reversing_penalty, 1.0, shot_distance);
                            VectorVec4d a_star_path;
                        if(is_turn_){
                            type = 3;
                        }
                        // 装卸区(region 1/2)允许车轮廓越过挡墙线：本次搜索地图在目标车位处开口。
                        // region 3(停车区)不允许。若 3 也是越墙卸载区，把条件加上 3 即可。
                        planning_status_ = hybrid_astar_simple_.plan(
                            type, XYbounds_, start_pose, end_pose, obstacles_list, a_star_path,
                            parking_plan.region_id == 1 || parking_plan.region_id == 2);

                        if (planning_status_ == RoutingFault::PROCESS_ERROR)
                        {
                            std::fstream g_log;
                            g_log.open(log_path, std::ios::out | std::ios::app);
                            g_log << "warning:规划流程错误" << std::endl;
                            g_log.close();
                        }
                        if (planning_status_ == RoutingFault::START_POINT_OUTSIDE_BOUNDARY)
                        {
                            std::fstream g_log;
                            g_log.open(log_path, std::ios::out | std::ios::app);
                            g_log << "warning:当前起点靠近边界" << std::endl;
                            g_log.close();
                        }
                        if (planning_status_ == RoutingFault::END_POINT_OUTSIDE_BOUNDARY)
                        {
                            std::fstream g_log;
                            g_log.open(log_path, std::ios::out | std::ios::app);
                            g_log << "目标点靠近边界" << std::endl;
                            g_log.close();
                        }

                        // if (!discretized_trajectory.empty())
                        if (!a_star_path.empty())
                        {
                            // DiscretizedTrajectory optimized_trajectory = hybrid_astar_.HybridAStartResult_to_TrajectoryPoint(&result, &discretized_trajectory, true);
                            // std::vector<common::TrajectoryPoint> trajectory_points = ConvertToCommonTrajectory(optimized_trajectory);
                            std::vector<common::TrajectoryPoint> trajectory_points = ConvertToCommonTrajectory(a_star_path, XYbounds_[0], XYbounds_[2]);
                            std::vector<common::VehiclePose> straight_line;
                            std::vector<common::TrajectoryPoint> trajectory_points_2 = ConvertToCommonTrajectory_Adjust(a_star_path, XYbounds_[0], XYbounds_[2], straight_line);
                            // 检测直线是否碰撞（使用A*内部检测方法）也可使用Math::GeometricMethod::checkBoxCollision方法，需特殊处理一下。
                            bool is_collision = false;
                            for (const auto &line : straight_line)
                            {
                                if (hybrid_astar_simple_.kinodynamic_astar_searcher_ptr_->CheckCollision(line.position_x, line.position_y, line.heading))
                                {
                                    is_collision = true;
                                    break;
                                }
                            }
                            if (!is_collision)
                            {
                                trajectory_points = trajectory_points_2;
                            }
                            std::string log_dir = "logs/plan/";
                            std::string log_path = log_dir + "global_plan.log";
                            std::fstream g_log;
                            g_log.open(log_path, std::ios::out | std::ios::app);
                            if (!g_log.is_open())
                            {
                                std::cerr << "无法打开日志文件: " << log_path << std::endl;
                            }
                            else
                            {
                                g_log << "最终路径： " << is_collision << ", (1:原路径， 0:加长路径)" << std::endl;
                            }
                            g_log.close();
                            std::cout << "vehicle_width: " << vehicle_width_ << std::endl;
                            std::cout << "rear_to_back: " << rear_to_back_ << std::endl;
                            std::cout << "rear_to_front: " << rear_to_front_ << std::endl;
                            std::cout << "min_speed: " << min_speed << std::endl;
                            std::cout << "max_speed: " << max_speed << std::endl;
                            std::cout << "trajectory_points.size(): " << trajectory_points.size() << std::endl;
                            PathDetection path_detection(
                                trajectory_points,
                                vehicle_width_,
                                rear_to_back_,
                                rear_to_front_,
                                min_speed,
                                max_speed);
                            path_detection_ = path_detection;
                            // 检查路径冲突
                            if (path_detection_.checkPathConflict(obstacles, 0) && !(is_turn_))
                            {
                                // 冲突处理：重新规划或发出警告
                                // ROS_ERROR("Path conflict with obstacle! Taking evasive action.");
                                std::cout << "other Paths conflict detected and cannot avoid" << std::endl;
                                std::fstream g_log;
                                g_log.open(log_path, std::ios::out | std::ios::app);
                                g_log << "-->路径冲突，规划中止" << std::endl;
                                planning_status_ = RoutingFault::PATH_CONFLICT;

                                g_log.close();

                                // std::fstream g_log;
                                // g_log.open("../work/Mining_truck_ws/logs/global_plan/global_plan.log",std::ios::out | std::ios::app);
                                // g_log.seekg(0,g_log.end);
                                // g_log<<"path_truck3："<< std::fixed << setprecision(8)<<  path3.unreached_trajectory.back().x << ","<< path3.unreached_trajectory.back().y << ","<< path3.unreached_trajectory.back().yaw*57.3 << std::endl;
                                // g_log<<"path_truck1.size："<< std::fixed << setprecision(8)<<  other_vehicle1.path.size() << std::endl;
                                return {};
                            }
                            else
                            {
                                std::cout << "No path conflict." << std::endl;
                                // 没有冲突，释放内存
                                // for (const Obstacle* obs : obstacles_ptrs) {
                                //     delete obs;
                                // }
                                routing_segments = ConvertToRoutingSegments(trajectory_points, forward_vel_limit, backward_vel_limit);

                                if (!routing_segments.empty())
                                {
                                    return routing_segments;
                                }
                            }
                        }

                        return {};
                    }
                }
            }
        }

        std::vector<common::TrajectoryPoint> ParkingPathGenerator::ConvertToCommonTrajectory(
            const VectorVec4d &path, double origin_x, double origin_y)
        {
            nav_msgs::Path nav_path;
            std::vector<common::TrajectoryPoint> common_traj;
            geometry_msgs::PoseStamped pose_stamped;
            common_traj.reserve(path.size());

            std::string log_dir = "logs/plan/";
            std::string log_path = log_dir + "global_plan.log";
            std::fstream g_log;
            g_log.open(log_path, std::ios::out | std::ios::app);
            if (!g_log.is_open())
            {
                std::cerr << "无法打开日志文件: " << log_path << std::endl;
                return common_traj;
            }

            for (const auto &pose : path)
            {
                pose_stamped.header.frame_id = "map";
                pose_stamped.pose.position.x = pose.x() + origin_x;
                pose_stamped.pose.position.y = pose.y() + origin_y;
                // cout<< pose_stamped.pose.position.x << "," <<  pose_stamped.pose.position.y << endl;
                pose_stamped.pose.position.z = 0.5;
                pose_stamped.pose.orientation = tf::createQuaternionMsgFromYaw(pose.z());
                nav_path.poses.emplace_back(pose_stamped);
                // --- 世界坐标系 ---
                // common_pt.x.emplace_back(pose_stamped.pose.position.x);
                // common_pt.y.emplace_back(pose_stamped.pose.position.y);
                // common_pt.z.emplace_back(pose_stamped.pose.position.z);

                // common_pt.yaw.emplace_back(common_pt.yaw);
            }

            // //增加泊入场景下 终点的直线段
            //  if (parking_type_ == 1)
            //  {
            //     auto back_pose = nav_path.poses.back();
            //     tf::Quaternion quat;
            //     tf::quaternionMsgToTF(back_pose.pose.orientation, quat);
            //     double angle = Mod2Pi(tf::getYaw(quat));
            //     for(int i=0; i<10; i++){
            //         back_pose.pose.position.x = back_pose.pose.position.x - 0.2 * std::cos(angle);
            //         back_pose.pose.position.y = back_pose.pose.position.y - 0.2 * std::sin(angle);
            //         nav_path.poses.emplace_back(back_pose);
            //     }

            //  }

            double heading_angle;
            double heading_angle_1;

            double tracking_angle;
            double discrete_steer;
            std::vector<int> index;
            for (int i = 0; i < (end(nav_path.poses) - begin(nav_path.poses)); ++i)
            {
                common::TrajectoryPoint common_pt;
                tf::Quaternion quat;
                tf::quaternionMsgToTF(nav_path.poses[i].pose.orientation, quat);
                heading_angle = Mod2Pi(tf::getYaw(quat));

                common_pt.x = nav_path.poses[i].pose.position.x;
                common_pt.y = nav_path.poses[i].pose.position.y;
                common_pt.z = nav_path.poses[i].pose.position.z;

                common_pt.yaw = heading_angle;

                // ROS_INFO( "heading_angle%f", heading_angle);
                if (i == nav_path.poses.size() - 1)
                {
                    tf::quaternionMsgToTF(nav_path.poses[i - 1].pose.orientation, quat);
                    heading_angle = Mod2Pi(tf::getYaw(quat));
                    tf::quaternionMsgToTF(nav_path.poses[i].pose.orientation, quat);
                    heading_angle_1 = Mod2Pi(tf::getYaw(quat));
                    tracking_angle = Mod2Pi(std::atan2(nav_path.poses[i].pose.position.y - nav_path.poses[i - 1].pose.position.y, nav_path.poses[i].pose.position.x - nav_path.poses[i - 1].pose.position.x));
                }
                else
                {
                    tf::quaternionMsgToTF(nav_path.poses[i + 1].pose.orientation, quat);
                    heading_angle_1 = Mod2Pi(tf::getYaw(quat));
                    tracking_angle = Mod2Pi(std::atan2(nav_path.poses[i + 1].pose.position.y - nav_path.poses[i].pose.position.y, nav_path.poses[i + 1].pose.position.x - nav_path.poses[i].pose.position.x));
                }

                //  路径朝向和车身朝向的夹角来判断“前进”还是“倒退”
                int gear;
                heading_angle_1 = Mod2Pi(heading_angle_1);
                heading_angle = Mod2Pi(heading_angle);

                if (std::abs(Mod2Pi(tracking_angle - heading_angle)) < (M_PI_2))
                {
                    common_pt.direction = 1;
                    gear = 0;
                    discrete_steer = 57.3 * std::atan(Mod2Pi(heading_angle_1 - heading_angle) * 5.575 / sqrt(pow((nav_path.poses[i + 1].pose.position.y - nav_path.poses[i].pose.position.y), 2) + pow((nav_path.poses[i + 1].pose.position.x - nav_path.poses[i].pose.position.x), 2)));
                    if (std::isnan(discrete_steer))
                    {
                        discrete_steer = 0;
                        index.emplace_back(i);
                    }
                    g_log << std::fixed << std::setprecision(8) << "档位：0" << "，转角：" << discrete_steer << "，航向:" << heading_angle * 57.3 << "，x:" << nav_path.poses[i].pose.position.x << "，y:" << nav_path.poses[i].pose.position.y << std::endl;
                }
                else
                {
                    common_pt.direction = -1;
                    gear = 1;
                    discrete_steer = 57.3 * std::atan(-Mod2Pi(heading_angle_1 - heading_angle) * 5.575 / sqrt(pow((nav_path.poses[i + 1].pose.position.y - nav_path.poses[i].pose.position.y), 2) + pow((nav_path.poses[i + 1].pose.position.x - nav_path.poses[i].pose.position.x), 2)));
                    if (std::isnan(discrete_steer))
                    {
                        discrete_steer = 0;
                        index.emplace_back(i);
                    }
                    g_log << std::fixed << std::setprecision(8) << "档位：1" << "，转角：" << discrete_steer << "，航向:" << heading_angle * 57.3 << "，x:" << nav_path.poses[i].pose.position.x << "，y:" << nav_path.poses[i].pose.position.y << std::endl;
                }

                common_pt.kappa = 0.0;   // float64 kappa（曲率）
                common_pt.dkappa = 0.0;  // float64 dkappa（若无数据可设 0）
                common_pt.ddkappa = 0.0; // float64 ddkappa
                common_pt.s = 0.0;       // float64 s（可后续根据 accumulated_s 填充）

                // --- 导数 ---
                // x_derivative, y_derivative 可根据 yaw 计算（可选）
                common_pt.x_derivative = 0.0;
                common_pt.y_derivative = 0.0;

                // --- 运动学状态 ---
                common_pt.speed = 0.0;         // float64 speed
                common_pt.a = 0.0;             // float64 a（加速度）
                common_pt.relative_time = 0.0; // float64 relative_time
                common_pt.da = 0.0;            // float64 da（加加速度，若无数据为 0）

                // --- 转向与横向 ---
                common_pt.angle = 0.0; // float64 angle（转向角，若无数据为 0）
                common_pt.d = 0.0;     // float64 d（横向偏移，若无数据为 0）

                //  --- 类型与方向 ---
                common_pt.type = 0; // int32 type（默认 0）
                                    // if (discrete_steer < -15 )
                                    // {
                                    //         discrete_steer =-15;
                                    // }
                                    //             if (discrete_steer >15 )
                                    // {
                                    //         discrete_steer =15;
                                    // }

                // common_pt.kappa.emplace_back(discrete_steer);
                common_traj.push_back(common_pt);
            }
            std::cout << "size1: " << nav_path.poses.size() << std::endl;
            // std::cout<<"size3: " << index.size() <<std::endl;
            // for(int i =0; i < index.size(); i++){
            //     std::cout << "index------" <<index[i]<< std::endl;

            // }
            // for(int i = index.size()-1; i >= 0; i--){
            //     std::cout << "erase------" <<index[i]<< std::endl;
            //     common_pt.x.erase(common_pt.x.begin() + index[i]);
            //     common_pt.y.erase(common_pt.y.begin() + index[i]);
            //     common_pt.yaw.erase(common_pt.yaw.begin() + index[i]);
            //     common_pt.phi.erase(common_pt.phi.begin() + index[i]);
            //     common_pt.direction.erase(common_pt.direction.begin() + index[i]);

            // }
            // std::cout<<"size2: " << nav_path.poses.size() <<std::endl;
            for (auto it = index.rbegin(); it != index.rend(); ++it)
            {
                if (*it < common_traj.size())
                {
                    common_traj.erase(common_traj.begin() + *it);
                }
            }

            // double discrete_steer = 57.3 * std::atan(Config_.wheel_base * pt.kappa);

            //  common_traj.push_back(common_pt);

            g_log.close();
            // nav_path.header.frame_id = "map";
            // // nav_path.header.stamp = timestamp_;
            // ros::NodeHandle n;
            // ros::Publisher path_pub_;
            // path_pub_ = n.advertise<nav_msgs::Path>("/xsj/planning/hybridastar/op_traj", 10);
            // path_pub_.publish(nav_path);
            return common_traj;
        }

        std::vector<common::TrajectoryPoint> ParkingPathGenerator::ConvertToCommonTrajectory_Adjust(
            const VectorVec4d &path, double origin_x, double origin_y, std::vector<common::VehiclePose> &straight_line)
        {
            nav_msgs::Path nav_path;
            std::vector<common::TrajectoryPoint> common_traj;
            geometry_msgs::PoseStamped pose_stamped;
            straight_line.clear();
            common_traj.reserve(path.size());

            std::string log_dir = "logs/plan/";
            std::string log_path = log_dir + "global_plan.log";
            std::fstream g_log;
            g_log.open(log_path, std::ios::out | std::ios::app);
            if (!g_log.is_open())
            {
                std::cerr << "无法打开日志文件: " << log_path << std::endl;
                return common_traj;
            }
            g_log << "---增加换档直线日志---" << std::endl;

            // for (const auto &pose : path)
            // {
            //     pose_stamped.header.frame_id = "map";
            //     pose_stamped.pose.position.x = pose.x() + origin_x;
            //     pose_stamped.pose.position.y = pose.y() + origin_y;
            //     // cout<< pose_stamped.pose.position.x << "," <<  pose_stamped.pose.position.y << endl;
            //     pose_stamped.pose.position.z = 0.5;
            //     pose_stamped.pose.orientation = tf::createQuaternionMsgFromYaw(pose.z());
            //     nav_path.poses.emplace_back(pose_stamped);
            // }

            double heading_angle;
            double heading_angle_1;

            double tracking_angle;
            double discrete_steer;
            std::vector<int> index;
            int last_gear = -1;
            geometry_msgs::PoseStamped last_pose_stamped;
            int count = 0;
            for (int i = 0; i < path.size() - 1; ++i)
            {
                geometry_msgs::PoseStamped pose_stamped_tmp;
                pose_stamped_tmp.pose.position.x = path[i].x() + origin_x;
                pose_stamped_tmp.pose.position.y = path[i].y() + origin_y;
                // cout<< pose_stamped.pose.position.x << "," <<  pose_stamped.pose.position.y << endl;
                pose_stamped_tmp.pose.position.z = 0.5;
                pose_stamped_tmp.pose.orientation = tf::createQuaternionMsgFromYaw(path[i].z());
                common::TrajectoryPoint common_pt;
                tf::Quaternion quat;
                tf::quaternionMsgToTF(pose_stamped_tmp.pose.orientation, quat);
                heading_angle = Mod2Pi(tf::getYaw(quat));

                geometry_msgs::PoseStamped next_pose_stamped;
                next_pose_stamped.pose.position.x = path[i + 1].x() + origin_x;
                next_pose_stamped.pose.position.y = path[i + 1].y() + origin_y;
                next_pose_stamped.pose.position.z = 0.5;
                next_pose_stamped.pose.orientation = tf::createQuaternionMsgFromYaw(path[i + 1].z());

                common_pt.x = pose_stamped_tmp.pose.position.x;
                common_pt.y = pose_stamped_tmp.pose.position.y;
                common_pt.z = pose_stamped_tmp.pose.position.z;

                common_pt.yaw = heading_angle;

                // ROS_INFO( "heading_angle%f", heading_angle);
                if (i == path.size() - 1)
                {
                    tf::quaternionMsgToTF(last_pose_stamped.pose.orientation, quat);
                    heading_angle = Mod2Pi(tf::getYaw(quat));
                    tf::quaternionMsgToTF(pose_stamped_tmp.pose.orientation, quat);
                    heading_angle_1 = Mod2Pi(tf::getYaw(quat));
                    tracking_angle =
                        Mod2Pi(std::atan2(pose_stamped_tmp.pose.position.y - last_pose_stamped.pose.position.y,
                                          pose_stamped_tmp.pose.position.x - last_pose_stamped.pose.position.x));
                }
                else
                {
                    tf::quaternionMsgToTF(next_pose_stamped.pose.orientation, quat);
                    heading_angle_1 = Mod2Pi(tf::getYaw(quat));
                    tracking_angle =
                        Mod2Pi(std::atan2(next_pose_stamped.pose.position.y - pose_stamped_tmp.pose.position.y,
                                          next_pose_stamped.pose.position.x - pose_stamped_tmp.pose.position.x));
                }
                //  路径朝向和车身朝向的夹角来判断“前进”还是“倒退”
                int gear;
                heading_angle_1 = Mod2Pi(heading_angle_1);
                heading_angle = Mod2Pi(heading_angle);

                if (std::abs(Mod2Pi(tracking_angle - heading_angle)) < (M_PI_2))
                {
                    if (last_gear == 1)
                    {
                        // 增加第一段（仅用于打印日志）
                        for (int k = 0; k < 4; k++)
                        {
                            common::TrajectoryPoint common_pt_add = common_traj.back();
                            common_pt_add.x = common_pt_add.x - 0.2 * cos(common_pt_add.yaw);
                            common_pt_add.y = common_pt_add.y - 0.2 * sin(common_pt_add.yaw);
                            common_pt_add.direction = -1;
                            g_log << std::fixed << std::setprecision(8) << "档位：1" << "，转角： 0"
                                  << "，航向:" << common_pt_add.yaw * 57.3 << "，x:" << common_pt_add.x
                                  << "，y:" << common_pt_add.y << std::endl;
                            common_traj.push_back(common_pt_add);
                            common::VehiclePose line_pt;
                            line_pt.position_x = common_pt_add.x;
                            line_pt.position_y = common_pt_add.y;
                            line_pt.heading = common_pt_add.yaw;
                            straight_line.push_back(line_pt);
                            count++;
                        }
                        // 增加第二段
                        for (int k = 0; k < 3; k++)
                        {
                            common::TrajectoryPoint common_pt_add = common_traj.back();
                            common_pt_add.x = common_pt_add.x + 0.2 * cos(common_pt_add.yaw);
                            common_pt_add.y = common_pt_add.y + 0.2 * sin(common_pt_add.yaw);
                            common_pt_add.direction = 1;
                            g_log << std::fixed << std::setprecision(8) << "档位：0" << "，转角： 0"
                                  << "，航向:" << common_pt_add.yaw * 57.3 << "，x:" << common_pt_add.x
                                  << "，y:" << common_pt_add.y << std::endl;
                            common_traj.push_back(common_pt_add);
                            common::VehiclePose line_pt;
                            line_pt.position_x = common_pt_add.x;
                            line_pt.position_y = common_pt_add.y;
                            line_pt.heading = common_pt_add.yaw;
                            straight_line.push_back(line_pt);
                            count++;
                        }
                    }
                    common_pt.direction = 1;
                    gear = 0;
                    discrete_steer =
                        57.3 *
                        std::atan(
                            Mod2Pi(heading_angle_1 - heading_angle) * 5.575 /
                            sqrt(pow((next_pose_stamped.pose.position.y - pose_stamped_tmp.pose.position.y), 2) +
                                 pow((next_pose_stamped.pose.position.x - pose_stamped_tmp.pose.position.x), 2)));
                    if (std::isnan(discrete_steer))
                    {
                        discrete_steer = 0;
                        index.emplace_back(i + count);
                    }
                    g_log << std::fixed << std::setprecision(8) << "档位：0" << "，转角：" << discrete_steer
                          << "，航向:" << heading_angle * 57.3 << "，x:" << pose_stamped_tmp.pose.position.x
                          << "，y:" << pose_stamped_tmp.pose.position.y << std::endl;
                }
                else
                {
                    if (last_gear == 0)
                    {
                        // 增加第一段
                        for (int k = 0; k < 4; k++)
                        {
                            common::TrajectoryPoint common_pt_add = common_traj.back();
                            common_pt_add.x = common_pt_add.x + 0.2 * cos(common_pt_add.yaw);
                            common_pt_add.y = common_pt_add.y + 0.2 * sin(common_pt_add.yaw);
                            common_pt_add.direction = 1;
                            g_log << std::fixed << std::setprecision(8) << "档位：0" << "，转角： 0"
                                  << "，航向:" << common_pt_add.yaw * 57.3 << "，x:" << common_pt_add.x
                                  << "，y:" << common_pt_add.y << std::endl;
                            common_traj.push_back(common_pt_add);
                            common::VehiclePose line_pt;
                            line_pt.position_x = common_pt_add.x;
                            line_pt.position_y = common_pt_add.y;
                            line_pt.heading = common_pt_add.yaw;
                            straight_line.push_back(line_pt);
                            count++;
                        }
                        // 增加第二段
                        for (int k = 0; k < 3; k++)
                        {
                            common::TrajectoryPoint common_pt_add = common_traj.back();
                            common_pt_add.x = common_pt_add.x - 0.2 * cos(common_pt_add.yaw);
                            common_pt_add.y = common_pt_add.y - 0.2 * sin(common_pt_add.yaw);
                            common_pt_add.direction = -1;
                            g_log << std::fixed << std::setprecision(8) << "档位：1" << "，转角： 0"
                                  << "，航向:" << common_pt_add.yaw * 57.3 << "，x:" << common_pt_add.x
                                  << "，y:" << common_pt_add.y << std::endl;
                            common_traj.push_back(common_pt_add);
                            common::VehiclePose line_pt;
                            line_pt.position_x = common_pt_add.x;
                            line_pt.position_y = common_pt_add.y;
                            line_pt.heading = common_pt_add.yaw;
                            straight_line.push_back(line_pt);
                            count++;
                        }
                    }
                    common_pt.direction = -1;
                    gear = 1;
                    discrete_steer =
                        57.3 *
                        std::atan(
                            -Mod2Pi(heading_angle_1 - heading_angle) * 5.575 /
                            sqrt(pow((next_pose_stamped.pose.position.y - pose_stamped_tmp.pose.position.y), 2) +
                                 pow((next_pose_stamped.pose.position.x - pose_stamped_tmp.pose.position.x), 2)));
                    if (std::isnan(discrete_steer))
                    {
                        discrete_steer = 0;
                        index.emplace_back(i + count);
                    }
                    g_log << std::fixed << std::setprecision(8) << "档位：1" << "，转角：" << discrete_steer
                          << "，航向:" << heading_angle * 57.3 << "，x:" << pose_stamped_tmp.pose.position.x
                          << "，y:" << pose_stamped_tmp.pose.position.y << std::endl;
                }
                common_pt.kappa = 0.0;   // float64 kappa（曲率）
                common_pt.dkappa = 0.0;  // float64 dkappa（若无数据可设 0）
                common_pt.ddkappa = 0.0; // float64 ddkappa
                common_pt.s = 0.0;       // float64 s（可后续根据 accumulated_s 填充）
                // --- 导数 ---
                // x_derivative, y_derivative 可根据 yaw 计算（可选）
                common_pt.x_derivative = 0.0;
                common_pt.y_derivative = 0.0;
                // --- 运动学状态 ---
                common_pt.speed = 0.0;         // float64 speed
                common_pt.a = 0.0;             // float64 a（加速度）
                common_pt.relative_time = 0.0; // float64 relative_time
                common_pt.da = 0.0;            // float64 da（加加速度，若无数据为 0）
                // --- 转向与横向 ---
                common_pt.angle = 0.0; // float64 angle（转向角，若无数据为 0）
                common_pt.d = 0.0;     // float64 d（横向偏移，若无数据为 0）
                //  --- 类型与方向 ---
                common_pt.type = 0;

                common_traj.push_back(common_pt);
                last_pose_stamped = pose_stamped_tmp;
                last_gear = gear;
            }
            auto back_point = common_traj.back();
            back_point.x = path.back().x() + origin_x;
            back_point.y = path.back().y() + origin_y;
            back_point.z = 0.5;
            back_point.yaw = Mod2Pi(path.back().z());
            common_traj.push_back(back_point);
            g_log << std::fixed << std::setprecision(8) << "档位：" << last_gear << "，转角： 0.0"
                  << "，航向:" << back_point.yaw * 57.3 << "，x:" << back_point.x << "，y:" << back_point.y
                  << std::endl;

            // 增加泊入场景下 终点的直线段
            //   if(parking_type_ == 1){
            //     auto back_straight_point = common_traj.back();
            //     for (int i = 0; i < 10; i++) {
            //         back_straight_point.x = back_straight_point.x - 0.2 * cos(back_straight_point.yaw);
            //         back_straight_point.y = back_straight_point.y - 0.2 * sin(back_straight_point.yaw);
            //         common_traj.push_back(back_straight_point);
            //         g_log << std::fixed << std::setprecision(8) << "档位：" << last_gear << "，转角： 0.0"
            //         << "，航向:" << back_point.yaw * 57.3 << "，x:" << back_straight_point.x << "，y:" << back_straight_point.y
            //         << std::endl;
            //     }
            //   }

            g_log.close();

            // 去重
            for (auto it = index.rbegin(); it != index.rend(); ++it)
            {
                if (*it < common_traj.size())
                {
                    common_traj.erase(common_traj.begin() + *it);
                }
            }
            return common_traj;
        }

    } // namespace planning
} // namespace zpollo

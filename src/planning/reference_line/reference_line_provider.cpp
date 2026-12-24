/*!
 * @file reference_line_provider.cpp
 * @brief 参考线提供器
 * @author HuPeiLin
 * @date 2025-07-23
 * @version 1.0
 * @copyright Copyright (C) 2025 The Zpollo Authors. All Rights Reserved.
 */

#include "reference_line_provider.h"
#include "ReferenceLine_Split.h"
#include "../planner/planner_include/common/Configs.h"
#include <nav_msgs/OccupancyGrid.h>

extern Param_Configs Config_;

namespace zpollo
{
    namespace planning
    {

        std::vector<std::shared_ptr<ReferenceLine>> ReferenceLineProvider::
            GetReferenceLineInfo(const std::vector<RoutingInfo> &routings)
        {
            bool is_add = true;

            std::vector<std::shared_ptr<ReferenceLine>> ref_lines;
            for (const auto &routing : routings)
            {
                if (!routing.segments.empty())
                {
                    for (const auto &segment : routing.segments)
                    {
                        if (segment.path.empty())
                        {
                            return std::vector<std::shared_ptr<ReferenceLine>>();
                        }
                    }
                }
                else
                {
                    return std::vector<std::shared_ptr<ReferenceLine>>();
                }

                std::vector<ReferencePoint> reference_points;
                std::vector<double> accumulated_s_nums;
                std::vector<double> kappas;
                std::vector<double> dkappas;

                direction = routing.segments.back().direction;

                // std::pair<std::vector<double>, std::vector<double>> reference_path;
                // if (!GenerateReferenceLine(routing, reference_points, accumulated_s_nums, reference_path))
                if (!GenerateReferenceLine(routing, reference_points, accumulated_s_nums, kappas, dkappas))
                {
                    std::cout << "GenerateReferenceLine error" << std::endl;
                    return std::vector<std::shared_ptr<ReferenceLine>>();
                }
                // CubicSpline2D *csp = new CubicSpline2D(reference_path.first, reference_path.second, accumulated_s_nums);
                // CubicSpline2D temp_csp(reference_path.first, reference_path.second, accumulated_s_nums);
                // auto csp = std::make_shared<CubicSpline2D>(std::move(temp_csp));
                // auto csp = std::make_shared<CubicSpline2D>(reference_path.first, reference_path.second,
                //                                            accumulated_s_nums);

                // ReferenceLine ref_line(reference_points, accumulated_s_nums, reference_path);
                ReferenceLine ref_line(reference_points, accumulated_s_nums);
                ref_line.set_kappas(kappas);
                ref_line.set_dkappas(dkappas);

                // 设置参考行进方向
                if (!routing.segments.empty())
                {
                    ref_line.set_direction(routing.segments.back().direction);
                }

                for (const auto &segment : routing.segments)
                {
                    std::cout << "start_segment.x:   " << segment.start_point.x << std::endl;
                    std::cout << "end_segment.x:   " << segment.end_point.x << std::endl;
                    std::cout << "start_segment.y:   " << segment.start_point.y << std::endl;
                    std::cout << "end_segment.y:   " << segment.end_point.y << std::endl;

                    auto start = PathMatcher::GetPathFrenetCoordinate(reference_points,
                                                                      segment.start_point.x, segment.start_point.y);
                    auto end = PathMatcher::GetPathFrenetCoordinate(reference_points,
                                                                    segment.end_point.x, segment.end_point.y);
                    std::cout << "start.s:   " << start.first << std::endl;
                    std::cout << "end.s:   " << end.first << std::endl;
                    std::cout << "type:   " << segment.type << std::endl;
                    ref_line.AddSpeedLimit(start.first, end.first, segment.road_speed_limit);
                    is_add = ref_line.AddPathType(start.first, end.first, segment.type);
                    // 子任务区间: s 落在哪一段就属于哪个子任务, 供决策反馈使用
                    ref_line.AddSubTaskRange(start.first, end.first, segment.sub_task_index);
                }
                // 窄路信息处理
                for (const auto &vertices : routing.narrow_roads)
                {
                    auto cur_road_sl = ref_line.ComputeSLBoundary(vertices);
                    // 如果窄路不在当前的参考线内，则不绑定
                    if (cur_road_sl.end_s_ < accumulated_s_nums.front() + 1.0 ||
                        cur_road_sl.start_s_ > accumulated_s_nums.back() - 1.0)
                    {
                        continue;
                    }
                    double max_s = std::min(accumulated_s_nums.back(), cur_road_sl.end_s_);
                    double min_s = std::max(accumulated_s_nums.front(), cur_road_sl.start_s_);

                    NarrowRoad tmp_narrow;
                    tmp_narrow.start.s = min_s;
                    tmp_narrow.min_l = cur_road_sl.start_l_;
                    tmp_narrow.end.s = max_s;
                    tmp_narrow.max_l = cur_road_sl.end_l_;
                    ref_line.addNarrowRoadS(tmp_narrow);
                }
                ref_lines.push_back(std::make_shared<ReferenceLine>(std::move(ref_line))); // 使用 move 更高效
                // ref_lines.emplace_back(ref_line);
            }
            return ref_lines;
        }

        // bool ReferenceLineProvider::GenerateReferenceLine(const RoutingInfo &routing,
        //                                                   std::vector<ReferencePoint> &reference_points,
        //                                                   std::vector<double> &accumulated_s_nums,
        //                                                   std::pair<std::vector<double>, std::vector<double>> &reference_path)
        bool ReferenceLineProvider::GenerateReferenceLine(const RoutingInfo &routing,
                                                          std::vector<ReferencePoint> &reference_points,
                                                          std::vector<double> &accumulated_s_nums,
                                                          std::vector<double> &kappas,
                                                          std::vector<double> &dkappas)

        {
            // std::vector<ReferencePoint> ref_points;
            // double last_s = 0.0;
            time_t curtime;
            time(&curtime);
            tm *nowtime = localtime(&curtime);
            std::string log_dir = "logs/plan/";
            std::string log_path = log_dir + "parking_smooth_plan.log";
            std::fstream g_log;

            std::vector<PathPoint> path;
            bool log_flag = false;
            bool single_park_flag = false;
            // int direction = 0;
            for (const auto &segment : routing.segments)
            {
                for (int i = 0; i < segment.path.size(); i++)
                {
                    path.emplace_back(segment.path[i]);
                }
                if (segment.type == "PARKING")
                {
                    log_flag = true;
                    direction = segment.direction;
                }
                if (segment.type == "DRIVING")
                {
                    single_park_flag = false;
                }
            }
            if (log_flag == true)
            {
                g_log.open(log_path, std::ios::out | std::ios::app);
                g_log << 1900 + nowtime->tm_year << "-" << 1 + nowtime->tm_mon << "-" << nowtime->tm_mday << "-" << nowtime->tm_hour << ":" << nowtime->tm_min << ":" << nowtime->tm_sec << std::endl;
            }

            nav_msgs::Path referenceline_tmp;
            Eigen::MatrixXd hdmap_way_points;                         // 中心点坐标
            hdmap_way_points = Eigen::MatrixXd::Zero(path.size(), 3); // 初始化零矩阵
            ReferenceLine_Split Rs;                                   // 参考线生成
            for (int i = 0; i < path.size(); i++)
            {
                hdmap_way_points(i, 0) = path[i].x;
                hdmap_way_points(i, 1) = path[i].y;
                hdmap_way_points(i, 2) = 0;
            }
            if (hdmap_way_points.rows() > 0)
            {
                // 局部规划参考线:hdmap_way_points
                if (!Rs.referenceLine_split(hdmap_way_points))
                {
                    std::cout << "参考线平滑失败！！！" << std::endl;
                    return false;
                }
                referenceline_tmp = Rs.referenceline;
                std::cout << "参考线生成大小:" << referenceline_tmp.poses.size() << std::endl;
            }

            if (referenceline_tmp.poses.size() > 0)
            {
                std::vector<double> headings;
                std::vector<double> accumulated_s;
                std::vector<double> kappas_tmp;
                std::vector<double> dkappas_tmp;
                std::vector<std::pair<double, double>> xy_points;
                std::vector<double> speeds;
                std::vector<double> angles;

                if (single_park_flag == true)
                {
                    for (int i = 0; i < path.size(); i++)
                    {
                        std::pair<double, double> xy;
                        xy.first = path[i].x;
                        xy.second = path[i].y;
                        xy_points.push_back(xy);
                    }
                }
                else
                {
                    for (size_t i = 0; i < referenceline_tmp.poses.size(); i++)
                    {
                        std::pair<double, double> xy;
                        xy.first = referenceline_tmp.poses[i].pose.position.x;
                        xy.second = referenceline_tmp.poses[i].pose.position.y;
                        xy_points.push_back(xy);
                    }
                }

                // 这个过程需要消耗时间
                if (!PathMatcher::ComputePathProfile(xy_points, &headings, &accumulated_s, &kappas_tmp, &dkappas_tmp))
                {
                    ROS_WARN("rerferenceline generate failed!");
                    return false;
                }
                else
                {
                    // 参数更新
                    speed_config_.road_speed_limit =
                        direction == 1
                            ? Config_.parking_forward_road_speed_limit_kmh / 3.6
                            : Config_.parking_reverse_road_speed_limit_kmh / 3.6;
                    speed_config_.w = Config_.parking_speed_profile_w;
                    // 曲率限速锚点（参数表可调）
                    speed_config_.curvature_r_min = Config_.speed_profile_curvature_r_min;
                    speed_config_.curvature_r_max = Config_.speed_profile_curvature_r_max;
                    speed_config_.curvature_v_min =
                        Config_.speed_profile_curvature_v_min_kmh / 3.6;
                    speed_config_.curvature_v_max =
                        Config_.speed_profile_curvature_v_max_kmh / 3.6;
                    // 生成速度
                    speeds = smooth_speed_profile_.Generate(speed_config_, accumulated_s, kappas_tmp, dkappas_tmp);

                    for (size_t i = 0; i < xy_points.size(); i++)
                    {
                        double angle = -57.3 * std::atan(Config_.wheel_base * kappas_tmp[i]);
                        angles.emplace_back(angle);
                        // 创建ReferencePoint类
                        ReferencePoint reference_point(kappas_tmp[i], dkappas_tmp[i], xy_points[i].first, xy_points[i].second, headings[i],
                                                       accumulated_s[i], speeds[i]);
                        reference_points.emplace_back(reference_point);
                        accumulated_s_nums.emplace_back(accumulated_s[i]);
                        kappas.emplace_back(kappas_tmp[i]);
                        dkappas.emplace_back(dkappas_tmp[i]);
                        // reference_path.first.emplace_back(xy_points[i].first);
                        // reference_path.second.emplace_back(xy_points[i].second);
                        if (log_flag == true)
                        {
                            if (direction == 1)
                            {
                                g_log << std::fixed << std::setprecision(8) << "档位：" << direction << "，航向:" << headings[i] * 57.3 << "，x:" << xy_points[i].first << "，y:" << xy_points[i].second << std::endl;
                            }
                            else
                            {
                                g_log << std::fixed << std::setprecision(8) << "档位：" << direction << "，航向:" << headings[i] * 57.3 + 180.0 << "，x:" << xy_points[i].first << "，y:" << xy_points[i].second << std::endl;
                            }
                        }
                    }
                    // last_s = accumulated_s.back();
                    ROS_WARN("rerferenceline generate successfully!");
                }
                g_log.close();
            }

            // for (const auto &segment : routing.segments)
            // {
            //     nav_msgs::Path referenceline_tmp;
            //     Eigen::MatrixXd hdmap_way_points;                                 // 中心点坐标
            //     hdmap_way_points = Eigen::MatrixXd::Zero(segment.path.size(), 3); // 初始化零矩阵
            //     ReferenceLine_Split Rs;                                           // 参考线生成
            //     for (int i = 0; i < segment.path.size(); i++)
            //     {
            //         hdmap_way_points(i, 0) = segment.path[i].x;
            //         hdmap_way_points(i, 1) = segment.path[i].y;
            //         hdmap_way_points(i, 2) = 0;
            //     }
            //     if (hdmap_way_points.rows() > 0)
            //     {
            //         // 局部规划参考线:hdmap_way_points
            //         if (!Rs.referenceLine_split(hdmap_way_points))
            //         {
            //             std::cout << "参考线平滑失败！！！" << std::endl;
            //         }
            //         referenceline_tmp = Rs.referenceline;
            //         std::cout << "参考线生成大小:" << referenceline_tmp.poses.size() << std::endl;
            //     }

            //     if (referenceline_tmp.poses.size() > 0)
            //     {
            //         std::vector<double> headings;
            //         std::vector<double> accumulated_s;
            //         std::vector<double> kappas;
            //         std::vector<double> dkappas;
            //         std::vector<std::pair<double, double>> xy_points;

            //         for (size_t i = 0; i < referenceline_tmp.poses.size(); i++)
            //         {
            //             std::pair<double, double> xy;
            //             xy.first = referenceline_tmp.poses[i].pose.position.x;
            //             xy.second = referenceline_tmp.poses[i].pose.position.y;
            //             xy_points.push_back(xy);
            //         }

            //         // 这个过程需要消耗时间
            //         if (!PathMatcher::ComputePathProfile(xy_points, &headings, &accumulated_s, &kappas, &dkappas))
            //         {
            //             ROS_WARN("rerferenceline generate failed!");
            //             return false;
            //         }
            //         else
            //         {
            //             for (size_t i = 0; i < xy_points.size(); i++)
            //             {
            //                 // 创建ReferencePoint类
            //                 ReferencePoint reference_point(kappas[i], dkappas[i], xy_points[i].first, xy_points[i].second, headings[i],
            //                                                accumulated_s[i]);
            //                 reference_points.emplace_back(reference_point);
            //                 accumulated_s_nums.emplace_back(accumulated_s[i] + last_s);
            //                 reference_path.first.emplace_back(xy_points[i].first);
            //                 reference_path.second.emplace_back(xy_points[i].second);
            //             }
            //             last_s = accumulated_s.back();
            //             ROS_WARN("rerferenceline generate successfully!");
            //         }
            //     }
            // }
            return true;
        }

    }
}
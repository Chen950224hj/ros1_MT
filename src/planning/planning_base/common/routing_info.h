/*!
 * @file routing_info.h
 * @brief 全局路由路径数据结构
 * @author HuPeiLin
 * @date 2025-07-30
 * @version 1.0
 * @copyright Copyright (C) 2025 The Zpollo Authors. All Rights Reserved.
 */

#pragma once
#include <string>
#include <vector>
#include "../../planner/planner_include/common/vec2d.h"
#include "../../planner/planner_include/path/path_points.h"

namespace zpollo {
namespace planning {

// struct PathPoint
// {
//     double x;
//     double y;
// };

struct RoutingSegment
{
    std::string type; // "DRIVING"|"PARKING"
    int direction;
    int sub_task_index = -1; // 该路段来自哪个子任务(0基, 对应 TriggerDes2PlanTask.sub_task 顺序), -1 未知
    double road_speed_limit;
    std::vector<PathPoint> path;
    // std::vector<ReferencePoint> reference_points_;
    // CubicSpline2D *csp_;
    // std::vector<double> accumulated_s_;
    // std::pair<std::vector<double>, std::vector<double>> reference_path_;
    PathPoint start_point;
    PathPoint end_point;
};

struct RoutingInfo
{
    std::vector<RoutingSegment> segments;
    std::vector<std::vector<Vec2d>> narrow_roads;
};

} // namespace planning
} // namespace zpollo
 

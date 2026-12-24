/*!
 * @file path_loader.h
 * @brief 本地路径文件加载器
 * @author HuPeiLin
 * @date 2025-07-30
 * @version 1.0
 * @copyright Copyright (C) 2025 The Zpollo Authors. All Rights Reserved.
 */

#pragma once

// #include <ros/time.h>
// #include "ros/message_traits.h"
#include <iostream>
#include <fstream>
#include <filesystem>
#include "../planning_base/common/routing_info.h"
#include "common/DrivingPlan.h"
#include "common/TrajInfo.h"
#include "../util/setting.h"
#include "../../planner/planner_include/common/vec2d.h"
#include "routing_fault.h"


namespace zpollo {
namespace planning {
using common::TrajInfo;

class PathLoader {
    public:
        // PathLoader();
        
        // 加载并生成组合路径
        RoutingSegment LoadPath(const TrajInfo& road_info);
        std::vector<RoutingSegment> LoadMutiPath(const std::vector<TrajInfo>& traj_infos);
        std::vector<std::vector<Vec2d>> LoadNarrowRoad();
        
        std::pair<int, double> FindNearestPoint(
            const std::vector<PathPoint>& path_points, 
            const PathPoint& query_point);

        int get_error_type() { return error_type_; }
        
    private:
        void LoadRoadFile(const std::string &path);
        double CalculateDistance(const PathPoint &a, const PathPoint &b);

        std::vector<PathPoint> path_points_;
        // 创建子路径
        std::vector<PathPoint> sub_path_points_;
        // std::vector<std::vector<Vec2d>> narrow_roads_;
        RoutingSegment routing_segment_;

        int error_type_;                              //加载路段文件错误码
        std::string last_filename_;                   //加载路段文件时记录的文件名
        Settings settings_;
        bool is_change_direction_;
        int cur_v_direction_;                     // 当前点的速度方向 0: 无 1: 正向 -1: 负向
        int pre_v_direction_;                     // 上一个点的速度方向 0: 无 1: 正向 -1: 负向
        double forward_speed_limit_;
        double backward_speed_limit_;
    };

class BoundariesLoader {
    public:
        //  BoundarysLoader();

    void LoadBoundaryFile(const std::string& file_path);
        // 加载区域边界文件
    const std::vector<std::vector<Vec2d>>& GetBoundaries() const {
        return boundaries_;
    }
    private:
        std::vector<std::vector<Vec2d>> boundaries_;

};

} // namespace planning
} // namespace zpollo

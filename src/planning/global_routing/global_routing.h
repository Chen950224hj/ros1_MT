/*!
 * @file global_routing.h
 * @brief 全局路由路径生成接口
 * @author HuPeiLin
 * @date 2025-07-30
 * @version 1.0
 * @copyright Copyright (C) 2025 The Zpollo Authors. All Rights Reserved.
 */

#pragma once

#include "../planning_base/common/frame.h"
#include "../planning_base/common/routing_info.h"
#include "path_loader.h"
#include "parking_path_generator.h"
#include "../reference_line/reference_line_provider.h"
#include "routing_fault.h"


namespace zpollo {
namespace planning {

class GlobalRouting
{
public:
    // 生成混合任务的路由路径
    std::vector<RoutingInfo> GenerateRoutingInfo(
        const common::TriggerDes2PlanTask &current_task,
        const gpscom::Gpscom &gps);
    
    // 路径加载器（本地路径文件加载）
    PathLoader path_loader_;
    // 边界加载器（加载栅格区域）
    BoundariesLoader boundarys_loader_;
    // 泊车路径生成器（泊车算法）
    ParkingPathGenerator parking_generator_;

    int get_routing_fault()
    {
        return routing_fault_;
    }

    std::vector<int> get_region_ids() 
    {
        return region_ids_;
    }

    VehiclePose CalParkGoal(RoutingInfo &routing_info, const VehiclePose &init_goal, const bool is_park_in,
                            int &best_segment, int &best_idx);
    void EraseRouting(const int best_segment, const int best_idx, const bool is_park_in, RoutingInfo &routing_info);

private:
    bool checkSegmentPath(const RoutingSegment &segment);

    int routing_fault_ = 0;
    std::vector<int> region_ids_;

    bool has_stiched_point_;
    PathPoint stiched_point_;
    bool is_erase_roads_;
    bool driving_to_parking_;
    bool is_load_ ;
    int is_park_ ;

    gpscom::Gpscom gps_;
};

} // namespace planning
} // namespace zpollo

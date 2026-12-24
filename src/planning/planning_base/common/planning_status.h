
/*!
 * @file planning_status.h
 * @brief 规划中间结果
 * @author HuPeiLin
 * @date 2025-08-04
 * @version 1.0
 * @copyright Copyright (C) 2025 The Zpollo Authors. All Rights Reserved.
 */

#pragma once

namespace zpollo {
namespace planning {

// 绕障来源: 用于区分"决策下发的普通绕障"与"强行超车", 两者底层都是绕障。
enum class DetourSource : int
{
    NONE = 0,        // 无绕障
    DETOUR = 1,      // 决策绕障(停障后绕障 type=3 / 自动绕障)
    OVERTAKING = 2,  // 强行超车(type=8)
};

struct PlanningStatus {
    int ref_index;
    bool has_reference_line;
    std::string path_type;
    std::string obs_id;
    int obs_type;
    int obs_shape = -1;                          // 挡路障碍形状，-1 表示当前无有效障碍物
    double obs_speed = 0.0;                      // 挡路障碍纵向速度，单位 m/s
    double obs_heading = 0.0;                    // 挡路障碍航向，单位度
    int obs_num;
    int original_obs_num;
    double total_elapsed_time;                  // 规划核心线程计算总耗时
    double routing_elapsed_time;                // 规划核心线程路由路径和参考线生成耗时
    double traffic_elapsed_time;                // 规划核心线程交通规则计算总耗时
    double plan_elapsed_time;                   // 规划核心线程实时规划计算总耗时
    std::vector<int> region_ids;
    int detour_source = static_cast<int>(DetourSource::NONE);  // 当前绕障来源
    int current_sub_task_index = -1;            // 正在执行的子任务下标(0基), -1 无
    int finished_sub_task_index = -1;           // 最近完成的子任务下标, 单调只增, -1 尚未完成
};
} // namespace planning
} // namespace zpollo

/*!
 * @file routing_fault.h
 * @brief 全局路由路径生成故障码
 * @author HuPeiLin
 * @date 2026-01-15
 * @version 1.0
 * @copyright Copyright (C) 2026 The Zpollo Authors. All Rights Reserved.
 */

 #pragma once

namespace zpollo {
namespace planning {

enum RoutingFault
{
    NORMAL = 0,                               // 正常
    PROCESS_ERROR = 1,                        // 流程错误，规划失败
    START_POINT_OUTSIDE_BOUNDARY = 2,        // 起点不在边界内
    END_POINT_OUTSIDE_BOUNDARY = 3,          // 终点不在边界内
    POSITION_MOVED = 4,                      // 位置发生移动不规划
    PATH_CONFLICT = 5,                       // 路径冲突
    REGION_PATH_CONFLICT = 6,                // 区域路径冲突，待重发任务
    FILE_FORMAT_ERROR = 7,                   // 文件格式不匹配
    FILE_PATH_TOO_SHORT = 8,                // 文件路点太少
    FILE_NOT_EXIST = 9,                     // 文件不存在
    ADJACENT_SEGMENT_TOO_FAR = 10,          // 相邻路段衔接较远
    VALET_PATH_INVALID = 8,                  // 泊车路径无效
};

} // namespace planning
} // namespace zpollo
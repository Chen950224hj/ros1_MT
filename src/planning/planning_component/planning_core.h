/*!
 * @file planning_core.h
 * @brief 规划核心，主流程
 * @author HuPeiLin
 * @date 2025-07-30
 * @version 1.0
 * @copyright Copyright (C) 2025 The Zpollo Authors. All Rights Reserved.
 */

#pragma once

#include <memory>
#include <thread>
#include <mutex>
#include "../planning_base/common/frame.h"
#include "../planning_base/common/local_view.h"
#include "../global_routing/global_routing.h"
#include "../reference_line/reference_line_provider.h"
#include "../mine_traffic_rule/mine_traffic_rule.h"
#include "../planner/planner_base.h"
#include "../planner/lane_follow_planner.h"
#include "../util/topic_record_processor.h"

namespace zpollo {
namespace planning {

class PlanningCore
{
public:
    PlanningCore();

    bool Init();

    bool Proc(std::shared_ptr<Frame> frame);

    /// 19 锁存期间决策侧需要持续看到 19
    bool IsObstacleStop19HoldActive() const
    {
        return planner_ && planner_->IsObstacleStop19HoldActive();
    }

private:
    std::mutex mutex;
    std::unique_ptr<GlobalRouting> global_routing_;
    std::unique_ptr<ReferenceLineProvider> ref_line_provider_;
    std::unique_ptr<TrafficRule> traffic_rule_manager_;
    std::unique_ptr<PlannerBase> planner_;
    TopicProcessor topic_processer_;
};

} // namespace planning
} // namespace zpollo

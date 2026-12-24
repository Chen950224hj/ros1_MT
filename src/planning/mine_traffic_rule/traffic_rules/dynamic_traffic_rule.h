/*!
 * @file dynamic_traffic_rule.h
 * @brief 动态交通规则处理
 * @author HuPeiLin
 * @date 2025-07-30
 * @version 1.0
 * @copyright Copyright (C) 2025 The Zpollo Authors. All Rights Reserved.
 */

#pragma once

#include <memory>
#include <string>
#include "../mine_traffic_rule.h"
#include "common/ActiveCommand.h"
#include "../planner/planner_include/path/path_matcher.h"


namespace zpollo {
namespace planning {
using common::ActiveCommand;

class DynamicTrafficRule : public TrafficRule
{
    public:
        DynamicTrafficRule() = default;

        virtual ~DynamicTrafficRule() = default;

        bool ApplyRule(std::shared_ptr<Frame>& frame) override;

        void Reset() override {}

    private:
        ActiveCommand command_;
        double normalizeYawToRadian(double yaw);
        int current_gear;
        int next_gear;
        int gear_trigger;
};

}  // namespace planning
}  // namespace zpollo

/*!
 * @file mine_traffic_rule.h
 * @brief 矿区交通规则处理
 * @author HuPeiLin
 * @date 2025-07-30
 * @version 1.0
 * @copyright Copyright (C) 2025 The Zpollo Authors. All Rights Reserved.
 */

#pragma once

#include <memory>
#include <string>
#include "../planning_base/common/frame.h"

namespace zpollo {
namespace planning {

class TrafficRule
{
    public:
        virtual ~TrafficRule() = default;

        virtual bool ApplyRule(std::shared_ptr<Frame>& frame) = 0;

        virtual void Reset() = 0;

    // protected:
    //     std::string name_;
};

}  // namespace planning
}  // namespace zpollo

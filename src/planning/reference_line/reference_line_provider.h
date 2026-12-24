/*!
 * @file reference_line_provider.h
 * @brief 参考线提供器
 * @author HuPeiLin
 * @date 2025-07-23
 * @version 1.0
 * @copyright Copyright (C) 2025 The Zpollo Authors. All Rights Reserved.
 */

#pragma once
// #include "../planning_base/common/frame.h"
// #include "reference_line_processor.h"
#include "../planning_base/common/routing_info.h"
#include "../planner/planner_include/ReferenceLine/reference_line.h"
#include "../planner/planner_include/ReferenceLine/reference_point.h"
#include "../planner/planner_include/path/path_matcher.h"
#include "ReferenceLine_Split.h"
#include "smooth_speed_profile.h"

// #include "reference_line_binder.h"
// #include "reference_line_info.h"
// #include "speed_limit_generator.h"
// #include "path_type_generator.h"
// #include "narrow_section_generator.h"

// #include "reference_line.h"
#include "path_points.h"

namespace zpollo
{
    namespace planning
    {

        class ReferenceLineProvider
        {
        public:
            ReferenceLineProvider() = default;

            std::vector<std::shared_ptr<ReferenceLine>> GetReferenceLineInfo(const std::vector<RoutingInfo> &routings);

            bool GenerateReferenceLine(const RoutingInfo &routing,
                                       std::vector<ReferencePoint> &reference_points,
                                       std::vector<double> &accumulated_s_nums,
                                       std::vector<double> &kappas,
                                       std::vector<double> &dkappas);

        private:
            int direction;
            
            // 从全局路由路径生成参考线
            // std::pair<std::vector<double>, std::vector<double>> &reference_path);

            // 全局速度生成
            SpeedConfig speed_config_;
            SmoothSpeedProfile smooth_speed_profile_;

            // 限速表生成器
            // SpeedLimitGenerator speed_limit_generator_;

            // 路径类型生成器
            // PathTypeGenerator path_type_generator_;

            // 窄路段信息生成器
            // NarrowSectionGenerator narrow_section_generator_;
        private:
            //  ReferenceLine_Split Rs;
        };

    } // namespace planning
} // namespace zpollo


/*!
 * @file frame.h
 * @brief 规划周期的全状态管理中心，整合原始输入、中间结果及输出
 * @author HuPeiLin
 * @date 2025-07-30
 * @version 1.0
 * @copyright Copyright (C) 2025 The Zpollo Authors. All Rights Reserved.
 */

#pragma once

#include <ros/ros.h>
#include <memory>
#include "gpscom/Gpscom.h"
#include "cansensor/chassis_state.h"
#include "common/TriggerDes2PlanTask.h"
#include "common/TriggerDes2PlanCommand.h"
#include "common/TriggerDes2PlanParam.h"
#include "common/Mqtt2Planning.h"
//  #include "common/DynamicObjectArray.h"

#include "common/Planning2Decision.h"
#include "common/Planning2Control.h"
#include "common/Planning2Mqtt.h"
#include "common/Planning2Monitor.h"
#include "vehicle_plan/Plan_2_ctrl.h"

#include "../../planner/planner_include/Lattice_planner/PlanningTarget.h"
#include "../../planner/planner_include/ReferenceLine/reference_line.h"
// #include "../../reference_line/reference_line_info.h"
#include "routing_info.h"
#include "planning_status.h"
#include "../../planner/planner_include/common/Configs.h"

namespace zpollo
{
    namespace planning
    {

        struct Frame
        {
            // 时间戳
            ros::Time timestamp;

            // 组合导航
            gpscom::Gpscom localization;
            // std::shared_ptr<gpscom::Gpscom> localization;
            // 底盘
            cansensor::chassis_state chassis;
            // std::shared_ptr<cansensor::chassis_state> chassis;

            // 环境感知
            // PredictionObstacles prediction_obstacles;
            // PerceptionObstacles perception_obstacles;

            // 规划任务
            common::TriggerDes2PlanTask current_task;
            common::TriggerDes2PlanCommand current_command;
            common::TriggerDes2PlanParam current_param;
            common::Mqtt2Planning current_cooperation;
            bool has_new_task = false;
            bool has_new_command = false;
            bool is_record_task = false;
            // std::shared_ptr<common::TriggerDes2PlanTask> current_task;
            // std::shared_ptr<common::TriggerDes2PlanCommand> current_command;
            // std::shared_ptr<common::Mqtt2Planning> current_cooperation;

            // 参考线系统
            std::vector<std::shared_ptr<ReferenceLine>> reference_lines;
            std::shared_ptr<ReferenceLine> current_reference_line;

            // 全局路由路径
            std::vector<RoutingInfo> routing_infos;

            // 输出
            vehicle_plan::Plan_2_ctrl trajectory_info;
            common::Planning2Decision des_status_info;
            common::Planning2Mqtt mqtt_status_info;
            // std::shared_ptr<common::Planning2Control> trajectory_info;
            // std::shared_ptr<common::Planning2Decision> des_status_info;
            // std::shared_ptr<common::Planning2Mqtt> mqtt_status_info;
            // ADCTrajectory trajectory;
            PlanningStatus planning_status;

            // 规划目标
            PlanningTarget planning_target;

            // 配置参数
            // Param_Configs config;
        };
    } // namespace planning
} // namespace zpollo

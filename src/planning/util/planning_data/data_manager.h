/*!
 * @file data_manager.h
 * @brief DataManager 
 * @author HuPeiLin
 * @date 2025-09-02
 * @version 1.0
 * @copyright Copyright (C) 2025 The Zpollo Authors. All Rights Reserved.
 */

#pragma once

#include <filesystem>
#include "../../planning_base/common/frame.h"
#include "../../planning_base/common/log_info.h"

namespace zpollo {
namespace planning {

class DataManager {
public:
    DataManager() = default;
    ~DataManager() = default;

    // 更新日志数据
    void update_log_data(const std::shared_ptr<Frame>& frame,
                         DataRecord* data_record);

    // 更新监控数据
    void update_monitor_data(const DataRecord& data_record,
                             common::Planning2Monitor* monitor_msg);
    
    // 输入信息
    void get_localization_data(const gpscom::Gpscom& msg);

    void get_chassis_data(const cansensor::chassis_state& msg);

    void get_task_data(const common::TriggerDes2PlanTask& msg);

    void get_cmd_data(const common::TriggerDes2PlanCommand& msg);

    void get_param_data(const common::TriggerDes2PlanParam& msg);

    void get_mqtt_data(const common::Mqtt2Planning& msg);

    // 输出信息
    void get_trajectory_data(const vehicle_plan::Plan_2_ctrl& trajectory);

    void get_des_status_data(const common::Planning2Decision& des_status);

    void get_mqtt_status_data(const common::Planning2Mqtt& mqtt_status);

    // 中间信息
    void get_middle_data(const PlanningStatus& planning_status);

private:
    DataRecord data_record_;
    common::Planning2Monitor monitor_msg_;
};

}  // namespace planning
}  // namespace zpollo

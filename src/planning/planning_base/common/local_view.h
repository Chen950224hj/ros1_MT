/*!
 * @file local_view.h
 * @brief LocalView contains all necessary data as planning input
 * @author HuPeiLin
 * @date 2025-07-30
 * @version 1.0
 * @copyright Copyright (C) 2025 The Zpollo Authors. All Rights Reserved.
 */

 #pragma once

 #include <memory>
  
 #include "common/TriggerDes2PlanTask.h"
 #include "common/TriggerDes2PlanCommand.h"
 #include "common/Mqtt2Planning.h"
//  #include "common/DynamicObjectArray.h"
 #include "gpscom/Gpscom.h"
 #include "cansensor/chassis_state.h"
 
namespace zpollo {
namespace planning {
 
struct LocalView {
    std::shared_ptr<common::TriggerDes2PlanTask> current_task;
    std::shared_ptr<common::TriggerDes2PlanCommand> current_command;
    std::shared_ptr<common::Mqtt2Planning> current_mqtt;

    std::shared_ptr<cansensor::chassis_state> chassis;
    std::shared_ptr<gpscom::Gpscom> localization;
};
 
}  // namespace planning
}  // namespace zpollo
 
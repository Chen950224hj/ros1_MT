#include "scenario_manager.h"

ScenarioManager::ScenarioManager() {
    // 默认设置为车道跟随场景
    current_type_ = LANE_FOLLOW;
    current_scenario_ = std::make_unique<LaneFollowScenario>();
}

void ScenarioManager::UpdateScenario(std::shared_ptr<Frame> frame) {
    ScenarioType new_type = DetermineScenarioType(*frame);
    
    // 场景切换处理
    if (new_type != current_type_) {
        ROS_INFO("Switching scenario from %d to %d", current_type_, new_type);
        
        switch(new_type) {
            case LANE_FOLLOW:
                current_scenario_ = std::make_unique<LaneFollowScenario>();
                break;
            case VALET_PARKING:
                current_scenario_ = std::make_unique<ValetParkingScenario>();
                break;
            case EMERGENCY_PULL_OVER:
                current_scenario_ = std::make_unique<EmergencyPullOverScenario>();
                break;
            default:
                ROS_ERROR("Unknown scenario type: %d", new_type);
                return;
        }
        current_type_ = new_type;
    }
}

ScenarioType ScenarioManager::DetermineScenarioType(const Frame& frame) const {
    // 根据frame内容确定当前场景
    if (frame.current_task.TaskType == TaskType::VALET_PARKING) 
        return VALET_PARKING;
    
    if (frame.has_emergency) 
        return EMERGENCY_PULL_OVER;
    
    return LANE_FOLLOW;
}
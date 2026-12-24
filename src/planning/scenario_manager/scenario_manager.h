#pragma once
#include "scenario_interface.h"
#include "lane_follow_scenario.h"
#include "valet_parking_scenario.h"

enum ScenarioType {
    LANE_FOLLOW,      // 车道跟随
    VALET_PARKING,    // 自主泊车
    EMERGENCY_PULL_OVER // 紧急靠边
};

class ScenarioManager {
public:
    ScenarioManager();
    
    void UpdateScenario(std::shared_ptr<Frame> frame);
    ScenarioInterface* GetCurrentScenario() const { return current_scenario_.get(); }
    
private:
    ScenarioType current_type_ = LANE_FOLLOW;
    std::unique_ptr<ScenarioInterface> current_scenario_;
    
    ScenarioType DetermineScenarioType(const Frame& frame) const;
};
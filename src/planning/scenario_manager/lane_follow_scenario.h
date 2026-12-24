#pragma once
#include "scenario_interface.h"
#include "planner/lane_follow_planner.h"
#include "trajectory_generator/lattice_trajectory_generator.h"

class LaneFollowScenario : public ScenarioInterface {
public:
    bool Process(std::shared_ptr<Frame> frame) override;
    
private:
    LaneFollowPlanner planner_;
    LatticeTrajectoryGenerator trajectory_generator_;
};
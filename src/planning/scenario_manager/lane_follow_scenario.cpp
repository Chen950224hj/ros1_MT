#include "lane_follow_scenario.h"

bool LaneFollowScenario::Process(std::shared_ptr<Frame> frame) {
    // 1. 执行规划
    if (!planner_.PlanOnReferenceLine(frame)) {
        ROS_ERROR("Lane follow planning failed");
        return false;
    }
    
    // 2. 生成轨迹
    return trajectory_generator_.GenerateTrajectory(frame);
}
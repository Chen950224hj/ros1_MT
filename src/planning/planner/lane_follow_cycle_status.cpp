/*!
 * @file lane_follow_cycle_status.cpp
 * @brief LaneFollow 周期状态候选与统一仲裁实现
 */

#include "lane_follow_cycle_status.h"

#include <algorithm>
#include <sstream>
#include <utility>

#include "planner_include/planner_result.h"

namespace zpollo {
namespace planning {
namespace {

// 与当前现场行为保持一致：明确起点问题优先，其余状态按决策侧响应顺序排列。
int StatusPriority(int status)
{
    switch (status) {
    case PLANNER_START_YAW_TOO_FAR:
    case PLANNER_START_TOO_FAR:
        return 100;
    case PLANNER_OBSTACLE_STOP_NEED_DETOUR:
    case PLANNER_MQTT_OBSTACLE_STOP:
        return 90;
    case PLANNER_DETOUR_NOT_ENOUGH:
        return 86;
    case PLANNER_OVERTAKE_NOT_ENOUGH:
        return 85;
    case EGO_OFF_LINE:
        return 81;
    case PLANNER_PARKING_LATERAL_ERROR:
        return 80;
    case PLANNER_LATERAL_NO_SOLUTION:
        return 71;
    case PLANNER_LONGITUDINAL_NO_SOLUTION:
        return 70;
    default:
        // 外部入口写入的未知状态仍需保留，避免吞掉上层故障。
        return status == PLANNER_SUCCESS ? 0 : 75;
    }
}

bool IsPersistentAcrossCycle(int status)
{
    return status == PLANNER_OBSTACLE_STOP_NEED_DETOUR ||
           status == PLANNER_MQTT_OBSTACLE_STOP ||
           status == PLANNER_DETOUR_NOT_ENOUGH ||
           status == PLANNER_OVERTAKE_NOT_ENOUGH;
}

}  // namespace

const char *PlannerFaultSourceName(PlannerFaultSource source)
{
    switch (source) {
    case PlannerFaultSource::kIngress: return "ingress";
    case PlannerFaultSource::kSolver: return "solver";
    case PlannerFaultSource::kOvertakeSpaceInsufficient: return "overtake.space_not_enough";
    case PlannerFaultSource::kDetourSpaceInsufficient: return "detour.space_not_enough";
    case PlannerFaultSource::kNoLatticeObstacle: return "no_lattice.obstacle";
    case PlannerFaultSource::kNoLatticeOvertake: return "no_lattice.overtake";
    case PlannerFaultSource::kNoLatticeDetour: return "no_lattice.detour";
    case PlannerFaultSource::kNoLatticeParkingLateral: return "no_lattice.parking_lateral";
    case PlannerFaultSource::kNoLatticeOffLane: return "no_lattice.off_lane";
    case PlannerFaultSource::kNoLatticeLongitudinal: return "no_lattice.longitudinal";
    case PlannerFaultSource::kMissionReached: return "mission.reached";
    case PlannerFaultSource::kFallbackObstacle: return "fallback.obstacle";
    case PlannerFaultSource::kFallbackDetour: return "fallback.detour";
    case PlannerFaultSource::kParkingLateral: return "parking.lateral";
    case PlannerFaultSource::kParkingObstacle: return "parking.obstacle";
    case PlannerFaultSource::kSafetyParking: return "safety.parking";
    case PlannerFaultSource::kSafetyOffLane: return "safety.off_lane";
    case PlannerFaultSource::kGateAbnormalVelocity: return "gate.abnormal_velocity";
    case PlannerFaultSource::kTrackingObstacle: return "tracking.obstacle";
    case PlannerFaultSource::kGateReleased: return "gate.release_obstacle";
    case PlannerFaultSource::kGateTracking: return "gate.tracking_allowed";
    case PlannerFaultSource::kFrenetStartYaw: return "frenet.start_yaw";
    case PlannerFaultSource::kFinalParkingLateralCleared: return "final.parking_cleared";
    case PlannerFaultSource::kFinalGoalReached: return "final.goal_reached";
    case PlannerFaultSource::kFinalOvertakeNoSolution: return "final.overtake_no_solution";
    case PlannerFaultSource::kFinalDetourNoSolution: return "final.detour_no_solution";
    case PlannerFaultSource::kFinalObstacleRequired: return "final.obstacle_required";
    case PlannerFaultSource::kFinalMqttObstacle: return "final.mqtt_obstacle";
    }
    return "unknown";
}

void LaneFollowCycleStatus::Begin(int inherited_status)
{
    candidates_.clear();
    last_clear_source_.reset();
    sequence_ = 0;

    // 仅延续必须等待决策响应的停车/绕障状态。15/16/18/21/22 等瞬时故障
    // 必须由本周期事实重新产生，避免旧故障在无规划周期中无限保留。
    if (IsPersistentAcrossCycle(inherited_status)) {
        Observe(inherited_status, PlannerFaultSource::kIngress);
    }
}

LaneFollowCycleStatus::Candidate *LaneFollowCycleStatus::FindCandidate(int status)
{
    auto it = std::find_if(candidates_.begin(), candidates_.end(),
                           [status](const Candidate &candidate) {
                               return candidate.status == status;
                           });
    return it == candidates_.end() ? nullptr : &(*it);
}

const LaneFollowCycleStatus::Candidate *LaneFollowCycleStatus::FindCandidate(
    int status) const
{
    auto it = std::find_if(candidates_.begin(), candidates_.end(),
                           [status](const Candidate &candidate) {
                               return candidate.status == status;
                           });
    return it == candidates_.end() ? nullptr : &(*it);
}

void LaneFollowCycleStatus::Observe(int status, PlannerFaultSource source)
{
    if (status == PLANNER_SUCCESS) {
        ClearAll();
        last_clear_source_ = source;
        return;
    }

    const std::uint64_t current_sequence = ++sequence_;
    Candidate *candidate = FindCandidate(status);
    if (candidate == nullptr) {
        Candidate created;
        created.status = status;
        created.priority = StatusPriority(status);
        created.last_sequence = current_sequence;
        created.sources.push_back(source);
        candidates_.push_back(std::move(created));
        return;
    }

    candidate->last_sequence = current_sequence;
    if (std::find(candidate->sources.begin(), candidate->sources.end(), source) ==
        candidate->sources.end()) {
        candidate->sources.push_back(source);
    }
}

void LaneFollowCycleStatus::ObserveSolverStatus(int status)
{
    // 0 是求解器工作区的默认值，不代表本周期主动清除了其他规划条件。
    if (status != PLANNER_SUCCESS) {
        Observe(status, PlannerFaultSource::kSolver);
    }
}

void LaneFollowCycleStatus::ClearStatus(int status)
{
    candidates_.erase(
        std::remove_if(candidates_.begin(), candidates_.end(),
                       [status](const Candidate &candidate) {
                           return candidate.status == status;
                       }),
        candidates_.end());
}

void LaneFollowCycleStatus::ClearObstacleStop()
{
    ClearStatus(PLANNER_OBSTACLE_STOP_NEED_DETOUR);
    ClearStatus(PLANNER_MQTT_OBSTACLE_STOP);
}

void LaneFollowCycleStatus::ClearAll()
{
    candidates_.clear();
}

bool LaneFollowCycleStatus::HasStatus(int status) const
{
    return FindCandidate(status) != nullptr;
}

const LaneFollowCycleStatus::Candidate *LaneFollowCycleStatus::Winner() const
{
    const Candidate *winner = nullptr;
    for (const auto &candidate : candidates_) {
        if (winner == nullptr ||
            candidate.priority > winner->priority ||
            (candidate.priority == winner->priority &&
             candidate.last_sequence > winner->last_sequence)) {
            winner = &candidate;
        }
    }
    return winner;
}

int LaneFollowCycleStatus::EffectiveStatus() const
{
    const Candidate *winner = Winner();
    return winner == nullptr ? PLANNER_SUCCESS : winner->status;
}

std::string LaneFollowCycleStatus::WinnerSourcesText() const
{
    const Candidate *winner = Winner();
    if (winner == nullptr) {
        return last_clear_source_.has_value()
                   ? std::string(PlannerFaultSourceName(*last_clear_source_)) +
                         "(cleared)"
                   : "none";
    }

    std::ostringstream result;
    for (std::size_t i = 0; i < winner->sources.size(); ++i) {
        if (i != 0) {
            result << '+';
        }
        result << PlannerFaultSourceName(winner->sources[i]);
    }
    return result.str();
}

std::string LaneFollowCycleStatus::CandidateSummaryText() const
{
    if (candidates_.empty()) {
        return "none";
    }

    std::ostringstream result;
    for (std::size_t i = 0; i < candidates_.size(); ++i) {
        if (i != 0) {
            result << ';';
        }
        const Candidate &candidate = candidates_[i];
        result << candidate.status << ':';
        for (std::size_t source_index = 0;
             source_index < candidate.sources.size(); ++source_index) {
            if (source_index != 0) {
                result << '+';
            }
            result << PlannerFaultSourceName(candidate.sources[source_index]);
        }
    }
    return result.str();
}

}  // namespace planning
}  // namespace zpollo

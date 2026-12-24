/*!
 * @file lane_follow_cycle_status.h
 * @brief LaneFollow 周期状态候选与统一仲裁
 */

#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace zpollo {
namespace planning {

/*!
 * @brief 状态产生位置。仅用于诊断，不参与状态相等判断。
 */
enum class PlannerFaultSource : std::uint8_t {
    kIngress,
    kSolver,
    kOvertakeSpaceInsufficient,
    kDetourSpaceInsufficient,
    kNoLatticeObstacle,
    kNoLatticeOvertake,
    kNoLatticeDetour,
    kNoLatticeParkingLateral,
    kNoLatticeOffLane,
    kNoLatticeLongitudinal,
    kMissionReached,
    kFallbackObstacle,
    kFallbackDetour,
    kParkingLateral,
    kParkingObstacle,
    kSafetyParking,
    kSafetyOffLane,
    kGateAbnormalVelocity,
    kTrackingObstacle,
    kGateReleased,
    kGateTracking,
    kFrenetStartYaw,
    kFinalParkingLateralCleared,
    kFinalGoalReached,
    kFinalOvertakeNoSolution,
    kFinalDetourNoSolution,
    kFinalObstacleRequired,
    kFinalMqttObstacle,
};

const char *PlannerFaultSourceName(PlannerFaultSource source);

/*!
 * @brief 一次规划周期内的协议状态候选集合。
 *
 * 调用方只报告"某处产生了某状态"，最终状态由固定优先级仲裁：
 *   START(11/18) > OBSTACLE(19/6) > DETOUR(24/27) > SAFETY(21/22) > SOLVER(15/16)
 *
 * 同一状态码被多个阶段发现时只保留一个候选，并记录全部来源。跨周期仅沿用
 * 19/6/24/27 这类需要等待决策响应的保持状态，瞬时故障在下一周期重新计算。
 */
class LaneFollowCycleStatus {
public:
    void Begin(int inherited_status);

    void Observe(int status, PlannerFaultSource source);
    void ObserveSolverStatus(int status);
    void ClearStatus(int status);
    void ClearObstacleStop();
    void ClearAll();

    bool HasStatus(int status) const;
    int EffectiveStatus() const;
    std::string WinnerSourcesText() const;
    std::string CandidateSummaryText() const;

private:
    struct Candidate {
        int status = 0;
        int priority = 0;
        std::uint64_t last_sequence = 0;
        std::vector<PlannerFaultSource> sources;
    };

    Candidate *FindCandidate(int status);
    const Candidate *FindCandidate(int status) const;
    const Candidate *Winner() const;

    std::vector<Candidate> candidates_;
    std::optional<PlannerFaultSource> last_clear_source_;
    std::uint64_t sequence_ = 0;
};

}  // namespace planning
}  // namespace zpollo

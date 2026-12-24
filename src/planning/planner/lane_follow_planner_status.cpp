/*!
 * @file lane_follow_planner_status.cpp
 * @brief LaneFollow 周期诊断、状态映射和最终提交
 */

#include "lane_follow_planner.h"

#include <chrono>
#include <ctime>
#include <iomanip>
#include <iostream>

namespace zpollo {
namespace planning {

void LaneFollowPlanner::SetCycleOutcome(CycleOutcomeReason reason,
                                        const std::string &why,
                                        bool published)
{
    // published=true 时置位；false 不清除已有发布标记（允许先 publish 再改 reason）。
    if (published)
    {
        cycle_outcome_.published = true;
    }
    cycle_outcome_.reason = reason;
    cycle_outcome_.why = why;
    cycle_outcome_.plan_mode = plan_2ctrl_msg.plan_mode;
    cycle_outcome_.trajectory_first_v = plan_2ctrl_msg.v;
    cycle_outcome_.ego_v = vehicle_state.v;
    cycle_outcome_.cruise_v = cycle_cruise_speed_;
    cycle_outcome_.gear = gear;
    cycle_outcome_.gear_trigger = gear_trigger;
    cycle_outcome_.ref_dir = reference_direction;
    cycle_outcome_.ego_running = ego_is_running;
    cycle_outcome_.goal_dis = global_result.goal_dis;
    cycle_outcome_.stop_dis = global_result.stop_dis;
    cycle_outcome_.plan_s = global_result.plan_s;
    cycle_outcome_.status = cycle_status_.EffectiveStatus();
    cycle_outcome_.gps = gps_status;
    cycle_outcome_.use_planner = use_what_planner;
    cycle_outcome_.best_path_size = best_path.size();
}

void LaneFollowPlanner::MarkCtrlPublished()
{
    cycle_outcome_.published = true;
}

const char *LaneFollowPlanner::CyclePhaseName(CyclePhase phase)
{
    switch (phase)
    {
    case CyclePhase::kIdle: return "Idle";
    case CyclePhase::kPrepared: return "Prepared";
    case CyclePhase::kSuppressed: return "Suppressed";
    case CyclePhase::kPlanning: return "Planning";
    case CyclePhase::kPublishing: return "Publishing";
    case CyclePhase::kFallback: return "Fallback";
    }
    return "Unknown";
}

void LaneFollowPlanner::BeginCycle(int inherited_status)
{
    // 周期诊断必须从空快照开始，避免未发布分支沿用上一拍的 reason/plan_mode。
    cycle_outcome_ = CycleOutcome{};
    cycle_state_ = CycleState{};
    cycle_state_.phase = CyclePhase::kPrepared;
    cycle_is_overtaking_ = false;
    cycle_status_.Begin(inherited_status);
    // Lattice 旧接口通过全局状态返回求解结果；这里只提供本周期求解种子。
    // 规划器内部判断统一读 cycle_status_，不再依赖这个共享变量。
    SyncSolverStatus();
}

void LaneFollowPlanner::SetCyclePhase(CyclePhase phase)
{
    cycle_state_.phase = phase;
}

void LaneFollowPlanner::ReportPlannerStatus(int status, PlannerFaultSource source)
{
    cycle_status_.Observe(status, source);
    // Lattice/QP 旧接口仍在同一周期内读取 global_result，因此把仲裁结果同步为
    // 求解工作区状态；规划器自身的所有判断和最终 Frame 输出只读 cycle_status_。
    SyncSolverStatus();
}

void LaneFollowPlanner::ClearPlannerStatus(int status)
{
    cycle_status_.ClearStatus(status);
    SyncSolverStatus();
}

void LaneFollowPlanner::ClearPlannerObstacleStatus()
{
    cycle_status_.ClearObstacleStop();
    SyncSolverStatus();
}

void LaneFollowPlanner::SyncSolverStatus()
{
    global_result.planner_status = cycle_status_.EffectiveStatus();
}

void LaneFollowPlanner::ResolveFinalPlannerStatus()
{
    const int status = cycle_status_.EffectiveStatus();
    const bool reached_goal =
        global_result.goal_dis <= Config_.FLAGS_goal_reached_threshold;
    // 求解器无解类状态：对决策侧应收敛为协议故障（19/24），而不是停留在
    // 内部求解码。含纵向无解(16)：近障硬过滤把 Stopping/Cruise 滤空时常见。
    // EGO_TYPE_UNKNOWN：历史兜底（初始/未赋值），在 obs_mode 下同样按需绕障对外。
    const bool unresolved = status == EGO_TYPE_UNKNOWN ||
                            status == PLANNER_LATERAL_NO_SOLUTION ||
                            status == PLANNER_LONGITUDINAL_NO_SOLUTION;

    int resolved_status = status;
    PlannerFaultSource source = PlannerFaultSource::kFinalGoalReached;
    // 优先级：终点成功 → 已开绕障仍无解(24) → 障碍停车需绕障(19)。
    // 不覆盖 START_TOO_FAR / 越界等更明确的故障（它们不在 unresolved 集合内）。
    if (Config_.FLAGS_plan_mode && reached_goal &&
        status == PLANNER_PARKING_LATERAL_ERROR)
    {
        resolved_status = PLANNER_SUCCESS;
        source = PlannerFaultSource::kFinalParkingLateralCleared;
    }
    else if (status == EGO_TYPE_UNKNOWN && reached_goal)
    {
        resolved_status = PLANNER_SUCCESS;
        source = PlannerFaultSource::kFinalGoalReached;
    }
    else if (unresolved && Config_.FLAGS_enable_detour)
    {
        // 超车/绕障共用底层，但对外故障码分开：27 超车不足 / 24 绕障不足。
        resolved_status = cycle_is_overtaking_ ? PLANNER_OVERTAKE_NOT_ENOUGH
                                               : PLANNER_DETOUR_NOT_ENOUGH;
        source = cycle_is_overtaking_
                     ? PlannerFaultSource::kFinalOvertakeNoSolution
                     : PlannerFaultSource::kFinalDetourNoSolution;
    }
    else if (LP.get_obs_mode() && unresolved)
    {
        resolved_status = PLANNER_OBSTACLE_STOP_NEED_DETOUR;
        source = PlannerFaultSource::kFinalObstacleRequired;
    }

    // MQTT 障碍停车是“需绕障停车”的协议细分，仅泊车模式下转换状态码。
    if (Config_.FLAGS_plan_mode &&
        resolved_status == PLANNER_OBSTACLE_STOP_NEED_DETOUR &&
        global_result.obs_id.find("mqtt") != std::string::npos)
    {
        resolved_status = PLANNER_MQTT_OBSTACLE_STOP;
        source = PlannerFaultSource::kFinalMqttObstacle;
    }

    if (resolved_status != status)
    {
        ReportPlannerStatus(resolved_status, source);
    }
}

void LaneFollowPlanner::CommitPlannerStatus(std::shared_ptr<Frame> frame)
{
    // 规划器唯一的状态落盘点。global_result 供内部快照，Frame 供决策侧读取，
    // 两者必须使用同一个仲裁结果。
    const int final_status = cycle_status_.EffectiveStatus();
    global_result.planner_status = final_status;
    frame->des_status_info.primary_fault = final_status;
}

void LaneFollowPlanner::LogCycleOutcome() const
{
    // 未启动任务（task_status=0）且未挂挡时的 Stop() 是常态空转，
    // 不打印 [OUTCOME]，避免无任务时刷屏；有任务/有挡/已发布时照常打印。
    if (cycle_outcome_.reason == CycleOutcomeReason::kStopApi &&
        cycle_outcome_.gear == 0 &&
        cycle_outcome_.task_status == 0 &&
        !cycle_outcome_.published)
    {
        return;
    }

    const auto reason = cycle_outcome_.reason;
    const auto now = std::chrono::system_clock::now();
    const std::time_t now_time_t = std::chrono::system_clock::to_time_t(now);
    const std::tm now_tm = *std::localtime(&now_time_t);
    std::cout << "[" << std::put_time(&now_tm, "%Y-%m-%d %H:%M:%S") << "]"
              << " [" << scenario_type_ << "][OUTCOME]"
              << " symptom=" << CycleSymptomName(reason)
              << " reason=" << CycleOutcomeReasonName(reason)
              << " published=" << (cycle_outcome_.published ? 1 : 0)
              << " plan_mode=" << cycle_outcome_.plan_mode
              << " ego_v=" << cycle_outcome_.ego_v
              << " trajectory_first_v=" << cycle_outcome_.trajectory_first_v
              << " cruise_v=" << cycle_outcome_.cruise_v
              << " gear=" << cycle_outcome_.gear
              << " gear_trigger=" << cycle_outcome_.gear_trigger
              << " ref_dir=" << cycle_outcome_.ref_dir
              << " ego_running=" << cycle_outcome_.ego_running
              << " goal_dis=" << cycle_outcome_.goal_dis
              << " stop_dis=" << cycle_outcome_.stop_dis
              << " plan_s=" << cycle_outcome_.plan_s
              << " status=" << cycle_outcome_.status
              << " status_sources=" << cycle_status_.WinnerSourcesText()
              << " status_candidates=" << cycle_status_.CandidateSummaryText()
              << " gps=" << cycle_outcome_.gps
              << " use_planner=" << cycle_outcome_.use_planner
              << " path_n=" << cycle_outcome_.best_path_size
              << " task_status=" << cycle_outcome_.task_status
              << " phase=" << CyclePhaseName(cycle_state_.phase);
    if (!cycle_outcome_.why.empty())
    {
        std::cout << " | why=" << cycle_outcome_.why;
    }
    std::cout << std::endl;
}

}  // namespace planning
}  // namespace zpollo
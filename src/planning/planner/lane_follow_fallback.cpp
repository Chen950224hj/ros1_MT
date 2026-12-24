/*!
 * @file lane_follow_fallback.cpp
 * @brief LaneFollow 无解诊断、切段与任务完成
 */

#include "lane_follow_planner.h"

#include <cmath>
#include <iostream>

namespace zpollo {
namespace planning {

void LaneFollowPlanner::HandleInvalidOrShortTrajectory(std::shared_ptr<Frame> frame)
{
    // 无解：点数过少 → 102 + 切段/需绕障。残缺路径不能交给控制。
    ego_is_running = false;
    global_result.plan_s = kInvalidTrajectoryPlanS;
    PublishMinimalTrajectory(frame, kFrameTagInvalidOrShort,
                             "InvalidOrShort→MinimalClosedLoop", true);
    UpdateSegmentOrDetourAfterFallback(frame, FallbackSegmentPolicy::kInvalidOrShort);
    SetCycleOutcome(
        CycleOutcomeReason::kInvalidOrShortTraj,
        std::string("best_path.size=") + std::to_string(best_path.size()) +
            " < min=" + std::to_string(kMinValidTrajectoryPoints));
}

void LaneFollowPlanner::ReportNoLatticeFault(const TrajectoryPublishInput &input)
{
    const int st = cycle_status_.EffectiveStatus();
    // 起点类/已明确绕障不足：不覆盖
    if (st == PLANNER_START_TOO_FAR || st == PLANNER_START_YAW_TOO_FAR ||
        st == PLANNER_DETOUR_NOT_ENOUGH || st == PLANNER_OVERTAKE_NOT_ENOUGH)
    {
        return;
    }

    // 1) 障碍停车需绕障（含 MQTT 细分留给 Finalize）
    if (LP.get_obs_mode() && !Config_.FLAGS_enable_detour)
    {
        ReportPlannerStatus(PLANNER_OBSTACLE_STOP_NEED_DETOUR,
                            PlannerFaultSource::kNoLatticeObstacle);
        return;
    }

    // 2) 已开绕障仍无轨迹
    if (Config_.FLAGS_enable_detour)
    {
        if (cycle_is_overtaking_)
        {
            ReportPlannerStatus(PLANNER_OVERTAKE_NOT_ENOUGH,
                                PlannerFaultSource::kNoLatticeOvertake);
        }
        else
        {
            ReportPlannerStatus(PLANNER_DETOUR_NOT_ENOUGH,
                                PlannerFaultSource::kNoLatticeDetour);
        }
        return;
    }

    // 3) 越界或相对参考线横偏过大（比纯求解码更可操作）
    const double abs_d = std::abs(input.actual_init_d[0]);
    const bool off_ref =
        (input.judge_boundary.first || abs_d > kDrivingLateralOffRefLimit);
    if (off_ref)
    {
        if (Config_.FLAGS_plan_mode)
        {
            ReportPlannerStatus(PLANNER_PARKING_LATERAL_ERROR,
                                PlannerFaultSource::kNoLatticeParkingLateral);
        }
        else
        {
            ReportPlannerStatus(EGO_OFF_LINE,
                                PlannerFaultSource::kNoLatticeOffLane);
        }
        return;
    }

    // 4) Lattice/评价器已打的 15/16 保留
    if (st == PLANNER_LATERAL_NO_SOLUTION ||
        st == PLANNER_LONGITUDINAL_NO_SOLUTION)
    {
        if (Config_.FLAGS_plan_mode)
        {
            // 泊车贴点采不出轨迹属正常收尾，不向决策保留求解无解码。
            ClearPlannerStatus(PLANNER_LATERAL_NO_SOLUTION);
            ClearPlannerStatus(PLANNER_LONGITUDINAL_NO_SOLUTION);
        }
        return;
    }

    // 5) 默认纵向无解（有 lat 无组合、或未分类空轨迹）
    if (!Config_.FLAGS_plan_mode)
    {
        ReportPlannerStatus(PLANNER_LONGITUDINAL_NO_SOLUTION,
                            PlannerFaultSource::kNoLatticeLongitudinal);
    }
}

LaneFollowPlanner::MissionTransition LaneFollowPlanner::EvaluateMissionTransition(
    const std::shared_ptr<Frame> &frame, FallbackSegmentPolicy policy)
{
    MissionTransition transition;
    if (accumulated_s.empty())
    {
        // 近终点仍无拼接累计 s：切段/完成都无从评估，打印后返回。
        if (global_result.goal_dis < kMissionDiagNearGoalDis)
        {
            std::cout << "[mission.transition] accumulated_s.empty"
                      << " goal_dis=" << global_result.goal_dis << std::endl;
        }
        return transition;
    }

    // 到达判定只保留两条“车身基准”：停点与线尾一致（stop_point_to_end）、
    // 真实车态到线尾距离达标（goal_dis，负值=已越过终点，同样判到达）。
    // 原“拼接起点到停点距离”窗口（planning_start_to_stop ∈ [-0.2, 1.0]）在两条
    // 基准同时成立时必然满足，且会误伤“起点即终点/越过终点”场景（负值超限不判到达），
    // 因此移除；planning_start_to_stop 仅保留给诊断打印。
    const double stop_point_to_end =
        std::abs(LP.get_stop_mode() - accumulated_s.back());
    const double planning_start_to_stop = LP.get_stop_s();
    transition.stop_near_route_end =
        stop_point_to_end <= Config_.FLAGS_goal_reached_threshold &&
        global_result.goal_dis <= Config_.FLAGS_goal_reached_threshold;

    transition.final_segment =
        frame->reference_lines.empty() ||
        frame->planning_status.ref_index >= frame->reference_lines.size() - 1;

    // 切段与任务完成统一要求车已回空档（gear==0 或最近一次档位边沿是回空档）：
    // - 切段：先停车→重绑新线→换挡。若车还在蠕动就切段，规划器仍绑旧线
    //   （重绑要求 gear==0/v<=0.2），每周期重复上报"到达"，决策会误判任务结束。
    // - 任务完成（最后一段）：GoalReached 兜底先持续发 102 逼控制回空档，
    //   空档到位后才上报 task_status=3，保证"完成"上报时车辆已回空档。
    (void)policy;
    transition.gear_ready = gear_trigger == 0 || gear == 0;
    transition.mission_reached =
        transition.stop_near_route_end && transition.gear_ready;

    // 近终点逐条件诊断：定位「已到终点但未完成任务/未切段」的具体断点。
    if (global_result.goal_dis < kMissionDiagNearGoalDis)
    {
        std::cout << "[mission.transition]"
                  << " stop_mode=" << LP.get_stop_mode()
                  << " acc_s_back=" << accumulated_s.back()
                  << " stop_to_end=" << stop_point_to_end
                  << " plan_start_to_stop=" << planning_start_to_stop
                  << " goal_dis=" << global_result.goal_dis
                  << " final_seg=" << (transition.final_segment ? 1 : 0)
                  << " ref_idx=" << frame->planning_status.ref_index
                  << " ref_n=" << frame->reference_lines.size()
                  << " gear=" << gear
                  << " gear_trigger=" << gear_trigger
                  << " gear_ready=" << (transition.gear_ready ? 1 : 0)
                  << " stop_near=" << (transition.stop_near_route_end ? 1 : 0)
                  << " mission_reached=" << (transition.mission_reached ? 1 : 0)
                  << std::endl;
    }
    return transition;
}

bool LaneFollowPlanner::ApplyMissionTransition(
    std::shared_ptr<Frame> frame, const MissionTransition &transition,
    FallbackSegmentPolicy policy)
{
    if (!transition.mission_reached)
    {
        return false;
    }

    // Gate 兜底可能仍保留上一段轨迹拼接状态；切段前主动断开。
    if (policy == FallbackSegmentPolicy::kGearMisaligned)
    {
        set_reference = false;
        ego_is_running = false;
        s_gap = 0;
    }

    if (transition.final_segment)
    {
        // 只有真正到达最后一段终点才向决策上报 mission.reached。
        // 切段若也上报，决策会误判任务结束并下发 cmd=9，后续段永不执行。
        ReportPlannerStatus(PLANNER_SUCCESS,
                            PlannerFaultSource::kMissionReached);
        frame->des_status_info.task_status = 3;
    }
    else
    {
        // 非最后一段：只切段不上报"到达"。此时车已回空档（见 EvaluateMissionTransition），
        // 下一周期 DynamicTrafficRule 按新 ref_index 绑定 current_reference_line，
        // 规划器同步重绑新线（gear==0 满足重绑条件），随后按新线方向换挡继续。
        ++frame->planning_status.ref_index;
    }
    return true;
}

void LaneFollowPlanner::UpdateSegmentOrDetourAfterFallback(
    std::shared_ptr<Frame> frame, FallbackSegmentPolicy policy, double plan_s)
{
    // Gate 兜底采用更严格的近停障碍判据；无解兜底采用较宽松判据。
    const bool strict_gate_policy =
        policy == FallbackSegmentPolicy::kGearMisaligned;
    const MissionTransition transition =
        EvaluateMissionTransition(frame, policy);
    if (ApplyMissionTransition(frame, transition, policy))
    {
        return;
    }

    if (accumulated_s.empty())
    {
        LogPublishDebug("FallbackState", "accumulated_s.empty");
        return;
    }
    const bool stop_point_far_from_end =
        std::abs(LP.get_stop_mode() - accumulated_s.back()) >
        Config_.FLAGS_goal_reached_threshold;
    bool need_detour =
        stop_point_far_from_end && LP.get_obs_mode() &&
        !Config_.FLAGS_enable_detour &&
        !cycle_status_.HasStatus(PLANNER_DETOUR_NOT_ENOUGH) &&
        !cycle_status_.HasStatus(PLANNER_OVERTAKE_NOT_ENOUGH);
    if (strict_gate_policy)
    {
        need_detour =
            need_detour && LP.get_stop_s() <= kTrackingNearStopObsDis &&
            !cycle_status_.HasStatus(PLANNER_START_YAW_TOO_FAR);
    }

    if (need_detour)
    {
        ReportPlannerStatus(PLANNER_OBSTACLE_STOP_NEED_DETOUR,
                            PlannerFaultSource::kFallbackObstacle);
        if (strict_gate_policy)
        {
            s_gap = 0;
        }
    }
    else if (strict_gate_policy && stop_point_far_from_end &&
             Config_.FLAGS_enable_detour)
    {
        ReportPlannerStatus(PLANNER_DETOUR_NOT_ENOUGH,
                            PlannerFaultSource::kFallbackDetour);
        s_gap = 0;
    }

    if (strict_gate_policy && plan_s < kShortPlanSThreshold)
    {
        ++s_gap;
        LogPublishDebug("ShortPlan",
                        std::string("plan_s=") + std::to_string(plan_s));
    }
}

}  // namespace planning
}  // namespace zpollo

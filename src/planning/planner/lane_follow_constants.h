/*!
 * @file lane_follow_constants.h
 * @brief LaneFollow 发布/门控/抑制相关命名常量（替代散落魔法数字）
 *
 * 控制侧 plan_mode=102 为协议值；Frame.trajectory_info.plan_mode 的 tag 仅调试分流，
 * 编码为 102xx（102=最小闭环基底，xx=调用来源）。
 */
#pragma once

#include <cstddef>

namespace zpollo {
namespace planning {

// ---- 规划器模式（use_what_planner）----
constexpr int kPlannerModeLattice = 2;      ///< 本周期跑 Lattice
constexpr int kPlannerModeSuppressed = 100; ///< SelectPlannerMode 抑制：不跑 Lattice

// ---- 控制侧 plan_mode ----
constexpr int kPlanModeParking = 1;         ///< 泊车跟踪
constexpr int kPlanModeDriving = 2;         ///< 行车跟踪
constexpr int kPlanModeMinimalClosedLoop = 102; ///< 最小闭环：控制保持闭环，不强跟无效路径

// ---- 速度/协议占位 ----
/// |v| 超过该阈值视为异常占位（非正常跟踪轨迹）
constexpr double kAbnormalVelocityThreshold = 11.0;
/// 泊车协议用假高速，配合异常速度分支语义
constexpr double kParkingProtocolVelocity = 8.33; // m/s ≈ 30km/h
/// Frame 轨迹用该速度标记「横向无解占位」（非真实车速）
constexpr double kLateralNoSolutionSpeedMarker = 0.011011011;
/// 无解分支 plan_s 占位（几乎无纵向行程）
constexpr double kInvalidTrajectoryPlanS = 0.0005;
/// 窗口内无有效障碍时的 stop_dis 哨兵
constexpr double kNoObstacleStopDisSentinel = 7777.0;

/// Tracking 但视为「近停/跟停」：|轨迹首点速度| 低于此值
constexpr double kTrackingNearStopCmdV = 0.15;
/// 决策 cruise_speed 绝对值低于此值 → 近停
constexpr double kTrackingNearStopCruiseV = 0.05;
/// 障碍停距低于此值（且非哨兵）→ 近停
constexpr double kTrackingNearStopObsDis = 1.0;
/// 规划起点距离停车点超过此值视为越过停车点
constexpr double kStopPassedTolerance = 0.2;
// 到达当前参考线终点阈值：见 configs.yaml FLAGS_goal_reached_threshold
/// goal_dis 进入该近场范围后，EvaluateMissionTransition 打印逐条件诊断
constexpr double kMissionDiagNearGoalDis = 2.0;

// ---- Frame.trajectory_info.plan_mode 调用来源标签（调试；非控制协议）----
// 编码：102 * 100 + reason  →  102xx
constexpr int kFrameTagMinimalDefault = 10200;      ///< 默认最小闭环
constexpr int kFrameTagInvalidOrShort = 10201;       ///< 轨迹无效/点数过少
constexpr int kFrameTagAbnormalVelocity = 10202;     ///< |v| 异常占位
constexpr int kFrameTagGearMisaligned = 10203;       ///< 档位未对齐
constexpr int kFrameTagNonPlanningBranch = 10204;    ///< 非规划分支兜底
constexpr int kFrameTagFinalizeFallback = 10205;     ///< Finalize 兜底
constexpr int kFrameTagStop = 10206;                 ///< Stop() 最小闭环
constexpr int kFrameTagGoalReached = 10207;          ///< 到达当前参考线终点
constexpr int kFrameTagSuppressedNoLattice = 10208;  ///< 规划被抑制，持续最小闭环
constexpr int kFrameTagStartPoseInvalid = 10209;     ///< 起点航向/位置不适合跟踪

// ---- 轨迹可用性 ----
constexpr std::size_t kMinValidTrajectoryPoints = 4; ///< size<=3 视为无可用解

// ---- 门控 / 防抖 ----
constexpr double kGearSyncMinSpeed = 0.0;       ///< 低于此速视为空档意图
constexpr double kParkDebounceSec = 1.0;         ///< 贴障/绕障不足后抑制重规划窗
constexpr double kClearObsInfoAfterSec = 10.0;   ///< 非规划分支清停距信息
constexpr double kParkingLateralErrorLimit = 2.0; // 泊车横向误差阈值
/// 泊车跟踪：实际车速与参考线当前点计划速度差超过该值 → 从当前匹配点重建速度剖面
/// （跟车时剖面只写 cur_path 不回写 reference_points，障碍消失切回时靠它消除速度跳变）
constexpr double kParkingSpeedRebuildDeltaV = 0.7;
/// 行车相对参考线横偏超过该值，且 Lattice 无解时上报 EGO_OFF_LINE(21)
constexpr double kDrivingLateralOffRefLimit = 2.0;
constexpr double kParkingYawErrorHardLimit = 90.0; // 泊车航向误差硬阈值（归一化角度）
/// 行车上路前允许的起始航向误差。超过该角度时，横向 QP 初态与约束容易冲突。
constexpr double kDrivingStartYawErrorLimitDeg = 60.0;
constexpr double kShortPlanSThreshold = 0.5;        // 短规划距离阈值
constexpr double kGoalFarForSGapBump = 2.0;         
constexpr double kMaxSteerAngleDeg = 90.0;          // 最大前轮转角90度


// ---- 参考方向 ----
constexpr int kRefDirForward = 1;
constexpr int kRefDirReverse = 2;

/*!
 * @brief 本周期对控制侧的最终结局（用于一眼定位：突然停/起步不动/终点档未齐）
 *
 * 日志约定：每周期 Finalize（或 Stop/Validate 失败）只打一条 [OUTCOME]。
 */
enum class CycleOutcomeReason {
    kUnset = 0,                 ///< 未写入（应避免出现）
    kTracking,                  ///< 正常发跟踪轨迹（plan_mode 1/2）且未近停
    kTrackingNearStop,          ///< 仍发跟踪，但 cmd/cruise/障碍停距表明近停
    kSafetyParkingError,        ///< 安全门：泊车横向/航向异常 → 102
    kSafetyOffLane,             ///< 安全门：行车越界 → 102
    kSuppressedNoLattice,       ///< SelectPlannerMode 抑制，未跑 Lattice
    kNoReference,               ///< 无参考线 / set_reference=0
    kNoGPS,                     ///< GPS 非固定解
    kInvalidOrShortTraj,        ///< 轨迹点数过少 → 102
    kAbnormalVelocity,          ///< |cmd_v| 异常占位 → 102
    kGearMisaligned,            ///< 档位/档意图未与参考方向对齐 → 102
    kGoalReached,               ///< 到达当前参考线终点 → 102 + 切段/任务完成
    kStartPoseInvalid,          ///< 起始航向/位置异常，等待重新摆车 → 102
    kParkingFillInvalid,        ///< 泊车 Fill 判定无效 → 102
    kGpsClosedLoopFallback,     ///< GPS 差挂挡发 102（非规划或 Finalize）
    kStopApi,                   ///< 外部 Stop() 发 102
    kInputInvalid,              ///< ValidateInputs 失败，本周期未规划
};

inline const char *CycleOutcomeReasonName(CycleOutcomeReason r)
{
    switch (r)
    {
    case CycleOutcomeReason::kUnset:
        return "Unset";
    case CycleOutcomeReason::kTracking:
        return "Tracking";
    case CycleOutcomeReason::kTrackingNearStop:
        return "TrackingNearStop";
    case CycleOutcomeReason::kSafetyParkingError:
        return "SafetyParkingError";
    case CycleOutcomeReason::kSafetyOffLane:
        return "SafetyOffLane";
    case CycleOutcomeReason::kSuppressedNoLattice:
        return "SuppressedNoLattice";
    case CycleOutcomeReason::kNoReference:
        return "NoMainPlanNoReference";
    case CycleOutcomeReason::kNoGPS:
        return "NoMainPlanBadGps";
    case CycleOutcomeReason::kInvalidOrShortTraj:
        return "InvalidOrShortTraj";
    case CycleOutcomeReason::kAbnormalVelocity:
        return "AbnormalVelocity";
    case CycleOutcomeReason::kGearMisaligned:
        return "GearMisaligned";
    case CycleOutcomeReason::kGoalReached:
        return "GoalReached";
    case CycleOutcomeReason::kStartPoseInvalid:
        return "StartPoseInvalid";
    case CycleOutcomeReason::kParkingFillInvalid:
        return "ParkingFillInvalid";
    case CycleOutcomeReason::kGpsClosedLoopFallback:
        return "GpsClosedLoopFallback";
    case CycleOutcomeReason::kStopApi:
        return "StopApi";
    case CycleOutcomeReason::kInputInvalid:
        return "InputInvalid";
    }
    return "Unknown";
}

/*!
 * @brief 现场症状归类（便于 grep：OK / TRACK_BUT_STOP / GEAR_WAIT / SAFETY_HOLD / …）
 */
inline const char *CycleSymptomName(CycleOutcomeReason r)
{
    switch (r)
    {
    case CycleOutcomeReason::kTracking:
        return "OK";
    case CycleOutcomeReason::kTrackingNearStop:
        return "TRACK_NEAR_STOP";
    case CycleOutcomeReason::kGearMisaligned:
        return "GEAR_WAIT";
    case CycleOutcomeReason::kGoalReached:
        return "GOAL_REACHED";
    case CycleOutcomeReason::kSafetyParkingError:
    case CycleOutcomeReason::kSafetyOffLane:
        return "SAFETY_HOLD";
    case CycleOutcomeReason::kNoReference:
    case CycleOutcomeReason::kNoGPS:
        return "NO_PLAN";
    case CycleOutcomeReason::kInputInvalid:
        return "INPUT_ERROR";
    case CycleOutcomeReason::kUnset:
        return "UNKNOWN";
    default:
        // 102 / 抑制 / 无解 / Stop / GPS 兜底 → 车可能停住或不动
        return "HOLD_OR_STOP";
    }
}

}  // namespace planning
}  // namespace zpollo

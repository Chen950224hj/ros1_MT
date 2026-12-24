/*!
 * @file lane_follow_planner.cpp
 * @brief 行车规划器：RunOnce 按阶段编排；发布流水线 Fill→Gate 拆步，便于断点排查
 *
 * 阶段：PrepareCycle → SelectPlannerMode → PlanWithReference /
 *       HandleNonPlanningBranches → FinalizeCycle
 *
 * 发布：ProcessTrajectoryAndPublish → (Invalid | Fill→Gate) → 防抖时间戳
 *
 * @author HuPeiLin
 * @date 2025-08-04
 * @version 1.9
 * @copyright Copyright (C) 2025 The Zpollo Authors. All Rights Reserved.
 */

#include "lane_follow_planner.h"
#include "follow_stop_recovery.h"
#include "planner_base.h"
#include "../reference_line/smooth_speed_profile.h"

#include <cmath>
#include <iostream>

// 全局变量（与改前一致，供 Lattice / 障碍模块共用）
std::vector<Obstacle> AllObstacle; // 感知一帧识别到的所有障碍物，另一个线程获取每一帧障碍物
Param_Configs Config_;
object_msgs::DynamicObjectArray all_obs_array;
PlannerResult global_result;
std::vector<Obstacle> all_obs_;

namespace zpollo {
namespace planning {

double AckermannAngleDeg(double kappa)
{
    return -57.3 * std::atan(Config_.wheel_base * kappa);
}

void ClampOutputAngles(vehicle_plan::Plan_2_ctrl &msg)
{
    constexpr double kMaxAngle = 32.0;
    msg.angle = std::max(-kMaxAngle, std::min(msg.angle, kMaxAngle));
    for (auto &point : msg.trajectory_points)
    {
        point.angle = std::max(-kMaxAngle, std::min(point.angle, kMaxAngle));
    }
}

void PublishAndRecordControl(ros::Publisher &publisher,
                             vehicle_plan::Plan_2_ctrl &control_msg,
                             Frame *frame)
{
    ClampOutputAngles(control_msg);
    if (frame != nullptr)
    {
        frame->trajectory_info = control_msg;
    }
    publisher.publish(control_msg);
}

bool LaneFollowPlanner::Init()
{
    ros::NodeHandle nh;
    gob_->Initialize(nh);
    return true;
}

bool LaneFollowPlanner::setAllObstacles(const double len)
{
    return gob_->setAllObstacles(len);
}

void LaneFollowPlanner::LogPublishDebug(const char *stage, const std::string &detail) const
{
    // 过程日志只保留阶段名与本阶段 detail，完整快照见 Finalize 的 [OUTCOME]
    std::cout << "[" << scenario_type_ << "][Stage] " << stage;
    if (!detail.empty())
    {
        std::cout << " | " << detail;
    }
    std::cout << std::endl;
}

void LaneFollowPlanner::FillMinimalClosedLoopCtrlMsg()
{
    plan_2ctrl_msg.plan_mode = kPlanModeMinimalClosedLoop;
    plan_2ctrl_msg.path_point_num = 2;
    plan_2ctrl_msg.current_path_num = 2;
    plan_2ctrl_msg.present_index = 1;
    plan_2ctrl_msg.total_path_num = 2;
    plan_2ctrl_msg.angle = AckermannAngleDeg(vehicle_state.kappa);
    plan_2ctrl_msg.v = vehicle_state.v;
    plan_2ctrl_msg.x = vehicle_state.x;
    plan_2ctrl_msg.y = vehicle_state.y;
    plan_2ctrl_msg.yaw = vehicle_state.theta;

    vehicle_plan::TrajectoryPoint last_point;
    last_point.speed = vehicle_state.v;
    last_point.angle = AckermannAngleDeg(vehicle_state.kappa);
    last_point.x = vehicle_state.x;
    last_point.y = vehicle_state.y;
    last_point.yaw = vehicle_state.theta;
    plan_2ctrl_msg.trajectory_points.clear();
    plan_2ctrl_msg.trajectory_points.push_back(last_point);
}

void LaneFollowPlanner::PublishMinimalTrajectory(std::shared_ptr<Frame> frame, int frame_plan_mode_tag,
                                                    const char *debug_tag, bool update_frame_traj,
                                                    bool reset_stitch_look_ahead,
                                                    bool frame_speed_as_lateral_placeholder)
{
    // 102 最小闭环：只发当前车态一点，控制保持闭环但不强跟路径
    if (reset_stitch_look_ahead)
    {
        s_gap = 0;
    }
    FillMinimalClosedLoopCtrlMsg();
    LogPublishDebug("MinimalClosedLoop", debug_tag ? debug_tag : "");

    // 日志记录必须以实际发送的控制消息为准，旧调试标签不再写入 frame。
    (void)update_frame_traj;
    (void)frame_plan_mode_tag;
    (void)frame_speed_as_lateral_placeholder;
    PublishAndRecordControl(ctrl_pub, plan_2ctrl_msg, frame.get());
    MarkCtrlPublished();
}

void LaneFollowPlanner::Stop(std::shared_ptr<Frame> frame)
{
    // Stop 属于任务关闭/急停/无参考线等外部停止，不复用障碍 19 的保持窗口
    obstacle_stop_19_hold_active_ = false;
    prev_real_19_ = false;

    UpdateVehicleState(frame->localization, frame->chassis);
    BeginCycle(frame->des_status_info.primary_fault);
    SetCyclePhase(CyclePhase::kFallback);
    cycle_cruise_speed_ = 0.0;
    if ((gear != 0))
    {
        PublishMinimalTrajectory(frame, kFrameTagStop,
                                    "Stop→MinimalClosedLoop", false);
        SetCycleOutcome(CycleOutcomeReason::kStopApi, "Stop() gear!=0 → MinimalClosedLoop");
    }
    else
    {
        SetCycleOutcome(CycleOutcomeReason::kStopApi, "Stop() gear==0 no publish");
    }
    cycle_outcome_.task_status = frame->des_status_info.task_status;
    LogCycleOutcome();
}

bool LaneFollowPlanner::CruiseZeroShouldDropTrajectory() const
{
    const bool cruise_zero = std::abs(cycle_cruise_speed_) < 0.05;
    const bool low_speed =
        std::isfinite(vehicle_state.v) && vehicle_state.v < 0.25;
    return cruise_zero && (low_speed || gear == 0);
}

void LaneFollowPlanner::UpdateObstacleStop19Hold()
{
    const bool real_19 =
        cycle_status_.HasStatus(PLANNER_OBSTACLE_STOP_NEED_DETOUR);
    const ros::Time now = ros::Time::now();

    // 只在 19 的上升沿启动一次；保持期间不因 19 持续/再次出现续期
    if (real_19 && !prev_real_19_ &&
        !obstacle_stop_19_hold_active_ &&
        Config_.FLAGS_obstacle_stop_19_hold_sec > 0.0)
    {
        obstacle_stop_19_hold_active_ = true;
        obstacle_stop_19_hold_until_ =
            now + ros::Duration(Config_.FLAGS_obstacle_stop_19_hold_sec);
        std::cout << "[hold19] start, hold_sec="
                  << Config_.FLAGS_obstacle_stop_19_hold_sec << std::endl;
    }
    prev_real_19_ = real_19;

    if (obstacle_stop_19_hold_active_ && now >= obstacle_stop_19_hold_until_)
    {
        obstacle_stop_19_hold_active_ = false;
        std::cout << "[hold19] end" << std::endl;
    }
}

bool LaneFollowPlanner::ValidateInputs(const std::shared_ptr<Frame> &frame) const
{
    if (frame == nullptr)
    {
        return false;
    }
    if (!gob_)
    {
        ROS_ERROR("gob_ is null!");
        return false;
    }
    if (!frame->current_reference_line && !frame->reference_lines.empty())
    {
        ROS_ERROR("current_reference_line is null while reference_lines is not empty!");
        return false;
    }
    return true;
}

void LaneFollowPlanner::PrepareCycle(std::shared_ptr<Frame> frame)
{
    // 每周期刷新「参考线 + 车态」：后续 Frenet/拼接都依赖这两份快照
    const int direction_before_update = reference_direction;
    UpdateVehicleState(frame->localization, frame->chassis);

    UpdateReferenceLine(frame->current_reference_line);

    // 切段且新线已绑定(前进↔倒车)：UpdateVehicleState 先于绑定执行，theta/kappa 按旧方向
    // 处理；这里补翻一次，本拍航向差/Frenet 即用新方向，避免误报 PLANNER_START_YAW_TOO_FAR(18)
    // 并当拍发 102。按"是否倒车"翻转语义判断，初始 0→1 不触发，0→2(起步即倒车)也会正确补翻。
    const bool before_reverse = (direction_before_update == kRefDirReverse);
    const bool after_reverse = (reference_direction == kRefDirReverse);
    if (before_reverse != after_reverse &&
        (reference_direction == kRefDirForward ||
         reference_direction == kRefDirReverse))
    {
        vehicle_state.theta =
            common::math::NormalizeAngle(vehicle_state.theta + M_PI);
        vehicle_state.kappa = -vehicle_state.kappa;
    }

    // 跟车距离不再听决策覆盖：以当前挡路障碍实际生效的安全停距 gap 为准
    //（见 CurrentFollowDistance；yaml FLAGS_follow_distance 仅作无停障时的回退）。

        
    // 场景类型按车型配置（configs_<车型>.yaml 的 fixed_scenario）：
    //   物流小车固定 "PARKING"（打开 FLAGS_plan_mode 的泊车横向/停点策略）；
    //   矿卡留空 → 用决策下发的 path_type。
    const std::string profile_scenario = Config_.fixed_scenario.empty()
                                            ? frame->planning_status.path_type
                                            : Config_.fixed_scenario;
    UpdateScenario(frame->planning_status.region_ids, profile_scenario);

    init_time_ = ros::Time::now();
    // global_result.finish_detour = false;
    BeginCycle(frame->des_status_info.primary_fault);
    follow_active_this_cycle_ = false;  // 每周期复位，FillParkingModeTrajectory 里置位

    set_reference = true;
    use_what_planner = kPlannerModeLattice;
    // default_cruise_speed，default_reverse_cruise_speed暂无实质用处
    default_cruise_speed = 5;
    default_reverse_cruise_speed = 3;

    // 决策巡航速度
    cycle_cruise_speed_ = frame->planning_target.cruise_speed();
}

void LaneFollowPlanner::SelectPlannerMode(std::shared_ptr<Frame> frame)
{
    // 默认 Lattice。仅「已开绕障但仍空间不足」时抑制，避免冲撞抖动。
    // 障碍挡路 + 未开绕障：不抑制、不切 102，继续发近停跟踪轨迹并保持
    // PLANNER_OBSTACLE_STOP_NEED_DETOUR(19)，等决策侧 enable_detour 后再绕。

    const bool detour_disabled = !frame->planning_target.enable_detour();
    std::string suppress_why;

    // 绕障已开但 DETOUR_NOT_ENOUGH：短时抑制，防止无效横漂。
    // OVERTAKE_NOT_ENOUGH(27) 语义相同（超车空间不足），一并按同一防抖处理。
    const bool detour_failure_debounced =
        !detour_disabled &&
        (cycle_status_.HasStatus(PLANNER_DETOUR_NOT_ENOUGH) ||
         cycle_status_.HasStatus(PLANNER_OVERTAKE_NOT_ENOUGH)) &&
        (ros::Time::now() - detour_park_time_).toSec() <= kParkDebounceSec;
    if (detour_failure_debounced)
    {
        suppress_why = "detour_on && DETOUR_NOT_ENOUGH debounce";
        set_reference = false;
    }
    if (!suppress_why.empty())
    {
        use_what_planner = kPlannerModeSuppressed;
    }

    if (use_what_planner == kPlannerModeSuppressed)
    {
        SetCyclePhase(CyclePhase::kSuppressed);
        SetCycleOutcome(CycleOutcomeReason::kSuppressedNoLattice, suppress_why);
    }
}


bool LaneFollowPlanner::CanEnterMainPlan() const
{
    // GPS Status==42：固定解，定位可用；否则走兜底 102，避免用漂定位跟踪
    if (!set_reference)
    {
        return false;
    }
    if (reference_points.empty())
    {
        return false;
    }
    if (gps_status != 42)
    {
        return false;
    }
    return true;
}


void LaneFollowPlanner::PublishValidLatticeTrajectory(
    std::shared_ptr<Frame> frame, const TrajectoryPublishInput &input)
{
    const double plan_s = FillLatticeTrajectoryMessage(frame, input);
    GateAndPublishLatticeTrajectory(frame, plan_s, input.actual_init_s, input.actual_init_d, input.judge_boundary);
}

double LaneFollowPlanner::FillLatticeTrajectoryMessage(
    std::shared_ptr<Frame> frame, const TrajectoryPublishInput &input)
{
    // 只组装消息，不 publish。分流：异常占位 / 泊车 / 行车。
    if (vehicle_state.v <= 0.7 && (LP.get_stop_s() > 3.0))
    {
        Config_.default_init_speed = std::min(input.speed_limit, 0.37);
    }
    else
    {
        Config_.default_init_speed = std::min(input.speed_limit, 0.2);
    }

    double plan_s = 0.0;
    if (!Config_.FLAGS_plan_mode)
    {
        plan_s = best_path.back().s - best_path[0].s;
        global_result.plan_s = plan_s;
        plan_2ctrl_msg.v = best_path[0].v;
        global_result.lateral_lane_error = best_path[0].d;
        global_result.next_cycle_point.x = best_path[1].x;
        global_result.next_cycle_point.y = best_path[1].y;
        global_result.next_cycle_point.theta = best_path[1].theta;
        global_result.next_cycle_point.kappa = best_path[1].kappa;
        global_result.next_cycle_point.v = best_path[1].v;
        global_result.next_cycle_point.a = best_path[1].a;
    }
    else
    {
        // 泊车模式：best_path 为空（未跑 Lattice），plan_s 由 FillParkingModeTrajectory 填充
        plan_s = global_result.plan_s;
        global_result.lateral_lane_error = input.actual_init_d[0];
    }
    global_result.next_cycle_point.s = plan_s;

    traj_points_.poses.clear();
    traj_points_.header.frame_id = Frame_id;
    traj_points_.header.stamp = ros::Time::now();
    plan_2ctrl_msg.trajectory_points.clear();

    // 泊车用协议假高速；|v|>阈值 → 异常占位，不应正常跟踪
    const double fill_velocity_probe =
        Config_.FLAGS_plan_mode ? kParkingProtocolVelocity : best_path[0].v;
    // 倒车速度在发布阶段取负，必须检查绝对值，避免漏掉超大负速度/非有限值。
    if (!std::isfinite(fill_velocity_probe) ||
        std::abs(fill_velocity_probe) > kAbnormalVelocityThreshold)
    {
        FillAbnormalVelocityPlaceholder(frame);
    }
    else if (Config_.FLAGS_plan_mode)
    {
        FillParkingModeTrajectory(input.actual_init_s, input.actual_init_d,
                                    input.line_cur_index);
    }
    else
    {
        FillDrivingModeTrajectory(frame);
    }

    FillPlan2CtrlHeaderFromBestPath();
    return plan_s;
}

void LaneFollowPlanner::FillAbnormalVelocityPlaceholder(std::shared_ptr<Frame> frame)
{
    // |v|>阈值占位：只塞当前车态，供 Gate 改发 102
    vehicle_plan::TrajectoryPoint ctrl_pt;
    ctrl_pt.a = vehicle_state.a;
    ctrl_pt.angle = AckermannAngleDeg(vehicle_state.kappa);
    ctrl_pt.yaw = vehicle_state.theta;
    ctrl_pt.speed = (reference_direction == kRefDirReverse) ? -vehicle_state.v
                                                            : vehicle_state.v;
    ctrl_pt.x = vehicle_state.x;
    ctrl_pt.y = vehicle_state.y;
    plan_2ctrl_msg.trajectory_points.push_back(ctrl_pt);

}

void LaneFollowPlanner::FillParkingModeTrajectory(
    const std::array<double, 3> &actual_init_s,
    const std::array<double, 3> &actual_init_d, int line_cur_index)
{
    std::cout << "[" << scenario_type_ << "] FillParkingMode" << std::endl;
    // const double cal_max_a =
    //     (vehicle_state.v * vehicle_state.v) / (2 * global_result.stop_dis);
    // cal_max_a：从当前车速减速到停点/跟车速度所需的平均减速度。
    // stop_dis≈0 时除零会得 inf/NaN（污染 parking_invalid 判定与剖面 a_min），
    // 用 0.3m 底防除零，并钳到 [0.1, 3.0]：3.0 m/s² 已远超正常制动需求，
    // 上限只为把感知抖动造成的巨值挡在合理范围内（>1.8 的停车判定语义保留）。
    const double stop_dis_safe = std::max(global_result.stop_dis, 0.3);
    double cal_max_a = 0.1 ;

    // P0-1: 前车速度 EMA 低通（α 参数表 follow_speed_ema_alpha 可调；
    // follow_speed_filter_use_obs_id=1 时障碍切换复位滤波——mqtt 车辆 id 稳定时
    // 避免沿用上一辆车的速度；感知障碍 id 随机变化时置 0，连续滤波不复位）。
    // if (Config_.follow_speed_filter_use_obs_id != 0 &&
    //     global_result.obs_id != last_obs_id_filter_)
    // {
    //     last_obs_id_filter_ = global_result.obs_id;
    //     obs_speed_filtered_ = obs_speed_;
    // }
    // else
    // {
    //     obs_speed_filtered_ +=
    //         Config_.follow_speed_ema_alpha * (obs_speed_ - obs_speed_filtered_);
    // }
    // // 急停快跟：前车速度骤降到急停阈值以下时，滤波立即同步原始值，
    // // 避免 EMA 滞后让 v_end 停留在旧速度（平顺与安全兼顾）。
    // if (obs_speed_ < Config_.follow_speed_emergency_sync_speed &&
    //     obs_speed_ < obs_speed_filtered_)
    // {
    //     obs_speed_filtered_ = obs_speed_;
    // }
    // const double obs_speed_smooth = obs_speed_filtered_;

    // 跟车目标：CAR/TRUCK/BUS 类型（以 object_msgs/Semantic.msg 为准），
    // 或 id 含 "mqtt" 的障碍物（mqtt 车辆同样可跟车）
    const bool is_follow_target =
        IsVehicleObstacleType(obs_type_) ||
        (!global_result.obs_id.empty() &&
         global_result.obs_id.find("mqtt") != std::string::npos);

    // 巡航被清零（暂停/定点停车/缓停指令）时不跟车，转入缓停剖面
    const bool cruise_zero = std::abs(cycle_cruise_speed_) < 0.05;

    // 跟车/静止切换迟滞（双阈值 + 状态位，阈值参数表可调）：
    // 跟车中低于 exit 才切静止、静止中达到 enter 才切跟车，
    // 消除前车速度在阈值附近抖动时 v_end 在 0↔前车速度 间的模式横跳（启停式波动）。
    const bool follow_active =
        !cruise_zero &&
        is_follow_target &&
        (is_follow_active_
             ? obs_speed_ >= Config_.follow_switch_exit_speed_mps
             : obs_speed_ >= Config_.follow_switch_enter_speed_mps);
    is_follow_active_ = follow_active;
    follow_active_this_cycle_ = follow_active;

    // 近终点跟车限速：剩余到终点距离已小于“按 0.1 m/s² 从当前/障碍物速度刹停”
    // 的距离时，跟车速度目标要向原参考线速度剖面靠拢，避免到终点急刹。
    // 用 max(当前车速, 障碍物速度) 作参考，避免限速压低 v 后
    // v²/(2*0.1) 变小、条件失效、限速解除再加速的来回抖动。
    constexpr double kGoalStopDecel = 0.1;  // m/s^2
    const double v_goal_ref = std::max(vehicle_state.v, obs_speed_);
    const bool near_goal_follow =
        follow_active &&
        (global_result.goal_dis <=
         v_goal_ref * v_goal_ref / (2.0 * kGoalStopDecel));

    if (follow_active)
    {
        // 安全量用原始速度（减速需求零滞后）；v_end/迟滞仍用滤波值保证平顺
        cal_max_a =
        (vehicle_state.v * vehicle_state.v - obs_speed_ * obs_speed_) /
        (2 * stop_dis_safe);
    }
    else
    {
        // 静止障碍停车：在停点前预留 2.5m 停车余量，减速度按缩短后的距离计算，
        // 提前刹停、避免闯过停点（分母下限 0.1 防除零/负值）。
        cal_max_a =(vehicle_state.v * vehicle_state.v) /
        (2 * stop_dis_safe);
    }
    // 跟车减速下限：从巡航收敛到前车速度时 0.1 下限太软
    // （减速距离 ≈29m 与 gap 相当，容易骑上停点）；跟车时用 follow_min_decel。
    const double cal_floor = follow_active ? Config_.follow_min_decel : 0.1;
    cal_max_a = std::max(cal_floor, std::min(3.0, cal_max_a));

    // P0-2: 减速度每周期变化限幅（双向，参数表可调）+ 紧急旁路：
    //   放松(下降)按 follow_decel_step_limit 缓降、急刹(上升)按
    //   follow_decel_brake_step_limit 缓升 → 双向平顺；
    //   紧急旁路：需求减速度 > 2.0（102 兜底同阈值）或前车速度单次骤降
    //   超过 follow_decel_emergency_speed_drop → 当拍采用原始值，
    //   前车急停场景减速需求零延迟。
    // {
    //     const double step_relax = Config_.follow_decel_step_limit;
    //     const double step_brake = Config_.follow_decel_brake_step_limit;
    //     const bool emergency =
    //         cal_max_a > 2.0 ||
    //         obs_speed_ <
    //             last_obs_speed_raw_ - Config_.follow_decel_emergency_speed_drop;
    //     if (!emergency)
    //     {
    //         cal_max_a = std::max(last_cal_max_a_ - step_relax,
    //                              std::min(cal_max_a, last_cal_max_a_ + step_brake));
    //     }
    //     last_cal_max_a_ = cal_max_a;
    //     last_obs_speed_raw_ = obs_speed_;
    // }

    const double s_stop_to_cur_ = LP.get_stop_mode() - actual_init_s[0];
    
    // 速度失配：跟车/绕障时速度剖面只写进 cur_path、不回写 reference_points，
    // 障碍消失切回 reference_points 时，当前点计划速度可能与实际车速差很大（速度跳变）。
    // 差值超过阈值同样从当前匹配点重建速度剖面，v_start 锚定实际车速，消除跳变。
    double plan_v_at_cur = 0.0;
    if (!reference_points.empty() && line_cur_index >= 0 &&
        line_cur_index < static_cast<int>(reference_points.size()))
    {
        plan_v_at_cur = reference_points[line_cur_index].get_speed();
    }
    const bool speed_mismatch =
        !reference_points.empty() &&
        std::abs(vehicle_state.v - plan_v_at_cur) > kParkingSpeedRebuildDeltaV;
    // 决策 cruise 变化（如 0→2.78）：上一周期可能已按旧 cruise（含 0）重建过全低/全 0 剖面，
    // 变化时重新重建，避免参考线带着旧限速冻结。必须与其它条件一起受 !reference_points.empty() 保护。
    const bool cruise_changed =
        std::abs(last_cruise_speed - cycle_cruise_speed_) > 0.5;

    if ((gear == 0 || speed_mismatch || cruise_changed) &&
        !reference_points.empty())
    {
        if (speed_mismatch)
        {
            std::cout << "[PARKING][rebuild_ref.v_mismatch] v_actual=" << vehicle_state.v
                      << " v_plan=" << plan_v_at_cur
                      << " idx=" << line_cur_index << std::endl;
        }
        if (cruise_changed)
        {
            std::cout << "[PARKING][rebuild_ref.cruise_changed] last_cruise=" << last_cruise_speed
                      << " cur_cruise=" << cycle_cruise_speed_ << std::endl;
        }
        // 空档起步时，从当前匹配点重新组织到参考线终点的泊车路径，避免发布
        // 从上一周期参考线头部开始且速度不连续的轨迹。
        ReferenceLine origin_ref_line(reference_points, accumulated_s);
        const double start_s =
            std::min(std::max(actual_init_s[0], accumulated_s.front()),
                     accumulated_s.back());
        const double end_s = accumulated_s.back();

        std::vector<ReferencePoint> rebuilt_reference_points;
        std::vector<double> rebuilt_accumulated_s;
        rebuilt_reference_points.reserve(reference_points.size() + 1);
        rebuilt_accumulated_s.reserve(reference_points.size() + 1);

        ReferencePoint matched_point = origin_ref_line.GetReferencePoint(start_s);
        matched_point.set_s(start_s);
        matched_point.set_speed(0.0);
        rebuilt_reference_points.emplace_back(matched_point);
        rebuilt_accumulated_s.emplace_back(start_s);

        constexpr double kSepsilon = 1e-6;
        for (const auto &point : reference_points)
        {
            if (point.s() > start_s + kSepsilon)
            {
                rebuilt_reference_points.emplace_back(point);
                rebuilt_accumulated_s.emplace_back(point.s());
            }
        }

        std::vector<double> rebuilt_kappas;
        std::vector<double> rebuilt_dkappas;
        rebuilt_kappas.reserve(rebuilt_reference_points.size());
        rebuilt_dkappas.reserve(rebuilt_reference_points.size());
        for (const auto &point : rebuilt_reference_points)
        {
            rebuilt_kappas.emplace_back(point.kappa());
            rebuilt_dkappas.emplace_back(point.dkappa());
        }

        SpeedConfig speed_param;
        speed_param.road_speed_limit =
            std::min(reference_direction == kRefDirForward
                         ? Config_.parking_forward_road_speed_limit_kmh / 3.6
                         : Config_.parking_reverse_road_speed_limit_kmh / 3.6,
                     std::abs(cycle_cruise_speed_));
        speed_param.v_start = std::max(0.2 ,vehicle_state.v);
        speed_param.v_end = 0.0;
        speed_param.a_max = Config_.parking_speed_profile_a_max;
        speed_param.a_min =
            -std::max(Config_.parking_speed_profile_decel_floor,
                      std::isfinite(cal_max_a) ? cal_max_a : Config_.parking_speed_profile_decel_floor);
        speed_param.w = Config_.parking_speed_profile_w;
        // 曲率限速锚点（参数表可调）
        speed_param.curvature_r_min = Config_.speed_profile_curvature_r_min;
        speed_param.curvature_r_max = Config_.speed_profile_curvature_r_max;
        speed_param.curvature_v_min = Config_.speed_profile_curvature_v_min_kmh / 3.6;
        speed_param.curvature_v_max = Config_.speed_profile_curvature_v_max_kmh / 3.6;

        SmoothSpeedProfile speed_profile;
        const auto rebuilt_speeds =
            speed_profile.Generate(speed_param, rebuilt_accumulated_s,
                                   rebuilt_kappas, rebuilt_dkappas);
        // {
        //     auto [min_abs, max_abs] = std::minmax_element(rebuilt_kappas.begin(), rebuilt_kappas.end(),
        //                                                       [](double a, double b) { return std::abs(a) < std::abs(b); });
        //     auto min_abs_idx = std::distance(rebuilt_kappas.begin(), min_abs);
        //     auto max_abs_idx = std::distance(rebuilt_kappas.begin(), max_abs);
        //     std::cout << "[PARKING][gear0.rebuild_kappas] min_abs_kappa=" << *min_abs
        //               << " (idx=" << min_abs_idx << ", speed=" << rebuilt_speeds[min_abs_idx] << ")"
        //               << ", max_abs_kappa=" << *max_abs
        //               << " (idx=" << max_abs_idx << ", speed=" << rebuilt_speeds[max_abs_idx] << ")"
        //               << ", size=" << rebuilt_kappas.size() << std::endl;
        //     auto [min_speed, max_speed] = std::minmax_element(rebuilt_speeds.begin(), rebuilt_speeds.end());
        //     std::cout << "[PARKING][gear0.rebuild_speeds] min_speed=" << *min_speed
        //               << ", max_speed=" << *max_speed << std::endl;
        // }
        // 退化保护：车已在/越过线尾时重建只剩 1 个点（start_s==end_s），
        // 跳过重建保留原参考线——1 点线会让局部窗口切片为空，MatchToPath 崩溃。
        if (rebuilt_speeds.size() == rebuilt_reference_points.size() &&
            rebuilt_reference_points.size() >= 2)
        {
            for (size_t i = 0; i < rebuilt_reference_points.size(); ++i)
            {
                rebuilt_reference_points[i].set_speed(rebuilt_speeds[i]);
            }
            reference_points = std::move(rebuilt_reference_points);
            accumulated_s = std::move(rebuilt_accumulated_s);
            line_cur_index = 0;
            // 重建成功后才记录，失败则下周期继续重试
            last_cruise_speed = cycle_cruise_speed_;
            std::cout << "[PARKING][gear0.rebuild_ref]"
                      << " start_s=" << start_s
                      << " end_s=" << end_s
                      << " point_n=" << reference_points.size()
                      << " v_start=" << speed_param.v_start
                      << std::endl;
        }
        else
        {
            std::cout << "[PARKING][gear0.rebuild_ref] failed/skipped (degenerate)"
                      << " points=" << rebuilt_reference_points.size()
                      << " speeds=" << rebuilt_speeds.size()
                      << std::endl;
        }
    }

    ReferenceLine cur_ref_line(reference_points, accumulated_s);
    // const int end_idx = cur_ref_line.GetNearestReferenceIndex(LP.get_stop_mode());
    int end_idx = cur_ref_line.GetNearestReferenceIndex(LP.get_stop_mode());

        // 区分不同车辆
    if (follow_active)
    {
        // 跟车路径窗口：从停点往回截 follow_window_back_dis 米（参数表可调）。
        // 若车已贴近停点（窗口内点数 < 3），不再往回截、直接取到停点，
        // 避免截断后窗口退化（只剩 1 点轨迹）。
        end_idx = cur_ref_line.GetNearestReferenceIndex(
            std::max(0.0, LP.get_stop_mode() - Config_.follow_window_back_dis));
        // if (end_idx - line_cur_index <= 3)
        // {
        //     end_idx = cur_ref_line.GetNearestReferenceIndex(LP.get_stop_mode());
        // }
    }
    else
    {
        end_idx = cur_ref_line.GetNearestReferenceIndex(LP.get_stop_mode());
    }

    // 巡航≈0 缓停：窗口只保留"当前车速以 cruise_zero_stop_decel 刹停"的制动距离段。
    // 缓停终点在进入瞬间按当时车速锁存，之后每周期沿用同一停点，
    // 不随车的新位置漂移；缓停结束（巡航恢复）时复位。
    if (cruise_zero)
    {
        if (cruise_zero_stop_s_ < 0.0)
        {
            const double brake_dis =
                vehicle_state.v * vehicle_state.v /
                    (2.0 * Config_.cruise_zero_stop_decel) + 1.0;
            cruise_zero_stop_s_ = actual_init_s[0] + brake_dis;
        }
        end_idx = cur_ref_line.GetNearestReferenceIndex(cruise_zero_stop_s_);
        if (end_idx <= line_cur_index)
        {
            end_idx = std::min(static_cast<int>(reference_points.size()),
                               line_cur_index + 1);
        }
    }
    else
    {
        cruise_zero_stop_s_ = -1.0;  // 缓停结束复位，下次重新锁存
    }


    // 实际障碍净距（车边缘到挡路障碍近边缘，7000 级为无有效障碍哨兵）。
    // 放松距离不得超过"实际净距 − 安全底线"，防止越停点后贴上障碍。
    double actual_obs_dis = 7000.0;
    if (global_result.mqtt_obstacles_min_s < 6999.0)
        actual_obs_dis = std::min(actual_obs_dis, global_result.mqtt_obstacles_min_s);
    if (global_result.peception_obstacles_min_s < 6999.0)
        actual_obs_dis = std::min(actual_obs_dis, global_result.peception_obstacles_min_s);
    constexpr double kRelaxMinObsDist = 5.0;  // 越停点后仍须保留的最小净距
    const double relax_dis =
        std::min(Config_.follow_stop_judge_relax_dis,
                 std::max(0.0, actual_obs_dis - kRelaxMinObsDist));

    // 跟车且已与前车同步（本车速度 ≤ 前车速度+0.2）时，贴停点判定放宽
    // relax_dis 米：相对速度≈0 时越过停点不会产生逼近，102 是误报；
    // 前车减速使速度差出现后条件不再满足，阈值立即恢复。
    const bool follow_speed_matched =
        follow_active &&
        vehicle_state.v <= obs_speed_ + 0.2;
    const double stop_cur_thr =
        Config_.FLAGS_goal_reached_threshold -
        (follow_speed_matched ? relax_dis : 0.0);

    // 巡航为 0 且已经低速/空档：不再生成跟踪轨迹，直接 102 保持停车
    // （与 Gate 统一判断共用，后续新增 Lattice 分支也走同一策略）
    const bool cruise_zero_no_traj = CruiseZeroShouldDropTrajectory();

    const bool parking_invalid =
        global_result.goal_dis < Config_.FLAGS_goal_reached_threshold ||
        std::abs(actual_init_d[0]) > kParkingLateralErrorLimit ||
        (s_stop_to_cur_ < stop_cur_thr) ||
        (cal_max_a > 2.0 && LP.get_obs_mode()) ||
        cruise_zero_no_traj;

    if (parking_invalid)
    {
        // 本周期未真正发跟车轨迹（走 102 兜底）：不按"跟车中"抑制障碍停车上报
        follow_active_this_cycle_ = false;
        stop_ref_points.clear();
        FillMinimalClosedLoopCtrlMsg();
        std::string why = "parking_invalid";
        if (global_result.goal_dis < Config_.FLAGS_goal_reached_threshold)
        {
            why += " goal_dis<" +
                   std::to_string(Config_.FLAGS_goal_reached_threshold);
        }
        if (cruise_zero_no_traj)
        {
            why += " cruise_zero&&(v<0.2||gear==0)";
        }
        if (std::abs(actual_init_d[0]) > kParkingLateralErrorLimit)
        {
            why += " |d|>limit";
            if (!cycle_status_.HasStatus(PLANNER_OBSTACLE_STOP_NEED_DETOUR) &&
                !cycle_status_.HasStatus(PLANNER_DETOUR_NOT_ENOUGH))
            {
                ReportPlannerStatus(PLANNER_PARKING_LATERAL_ERROR,
                                    PlannerFaultSource::kParkingLateral);
            }
        }
        if (s_stop_to_cur_ < stop_cur_thr)
        {
            why += " s_stop_to_cur<" +
                   std::to_string(stop_cur_thr);
            // 障碍物停车引发的近停：向决策上报障碍物停车码(19)，供其进入 OBSTACLE_STOP / 触发绕障
            if (LP.get_obs_mode() &&
                !cycle_status_.HasStatus(PLANNER_OBSTACLE_STOP_NEED_DETOUR) &&
                !cycle_status_.HasStatus(PLANNER_DETOUR_NOT_ENOUGH) &&
                !cycle_status_.HasStatus(PLANNER_START_YAW_TOO_FAR))
            {
                ReportPlannerStatus(PLANNER_OBSTACLE_STOP_NEED_DETOUR,
                                    PlannerFaultSource::kParkingObstacle);
            }
        }
        if (cal_max_a > 2.0 && LP.get_obs_mode())
        {
            why += " cal_max_a>1.8&&obs_mode";
        }
        SetCycleOutcome(CycleOutcomeReason::kParkingFillInvalid, why);
        return;
    }

    plan_2ctrl_msg.plan_mode = kPlanModeParking;
    plan_2ctrl_msg.max_v = std::min(11.11 + 0.2,
        std::max(reference_points[line_cur_index].get_speed() + 0.5, 0.0));
    plan_2ctrl_msg.min_v = std::max(-1.4 - 0.08,
        (std::min(-0.0, -reference_points[line_cur_index].get_speed() - 0.07)));
    auto cur_path = reference_points;
    std::vector<double> speeds;
    if (LP.get_obs_mode() )
    {
        auto cur_acc_s = accumulated_s;
        std::vector<double> cur_kappas;
        std::vector<double> cur_dkappas;
        cur_kappas.reserve(cur_path.size());
        cur_dkappas.reserve(cur_path.size());
        for (const auto &point : cur_path)
        {
            cur_kappas.push_back(point.kappa());
            cur_dkappas.push_back(point.dkappa());
        }
        // 窗口起点：停点（或停点前窗口线）已落在规划起点后方时，只保留
        // 停点前 1 个点（[end_idx-1, end_idx)），等待贴停点判定接管（该停车场景）；
        // 否则正常取 [line_cur_index, end_idx)。
        int path_start_idx = line_cur_index;
        if (end_idx <= line_cur_index)
        {
            path_start_idx = std::max(0, end_idx - 1);
        }
        cur_path.assign(cur_path.begin() + path_start_idx, cur_path.begin() + end_idx);
        cur_acc_s.assign(cur_acc_s.begin() + path_start_idx, cur_acc_s.begin() + end_idx);
        cur_kappas.assign(cur_kappas.begin() + path_start_idx, cur_kappas.begin() + end_idx);
        cur_dkappas.assign(cur_dkappas.begin() + path_start_idx, cur_dkappas.begin() + end_idx);

        SpeedConfig speed_param;
        SmoothSpeedProfile get_obs_mode;
        const double direction_road_limit =
            reference_direction == kRefDirForward
                ? Config_.parking_forward_road_speed_limit_kmh / 3.6
                : Config_.parking_reverse_road_speed_limit_kmh / 3.6;
        // 巡航≈0 缓停时不能被 0 限速压死（否则剖面 v_max≈0.01，减速段无法建立）
        speed_param.road_speed_limit =
            cruise_zero ? direction_road_limit
                        : std::min(direction_road_limit, std::abs(cycle_cruise_speed_));
        // 区分不同车辆：迟滞状态 follow_active 决定跟车剖面还是停车剖面
        if (follow_active)
        {
            speed_param.v_end = std::min(obs_speed_, speed_param.road_speed_limit);
            // 近终点：v_end 与原参考线速度剖面在剖面末点（end_idx）的速度取小，
            // 让跟车目标提前收敛到原规划的终点减速剖面。
            // end_idx 来自 GetNearestReferenceIndex：正常在 [0, size-1]，极小的
            // “线尾 +1cm”窗口可能返回 size()，这里再 clamp 一次防越界。
            if (near_goal_follow && !reference_points.empty())
            {
                const int ref_last_idx =
                    static_cast<int>(reference_points.size()) - 1;
                const int end_speed_idx =
                    std::min(std::max(end_idx, 0), ref_last_idx);
                const double ref_v_end =
                    reference_points[end_speed_idx].get_speed();
                if (std::isfinite(ref_v_end) && ref_v_end >= 0.0)
                {
                    speed_param.v_end =
                        std::min(speed_param.v_end, ref_v_end);
                }
            }
            // cal_max_a =(vehicle_state.v * vehicle_state.v - obs_speed_ * obs_speed_) /
            //                 (2 * std::max(0.1, stop_dis_safe - Config_.follow_window_back_dis));
            speed_param.a_min = -cal_max_a; // 与上方同公式，已防除零并钳 [0.1,3.0]
            std::cout << "obs_type_===========:  " << obs_type_ << std::endl;
        }
        else
        {
            speed_param.v_end = 0.0;
            speed_param.a_min = -cal_max_a;
        }
        // 巡航≈0：缓停剖面——从当前车速以固定减速度刹到 0
        if (cruise_zero)
        {
            speed_param.v_end = 0.0;
            speed_param.a_min = -Config_.cruise_zero_stop_decel;
        }
        speed_param.a_max = Config_.follow_accel;  // 参数表可调（0.1 太慢易掉队）
        // 曲率限速锚点（参数表可调）
        speed_param.curvature_r_min = Config_.speed_profile_curvature_r_min;
        speed_param.curvature_r_max = Config_.speed_profile_curvature_r_max;
        speed_param.curvature_v_min = Config_.speed_profile_curvature_v_min_kmh / 3.6;
        speed_param.curvature_v_max = Config_.speed_profile_curvature_v_max_kmh / 3.6;
        // speed_param.a_min = -std::max(Config_.parking_speed_profile_decel_floor,
        //               std::isfinite(cal_max_a) ? cal_max_a : Config_.parking_speed_profile_decel_floor);
        // speed_param.a_min = -std::max(0.1, (vehicle_state.v * vehicle_state.v) / (2 * global_result.stop_dis));
        // 剖面起始速度：基础值 = 实际车速（不再被冻结参考线的旧速度钳低——线上旧速度
        // 可能只有 0.2，会把首点钉在 0.2）；再朝目标速度方向预挪一小步，让首点命令提前
        // 进入加减速方向：目标更慢 → 首点略降（提前制动），目标更快 → 首点略升（提前提速）。
        // 幅度限制在 a_max * 0.5s 的可驾驶变化内（约 0.2 m/s），控制侧无台阶感。
        const double v_now = std::max(0.2 ,vehicle_state.v);
        const double v_target = speed_param.v_end; // 0（停死）或 min(obs_speed, 限速)
        const double dv = v_target - v_now;
        // 预判幅度与剖面自身加速度一致：a_max * 0.5s 的可达变化
        // （a_max=0.1 时为 0.05 m/s；想更激进可加大系数或抬高 a_max）
        const double nudge_max = speed_param.a_max * 0.5;
        // 当前速度与目标速度差 ≤0.2 时直接取目标速度：已基本同步，
        // 无需半步预判，避免在目标附近来回微调。
        double v_start =
            (std::abs(dv) <= 0.2)
                ? v_target
                : v_now + std::max(-nudge_max, std::min(nudge_max, 0.5 * dv));
        if (cruise_zero)
        {
            // 缓停：首点锚当前车速（已停则 0，保持停住不发 0.2 儒行）
            speed_param.v_start =
                (vehicle_state.v < 0.1) ? 0.0 : std::max(0.2, vehicle_state.v);
        }
        else
        {
            speed_param.v_start = std::max(0.2, v_start);
        }
        std::cout << "LP.get_obs_mode() ------v_start===========:  " << speed_param.v_start << "--v_end=====" << speed_param.v_end << std::endl;

        speeds = get_obs_mode.Generate(speed_param, cur_acc_s, cur_kappas, cur_dkappas);
        for (size_t k = 0; k < cur_path.size(); ++k)
        {
            cur_path[k].set_speed(speeds[k]);
        }
        // 跟车尾部段：从剖面终点(end_idx)到停点，再越过停点延伸
        // follow_stop_judge_relax_dis 米（与贴停点放宽判定同参数），
        // 全部用实时障碍物速度填充：跟车轨迹不截止在停点，
        // 控制侧有足够前瞻，不会因短轨迹停车。
        // 跟车尾部段需本车实际在走（v>0.3）才填充：车已停/蠕行时不延伸轨迹，
        // 由贴停点判定/102 接管，避免停着还发跟车速度的轨迹。
        if (follow_active && vehicle_state.v > 0.3)
        {
            const int stop_idx =
                cur_ref_line.GetNearestReferenceIndex(LP.get_stop_mode());
            const double tail_speed =
                std::min(obs_speed_ - 0.1, speed_param.road_speed_limit);
            // 停点落后于车时属于"该停车"场景（由贴停点判定接管发 102），
            // 延伸只相对停点，不做当前位置兜底。
            const double extend_s =
                LP.get_stop_mode() + relax_dis;
            int tail_end = std::min(
                static_cast<int>(reference_points.size()),
                static_cast<int>(cur_ref_line.GetNearestReferenceIndex(extend_s)));
            // 防御：accumulated_s 正常与 reference_points 等长，异常时以短者为准。
            tail_end = std::min(tail_end, static_cast<int>(accumulated_s.size()));

            // 单调链从剖面本体的实际末速接上（不是 v_end 目标值）：
            // forward pass 可能把本体末速限得比 v_end 低，若用目标值初始化，
            // 首个尾部点会比本体末速高，出现“先降后升”。
            double prev_tail_speed =
                cur_path.empty() ? speed_param.v_end : cur_path.back().get_speed();
            for (int k = end_idx; k < tail_end; ++k)
            {
                double tail_speed_k = tail_speed;
                if (near_goal_follow)
                {
                    const double ref_v_tail = reference_points[k].get_speed();
                    if (std::isfinite(ref_v_tail) && ref_v_tail >= 0.0)
                    {
                        tail_speed_k = std::min(tail_speed_k, ref_v_tail);
                    }
                }
                // 保证尾部速度单调不增，避免“降到低速后又回升”。
                tail_speed_k = std::min(tail_speed_k, prev_tail_speed);
                prev_tail_speed = tail_speed_k;

                cur_path.emplace_back(reference_points[k]);
                cur_path.back().set_speed(tail_speed_k);
                cur_acc_s.emplace_back(accumulated_s[k]);
            }
        }
        // 缓存刷新条件与迟滞状态一致：跟车中（follow_active，含 0.5~1.2 带内低速跟车）
        // 每周期重生成剖面（v_end 跟随前车速度）；静止障碍则复用缓存剖面，
        // 停点未大动（<0.5m）时保持稳定，消除重复截断/投影噪声。
        if (stop_ref_points.empty() || std::abs(last_obs_stop_s - LP.get_stop_mode()) > 0.5
            || follow_active)
        {
            // std::cout << "========================================================================================  "  << std::endl;
            last_obs_stop_s = LP.get_stop_mode();
            last_obs_speed = obs_speed_;
            stop_ref_points = cur_path;
            stop_ref_line = ReferenceLine(stop_ref_points, cur_acc_s);
        }
        else
        {
            // 防御 2：cur_path 为空时 front() 是 UB（防御 1 钳位后理论上至少 1 个点，
            // 此处双保险；为空时走最小闭环兜底，不发空轨迹给控制）。
            if (cur_path.empty())
            {
                FillMinimalClosedLoopCtrlMsg();
                return;
            }
            const int cur_start_idx = stop_ref_line.GetNearestReferenceIndex(cur_path.front().accumulated_s_);
            cur_path.assign(stop_ref_points.begin() + cur_start_idx, stop_ref_points.end());
        }
        plan_2ctrl_msg.max_v = std::min(2.77 + 0.2,
            std::max(reference_points[line_cur_index].get_speed() + 0.5, 0.0));
        plan_2ctrl_msg.min_v = std::max(-1.4 - 0.08,
            (std::min(-0.0, -reference_points[line_cur_index].get_speed() - 0.07)));
    }
    else if (cruise_zero)
    {
        // 巡航≈0 缓停（无停障路径，如一般故障停车/缓速停车指令）：
        // 从当前车速以固定减速度刹到 0，只发制动距离段的轨迹，不按参考线速度行驶。
        std::vector<double> cur_acc_s = accumulated_s;
        std::vector<double> cur_kappas;
        std::vector<double> cur_dkappas;
        cur_kappas.reserve(cur_path.size());
        cur_dkappas.reserve(cur_path.size());
        for (const auto &point : cur_path)
        {
            cur_kappas.push_back(point.kappa());
            cur_dkappas.push_back(point.dkappa());
        }
        int path_start_idx = line_cur_index;
        if (end_idx <= line_cur_index)
        {
            path_start_idx = std::max(0, end_idx - 1);
        }
        cur_path.assign(cur_path.begin() + path_start_idx, cur_path.begin() + end_idx);
        cur_acc_s.assign(cur_acc_s.begin() + path_start_idx, cur_acc_s.begin() + end_idx);
        cur_kappas.assign(cur_kappas.begin() + path_start_idx, cur_kappas.begin() + end_idx);
        cur_dkappas.assign(cur_dkappas.begin() + path_start_idx, cur_dkappas.begin() + end_idx);

        SpeedConfig speed_param;
        SmoothSpeedProfile get_obs_mode;
        speed_param.road_speed_limit =
            reference_direction == kRefDirForward
                ? Config_.parking_forward_road_speed_limit_kmh / 3.6
                : Config_.parking_reverse_road_speed_limit_kmh / 3.6;
        speed_param.v_end = 0.0;
        speed_param.a_min = -Config_.cruise_zero_stop_decel;
        speed_param.a_max = Config_.follow_accel;
        // 已停则 0（保持停住），否则锚当前车速
        speed_param.v_start =
            (vehicle_state.v < 0.1) ? 0.0 : std::max(0.2, vehicle_state.v);
        speeds = get_obs_mode.Generate(speed_param, cur_acc_s, cur_kappas, cur_dkappas);
        for (size_t k = 0; k < cur_path.size(); ++k)
        {
            cur_path[k].set_speed(speeds[k]);
        }
    }
    else
    {
        stop_ref_points.clear();
        last_obs_stop_s = 1000000;
        last_obs_speed = 1000.0;

        // 无停障：不要整条参考线都发给控制。只发当前规划点后方 20m ~ 前方 60m，
        // 既保证控制有足够前瞻，又避免障碍消失后轨迹突然切回线头。
        // 保护：起点 >= 线头且 <= 当前规划点；终点 >= 起点+1 且 <= 线尾。
        constexpr double kNoObsBackWindowM = 20.0;
        constexpr double kNoObsFrontWindowM = 60.0;
        const int point_n = static_cast<int>(reference_points.size());
        if (point_n > 0 && !accumulated_s.empty())
        {
            const int cur_idx =
                std::max(0, std::min(line_cur_index, point_n - 1));
            const double current_s = reference_points[cur_idx].s();

            int start_idx = cur_ref_line.GetNearestReferenceIndex(
                current_s - kNoObsBackWindowM);
            start_idx = std::max(0, std::min(start_idx, cur_idx));

            int end_window_idx = cur_ref_line.GetNearestReferenceIndex(
                current_s + kNoObsFrontWindowM);
            end_window_idx =
                std::max(start_idx + 1, std::min(end_window_idx, point_n));

            cur_path.assign(reference_points.begin() + start_idx,
                            reference_points.begin() + end_window_idx);
        }
    }

    // std::cout << "cur_path.size().................." << cur_path.size() << std::endl;
    for (size_t i = 0; i < cur_path.size(); i++)
    {
        vehicle_plan::TrajectoryPoint last_point;
        last_point.a = 0.3;
        if (reference_direction == kRefDirReverse)
        {
            last_point.angle = -AckermannAngleDeg(cur_path[i].kappa());
            last_point.yaw = cur_path[i].heading() + M_PI;
            last_point.speed = std::min(-0.0, -cur_path[i].get_speed());
        }
        else
        {
            last_point.angle = AckermannAngleDeg(cur_path[i].kappa());
            last_point.yaw = cur_path[i].heading();
            last_point.speed = std::max(0.0, cur_path[i].get_speed());
        }

        // 巡航≈0 缓停时不做 0.2 抬升：否则减速段末端被抬成 0.2 儒行
        if (global_result.goal_dis > Config_.FLAGS_goal_reached_threshold &&
            !cruise_zero)
        {
            if (last_point.speed <= 0 && reference_direction == kRefDirReverse)
            {
                last_point.speed = std::min(-0.2, last_point.speed);
            }
            if (last_point.speed >= 0 && reference_direction == kRefDirForward)
            {
                last_point.speed = std::max(0.2, last_point.speed);
            }
        }
        if (last_point.angle < -kMaxSteerAngleDeg)
        {
            last_point.angle = -kMaxSteerAngleDeg;
        }
        if (last_point.angle > kMaxSteerAngleDeg)
        {
            last_point.angle = kMaxSteerAngleDeg;
        }
        last_point.s = cur_path[i].s();
        last_point.relative_time = 0.0;
        last_point.x = cur_path[i].get_x();
        last_point.y = cur_path[i].get_y();
        last_point.d = 0.0;
        // std::cout << "last_point.speed............" << last_point.speed <<
        //         "last_point.x............" << last_point.x <<
        //         "last_point.y............" << last_point.y <<
        //         std::endl;

        plan_2ctrl_msg.trajectory_points.push_back(last_point);
    }

    // 泊车模式 FillPlan2CtrlHeaderFromBestPath 不更新 v；补上轨迹首点速度，
    // 避免 TRACK_NEAR_STOP 的 cmd 判定读到残留旧值误报。
    if (!plan_2ctrl_msg.trajectory_points.empty())
    {
        plan_2ctrl_msg.v = plan_2ctrl_msg.trajectory_points.front().speed;
    }
}

void LaneFollowPlanner::FillDrivingModeTrajectory(std::shared_ptr<Frame> frame)
{
    std::cout << "[" << scenario_type_ << "] FillDrivingMode plan_mode=2" << std::endl;
    plan_2ctrl_msg.plan_mode = kPlanModeDriving;
    for (size_t i = 0; i < best_path.size(); i++)
    {
        const auto &bp = best_path[i];
        vehicle_plan::TrajectoryPoint ctrl_pt;
        ctrl_pt.a = bp.a;
        ctrl_pt.s = bp.s;
        ctrl_pt.relative_time = bp.relative_time;
        ctrl_pt.x = bp.x;
        ctrl_pt.y = bp.y;
        ctrl_pt.d = bp.d;
        if (reference_direction == kRefDirReverse)
        {
            ctrl_pt.angle = -AckermannAngleDeg(bp.kappa);
            ctrl_pt.yaw = bp.theta + M_PI;
            ctrl_pt.speed = std::min(-Config_.default_init_speed, -bp.v);
        }
        else
        {
            ctrl_pt.angle = AckermannAngleDeg(bp.kappa);
            ctrl_pt.yaw = bp.theta;
            ctrl_pt.speed = std::max(Config_.default_init_speed, bp.v);
        }
        plan_2ctrl_msg.trajectory_points.push_back(ctrl_pt);

    }
}

void LaneFollowPlanner::FillPlan2CtrlHeaderFromBestPath()
{
    if (Config_.FLAGS_plan_mode)
    {
        // 泊车模式不跑 Lattice，best_path 为空；FillParkingModeTrajectory 已填充 plan_2ctrl_msg
        return;
    }

    init_lon_state = best_path[0].s;
    plan_2ctrl_msg.path_point_num = best_path.NumOfPoints();
    plan_2ctrl_msg.current_path_num = best_path.NumOfPoints();
    plan_2ctrl_msg.present_index = 1;
    plan_2ctrl_msg.total_path_num = best_path.NumOfPoints();
    plan_2ctrl_msg.x = best_path[1].x;
    plan_2ctrl_msg.y = best_path[1].y;

    if (reference_direction == kRefDirReverse)
    {
        plan_2ctrl_msg.angle = 57.3 * std::atan(Config_.wheel_base * best_path[0].kappa);
        plan_2ctrl_msg.yaw = best_path[0].theta + M_PI;
        plan_2ctrl_msg.v = std::min(-Config_.default_init_speed, -best_path[0].v);
    }
    else
    {
        plan_2ctrl_msg.angle = AckermannAngleDeg(best_path[0].kappa);
        plan_2ctrl_msg.yaw = best_path[0].theta;
        plan_2ctrl_msg.v = std::max(Config_.default_init_speed, best_path[0].v);
    }

    if (Config_.FLAGS_plan_mode && accumulated_s.back() - LP.get_stop_mode() < 0.01)
    {
        plan_2ctrl_msg.v = kParkingProtocolVelocity;
    }
}

LaneFollowPlanner::GateContext LaneFollowPlanner::EvaluateGateState() const
{
    GateContext gate;
    // gear_trigger 记录最近一次空档到目标档的边沿；车辆尚未运行时，空档也允许等待控制换档。
    gate.velocity_ok = std::abs(plan_2ctrl_msg.v) <= kAbnormalVelocityThreshold;
    gate.gear_aligned = true;
    gate.goal_reached = global_result.goal_dis < Config_.FLAGS_goal_reached_threshold;
    // 起点过远(11)/起始航向过大(18)不是可跟踪轨迹，必须先保持 102 等车辆重新摆正。
    gate.start_pose_ok =
        !cycle_status_.HasStatus(PLANNER_START_TOO_FAR) &&
        !cycle_status_.HasStatus(PLANNER_START_YAW_TOO_FAR);
    if (!gate.goal_reached)
    {
        // 起步允许“静止且空档”等待控制切档；运行中则要求最近一次档位边沿与参考方向一致。
        // 到达终点后跳过档位判断，统一进入 GoalReached 兜底和切段逻辑。
        gate.gear_aligned = (!ego_is_running && gear == 0) ||
                            gear_trigger == reference_direction;
    }
    gate.tracking_allowed = gate.velocity_ok && gate.gear_aligned &&
                            gate.start_pose_ok && !gate.goal_reached;
    return gate;
}

void LaneFollowPlanner::ApplySafetyOverridesBeforePublish(
    std::shared_ptr<Frame> frame, const std::array<double, 3> &actual_init_s,
    const std::array<double, 3> &actual_init_d,
    const std::pair<bool, double> &judge_boundary)
{
    double distance_to_route_end = 1e9;
    if (!reference_points.empty())
    {
        distance_to_route_end = std::hypot(
            vehicle_state.x - reference_points.back().get_x(),
            vehicle_state.y - reference_points.back().get_y());
    }
    const bool near_task_goal =
        global_result.goal_dis <= Config_.FLAGS_goal_reached_threshold ||
        distance_to_route_end <= Config_.FLAGS_goal_reached_threshold;
    const bool parking_lateral_error =
        std::abs(actual_init_d[0]) > kParkingLateralErrorLimit;
    const bool parking_yaw_error =
        std::abs(global_result.yaw_error) >= kParkingYawErrorHardLimit;

    // 泊车横向/航向误差过大 → 强制 102；只有横向误差才对应状态22。
    if (Config_.FLAGS_plan_mode == true && !near_task_goal &&
        (parking_lateral_error || parking_yaw_error))
    {
        s_gap = 0;
        plan_2ctrl_msg.plan_mode = kPlanModeMinimalClosedLoop;
        if (parking_lateral_error &&
            !cycle_status_.HasStatus(PLANNER_OBSTACLE_STOP_NEED_DETOUR) &&
            !cycle_status_.HasStatus(PLANNER_DETOUR_NOT_ENOUGH))
        {
            ReportPlannerStatus(PLANNER_PARKING_LATERAL_ERROR,
                                PlannerFaultSource::kSafetyParking);
        }
        SetCycleOutcome(CycleOutcomeReason::kSafetyParkingError,
                        std::string("SafetyGate ParkingError |d|=") +
                            std::to_string(std::abs(actual_init_d[0])) +
                            " yaw_err=" + std::to_string(global_result.yaw_error));
    }

    // 行车越界 → 102（状态 21）
    if (judge_boundary.first == true && Config_.FLAGS_plan_mode == false )
    {
        s_gap = 0;
        plan_2ctrl_msg.plan_mode = kPlanModeMinimalClosedLoop;
        if (!cycle_status_.HasStatus(PLANNER_OBSTACLE_STOP_NEED_DETOUR) &&
            !cycle_status_.HasStatus(PLANNER_DETOUR_NOT_ENOUGH))
        {
            ReportPlannerStatus(EGO_OFF_LINE, PlannerFaultSource::kSafetyOffLane);
        }
        SetCycleOutcome(CycleOutcomeReason::kSafetyOffLane,
                        std::string("SafetyGate OffLane boundary_l=") +
                            std::to_string(judge_boundary.second));
    }
}

void LaneFollowPlanner::MaybePublishPathVisualization()
{
    // 直接显示本周期实际发给控制的轨迹：plan_2ctrl_msg 已经过 Gate，
    // 包含行车 Lattice 轨迹、泊车参考线轨迹以及 102 最小闭环。
    // 原来发布 best_path：泊车模式 best_path 为空、故障/回退时又会被跳过，
    // 导致可视化与实际控制轨迹不一致。
    if (!cycle_outcome_.published || plan_2ctrl_msg.trajectory_points.empty())
    {
        return;
    }

    traj_points_.poses.clear();
    traj_points_.header.frame_id = Frame_id;
    traj_points_.header.stamp = ros::Time::now();

    for (const auto &ctrl_pt : plan_2ctrl_msg.trajectory_points)
    {
        geometry_msgs::PoseStamped pose_stamp;
        pose_stamp.header = traj_points_.header;
        pose_stamp.pose.position.x = ctrl_pt.x;
        pose_stamp.pose.position.y = ctrl_pt.y;
        pose_stamp.pose.position.z = 0.0;
        if (std::isfinite(ctrl_pt.yaw))
        {
            const double half_yaw = 0.5 * ctrl_pt.yaw;
            pose_stamp.pose.orientation.z = std::sin(half_yaw);
            pose_stamp.pose.orientation.w = std::cos(half_yaw);
        }
        else
        {
            pose_stamp.pose.orientation.w = 1.0;
        }
        traj_points_.poses.push_back(pose_stamp);
    }
    waypoints_vis_pub_.publish(traj_points_);
}

void LaneFollowPlanner::RecordEndCyclePointFromBestPath()
{
    if (Config_.FLAGS_plan_mode)
    {
        return;  // 泊车模式 best_path 为空
    }

    global_result.end_cycle_point.x = best_path.back().x;
    global_result.end_cycle_point.y = best_path.back().y;
    global_result.end_cycle_point.theta = best_path.back().theta;
    global_result.end_cycle_point.kappa = best_path.back().kappa;
    global_result.end_cycle_point.v = best_path.back().v;
    global_result.end_cycle_point.a = best_path.back().a;
    global_result.end_cycle_point.s = best_path.back().s;
}

void LaneFollowPlanner::PublishGateFallback(std::shared_ptr<Frame> frame,
                                                double plan_s,
                                                const GateContext &gate)
{
    ego_is_running = false;
    if (!gate.velocity_ok)
    {
        // 发布 102 会把消息头速度改成当前车速，必须先保存被拒绝的规划速度供诊断。
        const double rejected_cmd_v = plan_2ctrl_msg.v;
        PublishMinimalTrajectory(frame, kFrameTagAbnormalVelocity,
                                    "AbnormalVelocity→MinimalClosedLoop",
                                    true, true, true);
        if (!cycle_status_.HasStatus(PLANNER_START_YAW_TOO_FAR) &&
            !cycle_status_.HasStatus(PLANNER_START_TOO_FAR) &&
            !cycle_status_.HasStatus(PLANNER_DETOUR_NOT_ENOUGH) &&
            !cycle_status_.HasStatus(PLANNER_OVERTAKE_NOT_ENOUGH))
        {
            ReportPlannerStatus(PLANNER_LATERAL_NO_SOLUTION,
                                PlannerFaultSource::kGateAbnormalVelocity);
        }
        SetCycleOutcome(CycleOutcomeReason::kAbnormalVelocity,
                        std::string("|cmd_v|=") + std::to_string(std::abs(rejected_cmd_v)) +
                            " > thr=" + std::to_string(kAbnormalVelocityThreshold));
        return;
    }

    if (!gate.start_pose_ok)
    {
        // 保持最小闭环，不把异常起点状态下生成的 Lattice 轨迹交给控制。
        const int status = cycle_status_.EffectiveStatus();
        PublishMinimalTrajectory(frame, kFrameTagStartPoseInvalid,
                                 "StartPoseInvalid→MinimalClosedLoop", true, true);
        SetCycleOutcome(
            CycleOutcomeReason::kStartPoseInvalid,
            std::string("planner_status=") + std::to_string(status) +
                " yaw_error=" + std::to_string(global_result.yaw_error) +
                " limit_deg=" +
                std::to_string(kDrivingStartYawErrorLimitDeg) +
                " ref_dir=" + std::to_string(reference_direction));
        return;
    }

    if (gate.goal_reached)
    {
        // 终点优先于档位不一致：先保持 102，再由统一切段逻辑决定下一参考线或任务完成。
        PublishMinimalTrajectory(frame, kFrameTagGoalReached,
                                    "GoalReached→MinimalClosedLoop",
                                    true, false);
        UpdateSegmentOrDetourAfterFallback(
            frame, FallbackSegmentPolicy::kGearMisaligned, plan_s);
        SetCycleOutcome(CycleOutcomeReason::kGoalReached,
                        std::string("goal_dis=") +
                            std::to_string(global_result.goal_dis) +
                            " < thr=" +
                            std::to_string(Config_.FLAGS_goal_reached_threshold));
        return;
    }

    PublishMinimalTrajectory(frame, kFrameTagGearMisaligned,
                                "GearMisaligned→MinimalClosedLoop",
                                true, false);
    UpdateSegmentOrDetourAfterFallback(
        frame, FallbackSegmentPolicy::kGearMisaligned, plan_s);

    std::string why =
        "need gear_aligned=True; got trigger=";
    why += std::to_string(gear_trigger);
    why += " gear=";
    why += std::to_string(gear);
    why += " ref_dir=";
    why += std::to_string(reference_direction);
    why += " ego_running=";
    why += ego_is_running ? "1" : "0";
    SetCycleOutcome(CycleOutcomeReason::kGearMisaligned, why);
}

void LaneFollowPlanner::PublishGateTracking(
    std::shared_ptr<Frame> frame, double plan_s,
    const std::array<double, 3> &actual_init_s,
    const std::array<double, 3> &actual_init_d,
    const std::pair<bool, double> &judge_boundary)
{
    ApplySafetyOverridesBeforePublish(frame, actual_init_s, actual_init_d, judge_boundary);
    PublishAndRecordControl(ctrl_pub, plan_2ctrl_msg, frame.get());
    MarkCtrlPublished();
    if (gear_trigger == reference_direction)
    {
        ego_is_running = true;
    }
    global_result.lon_speed_error = vehicle_state.v - plan_2ctrl_msg.v;
    s_gap = plan_s > kShortPlanSThreshold
                ? 0
                : (global_result.goal_dis >= kGoalFarForSGapBump ? s_gap + 1 : s_gap);

    const bool safety_hold =
        cycle_outcome_.reason == CycleOutcomeReason::kSafetyParkingError ||
        cycle_outcome_.reason == CycleOutcomeReason::kSafetyOffLane;
    if (safety_hold)
    {
        SetCycleOutcome(cycle_outcome_.reason, cycle_outcome_.why);
        return;
    }
    if (cycle_outcome_.reason == CycleOutcomeReason::kParkingFillInvalid)
    {
        SetCycleOutcome(cycle_outcome_.reason, cycle_outcome_.why);
        return;
    }

    cycle_cruise_speed_ = frame->planning_target.cruise_speed();
    const double abs_cmd = std::abs(plan_2ctrl_msg.v);
    const double abs_cruise = std::abs(cycle_cruise_speed_);
    const bool obs_near_stop = global_result.stop_dis < kTrackingNearStopObsDis;
    // 泊车协议假高速不参与 |cmd_v| 近停判定，改看 cruise / 障碍停距 / goal
    const bool parking_protocol_v =
        Config_.FLAGS_plan_mode && abs_cmd > kAbnormalVelocityThreshold * 0.5;
    const bool cmd_near_stop = !parking_protocol_v && abs_cmd < kTrackingNearStopCmdV;
    const bool cruise_near_stop = abs_cruise < kTrackingNearStopCruiseV;
    const bool goal_near_stop = global_result.goal_dis < Config_.FLAGS_goal_reached_threshold;

    if (cmd_near_stop || cruise_near_stop || obs_near_stop || goal_near_stop)
    {
        // 跟踪路径也会贴障近停：保持/升到 19，供决策进 OBSTACLE_STOP。
        // Gate 在 hold_obstacle_fault 时不再用 SUCCESS 冲掉 19，避免 primary_fault 跳变。
        if (obs_near_stop && !accumulated_s.empty() && LP.get_obs_mode() &&
            !Config_.FLAGS_enable_detour &&
            LP.get_stop_s() <= kTrackingNearStopObsDis &&
            std::abs(LP.get_stop_mode() - accumulated_s.back()) > Config_.FLAGS_goal_reached_threshold &&
            !cycle_status_.HasStatus(PLANNER_START_YAW_TOO_FAR) &&
            !cycle_status_.HasStatus(PLANNER_DETOUR_NOT_ENOUGH) &&
            !cycle_status_.HasStatus(PLANNER_OVERTAKE_NOT_ENOUGH))
        {
            ReportPlannerStatus(PLANNER_OBSTACLE_STOP_NEED_DETOUR,
                                PlannerFaultSource::kTrackingObstacle);
            s_gap = 0;
        }

        std::string why = "track_but_near_stop";
        if (cmd_near_stop)
        {
            why += " |cmd_v|<";
            why += std::to_string(kTrackingNearStopCmdV);
        }
        if (cruise_near_stop)
        {
            why += " |cruise|<";
            why += std::to_string(kTrackingNearStopCruiseV);
        }
        if (obs_near_stop)
        {
            why += " stop_dis<";
            why += std::to_string(kTrackingNearStopObsDis);
        }
        if (goal_near_stop)
        {
            why += " goal_dis<";
            why += std::to_string(Config_.FLAGS_goal_reached_threshold);
        }
        why += " plan_s=";
        why += std::to_string(plan_s);
        SetCycleOutcome(CycleOutcomeReason::kTrackingNearStop, why);
        return;
    }

    SetCycleOutcome(CycleOutcomeReason::kTracking,
                    std::string("plan_mode=") + std::to_string(plan_2ctrl_msg.plan_mode) +
                        " plan_s=" + std::to_string(plan_s));
}

// Gate 只负责流程编排：计算门控状态，然后进入两个互斥发布出口。
void LaneFollowPlanner::GateAndPublishLatticeTrajectory(
    std::shared_ptr<Frame> frame, double plan_s,
    const std::array<double, 3> &actual_init_s,
    const std::array<double, 3> &actual_init_d,
    const std::pair<bool, double> &judge_boundary)
{
    // 19 首次出现后的保持窗口，以及“巡航≈0 且低速/空档”的统一停车策略：
    // 本周期即使 Fill 出了正常轨迹，也强制 102。
    UpdateObstacleStop19Hold();
    if (obstacle_stop_19_hold_active_ || CruiseZeroShouldDropTrajectory())
    {
        FillMinimalClosedLoopCtrlMsg();
    }

    const GateContext gate = EvaluateGateState();
    // if (gate.velocity_ok)
    // {
    //     global_result.planner_status = PLANNER_SUCCESS;
    // }
    // SyncGearIntentFromVehicleSpeed();

    // 先判断轨迹速度、档位和终点，再决定是否把有效轨迹交给控制。
    // 任何一个条件不满足都走同一个最小闭环出口，避免控制侧收到半成品轨迹。
    // 决策只看 primary_fault：障碍停车(19)/MQTT停(6)/绕障不足(24) 在条件未解除前
    // 不得被 tracking_allowed 写成 SUCCESS(0)，否则决策会在 OBSTACLE_STOP↔自动驾驶间跳变。
    if (gate.tracking_allowed)
    {
        SetCyclePhase(CyclePhase::kPublishing);
        const int st = cycle_status_.EffectiveStatus();
        const bool hold_obstacle_fault =
            (st == PLANNER_OBSTACLE_STOP_NEED_DETOUR ||
             st == PLANNER_MQTT_OBSTACLE_STOP) &&
            !Config_.FLAGS_enable_detour && LP.get_obs_mode() &&
            global_result.stop_dis < kNoObstacleStopDisSentinel &&
            global_result.stop_dis <=
                CurrentFollowDistance() +
                    std::max(0.0, Config_.FLAGS_follow_distance_hysteresis);
        const bool hold_detour_fault =
            (st == PLANNER_DETOUR_NOT_ENOUGH || st == PLANNER_OVERTAKE_NOT_ENOUGH) &&
            Config_.FLAGS_enable_detour;
        if (!hold_obstacle_fault && !hold_detour_fault)
        {
            // 从障碍停车态被 Gate 放开时，单独标出来源，避免只看到笼统的 tracking_allowed。
            if (st == PLANNER_OBSTACLE_STOP_NEED_DETOUR ||
                st == PLANNER_MQTT_OBSTACLE_STOP)
            {
                std::cout << "[gate.release_obstacle_stop] prev_st=" << st
                          << " obs_mode=" << LP.get_obs_mode()
                          << " stop_dis=" << global_result.stop_dis
                          << " follow_th="
                          << (Config_.FLAGS_follow_distance +
                              std::max(0.0, Config_.FLAGS_follow_distance_hysteresis))
                          << std::endl;
                ReportPlannerStatus(PLANNER_SUCCESS,
                                    PlannerFaultSource::kGateReleased);
            }
            else
            {
                ReportPlannerStatus(PLANNER_SUCCESS,
                                    PlannerFaultSource::kGateTracking);
            }
        }
        PublishGateTracking(frame, plan_s, actual_init_s, actual_init_d, judge_boundary);
    }
    else
    {
        SetCyclePhase(CyclePhase::kFallback);
        PublishGateFallback(frame, plan_s, gate);
    }
    MaybePublishPathVisualization();
    RecordEndCyclePointFromBestPath();
}

LatticePublishBranch LaneFollowPlanner::SelectLatticePublishBranch()
{
    if (Config_.FLAGS_plan_mode)
    {
        // 泊车协议不跑 Lattice，直接走 FillParkingTrajectory 发布；不再分支。
        return LatticePublishBranch::kValidTrajectory;
    }
    if (best_path.empty())
    {
        // Lattice 没有任何可用纵横组合（while 从未赋值）→ 返回空轨迹
        // 第一个采样点的 s 就已经 > s_ref_max → 一个点都没 emplace_back    
        return LatticePublishBranch::kSkippedNoLattice;
    }
    if (best_path.size() < kMinValidTrajectoryPoints)
    {
        // 车已接近 / 略过 accumulated_s.back()，剩余参考线长度只有几十厘米
        // 纵向曲线初速不小，0.1～0.3s 内 s 就越过 s_ref_max
        return LatticePublishBranch::kInvalidOrShort;
    }
    return LatticePublishBranch::kValidTrajectory;
}

void LaneFollowPlanner::RecordCycleTimingAndParkDebounce(
    const std::chrono::steady_clock::time_point &cycle_start_time)
{
    const auto after_time = std::chrono::steady_clock::now();
    global_result.computing_time =
        std::chrono::duration<double, std::milli>(after_time - cycle_start_time).count();

    // 仅真正跑过 Lattice 时刷新，避免抑制态误刷防抖窗
    if (use_what_planner != kPlannerModeLattice)
    {
        return;
    }
    if (cycle_status_.HasStatus(PLANNER_OBSTACLE_STOP_NEED_DETOUR) ||
        cycle_status_.HasStatus(PLANNER_MQTT_OBSTACLE_STOP))
    {
        obs_park_time_ = ros::Time::now();
    }
    if (cycle_status_.HasStatus(PLANNER_DETOUR_NOT_ENOUGH))
    {
        detour_park_time_ = ros::Time::now();
    }
    if (cycle_status_.HasStatus(PLANNER_OVERTAKE_NOT_ENOUGH))
    {
        detour_park_time_ = ros::Time::now();
    }
}

void LaneFollowPlanner::ProcessTrajectoryAndPublish(
    std::shared_ptr<Frame> frame, const TrajectoryPublishInput &input)
{
    global_result.current_point = vehicle_state;

    // 有解 / 无解 / 未跑 Lattice 分流
    const LatticePublishBranch branch = SelectLatticePublishBranch();
    switch (branch)
    {
    case LatticePublishBranch::kInvalidOrShort:
        ReportNoLatticeFault(input);
        HandleInvalidOrShortTrajectory(frame);
        break;
    case LatticePublishBranch::kValidTrajectory:
        PublishValidLatticeTrajectory(frame, input);
        break;
    case LatticePublishBranch::kSkippedNoLattice:
    {
        // 抑制 Lattice 仍需持续发送 102，避免控制侧因消息中断表现为“无原因停住”。
        const std::string why =
            cycle_outcome_.reason == CycleOutcomeReason::kSuppressedNoLattice
                ? cycle_outcome_.why
                : "SkippedNoLattice without prior suppress reason";
        ReportNoLatticeFault(input);
        SetCyclePhase(CyclePhase::kFallback);
        PublishMinimalTrajectory(frame, kFrameTagSuppressedNoLattice,
                                 "SuppressedNoLattice→MinimalClosedLoop", true);
        // 泊车贴终点时 best_path 为空会进入本分支。若只发 102 而不切段，
        // 已到达参考线终点却永远不会进入下一条参考线，形成原地死锁。
        if (Config_.FLAGS_plan_mode)
        {
            const MissionTransition transition =
                EvaluateMissionTransition(frame, FallbackSegmentPolicy::kInvalidOrShort);
            if (ApplyMissionTransition(frame, transition,
                                       FallbackSegmentPolicy::kInvalidOrShort))
            {
                break;
            }
        }
        SetCycleOutcome(CycleOutcomeReason::kSuppressedNoLattice, why);
        break;
    }
    }

    // 耗时 + 停车防抖时间戳
    RecordCycleTimingAndParkDebounce(input.cycle_start_time);
}

void LaneFollowPlanner::UpdateSandAreaForDumpLine(const std::shared_ptr<Frame> &frame)
{
    // 排土线动态过滤框（倒车挡墙临时方案，感知挡墙识别接入后废弃）：
    // 仅「开关打开 + 倒车 + 最后一条参考线」时以终点坐标和终点切向为基准生成矩形
    // （切向为路径方向、与档位无关；倒车时指向车尾/排土区一侧），
    // 完全落在框内的静态障碍（排土线）不参与障碍停车判定；条件不满足时清空关闭。
    const bool last_segment =
        frame->reference_lines.empty() ||
        frame->planning_status.ref_index >=
            static_cast<int>(frame->reference_lines.size()) - 1;
    if (!Config_.FLAGS_dump_line_filter_enable ||
        reference_direction != kRefDirReverse || !last_segment ||
        reference_points.empty())
    {
        ptr_path_time_graph_->set_sand_area({});
        sand_area_rect_.clear();
        gob_->set_sand_area_rect({});
        return;
    }

    const ReferencePoint &goal = reference_points.back();
    const double heading = goal.heading();
    const double cx = std::cos(heading);
    const double sy = std::sin(heading);
    const double nx = -sy;  // 左法向
    const double ny = cx;
    const double forward_dis = Config_.FLAGS_dump_line_filter_forward_dis;
    const double backward_dis = Config_.FLAGS_dump_line_filter_backward_dis;
    const double half_width = Config_.FLAGS_dump_line_filter_half_width;

    std::vector<Vec2d> rect;
    rect.reserve(4);
    auto add_corner = [&](double along, double side) {
        Vec2d p;
        p.set_x(goal.get_x() + along * cx + side * nx);
        p.set_y(goal.get_y() + along * sy + side * ny);
        rect.emplace_back(p);
    };
    add_corner(forward_dis, half_width);
    add_corner(forward_dis, -half_width);
    add_corner(-backward_dis, -half_width);
    add_corner(-backward_dis, half_width);
    ptr_path_time_graph_->set_sand_area(rect);
    sand_area_rect_ = rect;              // 同步可视化缓存
    gob_->set_sand_area_rect(rect);      // 同步障碍物显示（同一 MarkerArray 话题）
}

void LaneFollowPlanner::PlanWithReference(std::shared_ptr<Frame> frame)
{
    // =====================================================================
    // 主规划路径（进入条件：CanEnterMainPlan —— 有参考线 + GPS 固定解）
    // 流水线：障碍采集 → 轨迹拼接 → 前进/倒车参数 → 两套 Frenet → ST 图
    //        → 场景决策（绕障/会车/障碍停车，只改权重）→ Lattice → 发布
    // 设计意图：用 ST 事实改 Lattice 代价/限速，而不是直接改控制输出。
    // =====================================================================

    // lon_decision_horizon：纵向决策视界(m)，传给 Lattice 限制采样长度
    // line_cur_index：规划起点在全局参考线上的匹配下标；初值占位，匹配前会置 0 再回写
    double lon_decision_horizon = 50;
    int line_cur_index = 1;

    detour_obs_vec_.clear();

    global_result.stop_dis = 10000.0; // 本周期默认「无近障」，后续 UpdateObstacleStopInfo 覆写

    // -------------------- 1) 障碍采集 --------------------
    auto beforeTime = std::chrono::steady_clock::now(); // 周期计时，供 computing_time / 停车防抖
    std::vector<const Obstacle *> obstacles;            // ST 图 + Lattice 碰撞评价输入
    bool obs_flag = gob_->setAllObstacles();
    if (obs_flag)
    {
        for (size_t i = 0; i < all_obs_.size(); i++)
        {
            obstacles.emplace_back(&all_obs_[i]);
        }
    }
    global_result.obs_num = obstacles.size();
    // std::cout << "obstacles size :" << obstacles.size() << "obs_flag:" << obs_flag << std::endl;
    global_result.original_obs_num = gob_->obs_num_;
    //--------------------------------------------------END----------------------------------------------
    // std::cout <<"best_path.size()" <<best_path.size() << std::endl;

    // -------------------- 2) 轨迹拼接 → 规划起点 --------------------
    // 行车：从上一帧 best_path 接起点，保证与历史轨迹连续，避免每帧从车体重开抖动；
    // 泊车：不拼接，起点直接取车态 + 0.1s 前瞻（B 方案）。
    //
    // 泊车为什么必须跳过拼接：泊车发布给控制的是「泊车参考线 + 平滑速度剖面」路径，而拼接源是
    // 上一周期的 best_path（泊车下纵向采样目标速度为 0，现场 plan_s≈0.3m）。车按剖面以
    // 0.7~1.4m/s 行驶会很快跑出 best_path → 拼接窗口锚在旧轨迹上 → 规划起点漂移数米
    // （实测 2.8~7.5m，倒车时会落到车头前方）。而障碍停点 / goal_dis / 近停判定全部以规划
    // 起点为基准 → 车头前方约 2m 的障碍被算成"起点前 0.6m" → 落进停车带 → 停点被夹到起点 →
    // Lattice 纵向采样全灭 → 102（现象："倒车中被前向障碍物影响而停住"）。
    // 泊车路径的连续性由参考线保证，故起点直接用"车态 + 0.1s 前瞻"。
    // 开关：FLAGS_parking_skip_stitching=0 可退回旧行为（仍带下面的偏移兜底）。
    // 判据与实际发布源对齐：绕障会强制 FLAGS_plan_mode=false → 发布源回到 best_path → 保持拼接。
    const bool skip_stitching =
        (Config_.FLAGS_parking_skip_stitching != 0) && (Config_.FLAGS_plan_mode == true) &&
        !frame->planning_target.enable_detour();
    plan_start_from_vehicle_ = skip_stitching; // 供第 4 步补算横向误差（见下方注释）
    if (skip_stitching)
    {
        ComputeReinitStitchingTrajectory(0.1, vehicle_state);
        global_result.replan_required = true; // 控制侧仅记日志，无行为副作用
        s_gap = 0;                            // 拼接不再使用，清掉短轨迹计数
        std::cout << "[stitch.skip] parking mode: plan start from vehicle state, offset="
                  << std::hypot(vehicle_state.x - x_init, vehicle_state.y - y_init)
                  << " (FLAGS_parking_skip_stitching=1)" << std::endl;
    }
    else
    {
        ComputeStitchingTrajectory(vehicle_state, (ros::Time::now() - init_time_).toSec(), 0.1, 20,
                                   true, best_path);

        // ---- 拼接起点合理性兜底（行车模式保护）----
        // 拼接窗口锚在"旧轨迹"上时，规划起点可能落到车体之外数米；此时所有以规划起点为基准的
        // 几何（障碍停点、goal_dis、近停判定）都会整体偏移。偏移超过阈值就从车态重新起算
        // （与"无上一周期轨迹"时同一兜底路径）。
        const double stitch_offset = std::hypot(vehicle_state.x - x_init, vehicle_state.y - y_init);
        const double max_stitch_offset = std::max(0.0, Config_.FLAGS_stitch_max_vehicle_offset);
        if (max_stitch_offset > 0.0 && stitch_offset > max_stitch_offset)
        {
            std::cout << "[stitch.reinit] plan_start too far from vehicle: offset=" << stitch_offset
                      << " > " << max_stitch_offset
                      << " → use origin car status (v=" << vehicle_state.v << ")" << std::endl;
            ComputeReinitStitchingTrajectory(0.1, vehicle_state);
            global_result.replan_required = true;
            s_gap = 0;
        }
    }
    if (v_init < Config_.default_init_speed)
    {
        v_init = Config_.default_init_speed; // 抬高过低初速，防纵向采样退化
    }
    // planning_init_point：拼接后的规划起点（Lattice/ST 真正从此开采样）
    InitialConditions planning_init_point = {
        d0,                 // 初始的横向偏移值 [m]
        dd0,                // 初始的横向速度 [m/s]
        ddd0,               // 初始的横向加速度 [m/s^2]
        init_lon_state,     // 初始的纵向值[m]
        ds0,                // 初始的纵向速度[m/s]
        dds0,               // 初始的纵向加速度[m/ss]
        init_relative_time, // 规划起始点的时间
        x_init,
        y_init,
        z_init,
        v_init,
        a_init,
        theta_init,
        kappa_init,
        dkappa_init,
    };

    // -------------------- 3) 前进/倒车限速与障碍几何参数 --------------------
    // 倒车更慢、用后悬作忽略距；末段碰撞距收紧到 1.0，中间段用 1.5*车长
    const bool driving_forward = reference_direction == kRefDirForward;
    double speed_limit = driving_forward
                              ? std::min(kParkingProtocolVelocity, default_cruise_speed)
                              : std::min(2.77, std::max(1.0, default_reverse_cruise_speed));
    Config_.FLAGS_weight_centripetal_acceleration = driving_forward
                                                        ? std::max(2.0, v_init * 2.3)
                                                        : std::max(1.5, (v_init / 0.9) * 2.2);
    Config_.obstacle_ignore_distance = driving_forward
                                           ? Config_.front_edge_to_center + 0.1
                                           : Config_.back_edge_to_center + 0.1;
    Config_.FLAGS_cur_gear = driving_forward;
    // LaneFollow 当前只规划 Frame 选中的单条参考线，因此该线就是任务末段。
    Config_.obstacle_collision_distance = 1.0;

    plan_2ctrl_msg.replan_required = global_result.replan_required;

    best_path.Clear(); // 清空旧轨迹，本周期重新求解

    // -------------------- 4) 两套参考匹配 + Frenet --------------------
    // 链路：规划起点 → 全线 MatchToPath_Fast 写出 line_cur_index
    //      → 以该索引切 local_ReferenceLine → 真实车态在局部窗上 MatchToPath
    //
    // line_cur_index：规划起点在全局 reference_points 上的匹配下标（一般为最近点前一点）。
    //   用途：① 切局部参考窗；② 泊车填点取该处限速/截路径做速度剖面。
    //
    // cur_*：规划起点 × 全局线 → cur_init_s/d，与 accumulated_s / Lattice 纵向系一致
    //        （ST 窗口、会车 d、停距 s_min）
    // actual_*：真实车态 × 局部线 → 车道误差、航向差、goal_dis、横向过大限速、越界门控
    // local_ReferenceLine：全线在 line_cur_index 附近的窗口拷贝（后50点~前400点），
    //   点上全局 s 不变；缩短匹配范围，避免长弯/回头段误配远处相似点。
    //
    // 为何输入不同：cur 必须先吃全线才能定全局索引并切窗；actual 在已锚定的局部窗上
    // 做车态诊断更稳，且与后续 ST/越界/绕障恢复用的是同一段 local 线。
    line_cur_index = 0; // 本周期从线头起搜；MatchToPath_Fast 会回写为匹配索引
    ReferencePoint cur_matched_point = PathMatcher::MatchToPath_Fast(reference_points, planning_init_point.x_init, planning_init_point.y_init,
                                                                        planning_init_point.theta_init, line_cur_index);

    // 以 line_cur_index 为中心截 [idx-50, idx+400)，得到局部参考线
    std::vector<ReferencePoint> local_ReferenceLine = narrow_road_.getLoclaReferenceLine(reference_points, line_cur_index);
    // 防御：窗口切片为空（退化参考线）时退回全线，避免 MatchToPath 空输入崩溃
    if (local_ReferenceLine.empty())
    {
        local_ReferenceLine = reference_points;
    }

    ReferencePoint actual_matched_point = PathMatcher::MatchToPath(local_ReferenceLine, vehicle_state.x, vehicle_state.y, true, vehicle_state.theta);
    std::array<double, 3> actual_init_s;
    std::array<double, 3> actual_init_d;
    InitialConditions actual_init_point = {
        d0,                 // 初始的横向偏移值 [m]
        dd0,                // 初始的横向速度 [m/s]
        ddd0,               // 初始的横向加速度 [m/s^2]
        init_lon_state,     // 初始的纵向值[m]
        ds0,                // 初始的纵向速度[m/s]
        dds0,               // 初始的纵向加速度[m/ss]
        init_relative_time, // 规划起始点的时间
        vehicle_state.x,
        vehicle_state.y,
        z_init,
        vehicle_state.v,
        vehicle_state.a,
        vehicle_state.theta,
        vehicle_state.kappa,
        dkappa_init,
    };

    ComputeMethod::ComputeInitFrenetState(actual_matched_point, actual_init_point, &actual_init_s, &actual_init_d);
    // std::cout << "d0------+++-----++ : " << actual_init_d[0] << std::endl;
    global_result.ego_lane_error = actual_init_d[0];

    // ---- 横向/纵向控制误差上报（泊车"不拼接"时的补算）----
    // 拼接路径里这两个量在 ComputeStitchingTrajectory 内以"上一周期轨迹"为基准计算；泊车走
    // B 方案（plan_start_from_vehicle_）后没有上一周期轨迹，不补算的话 CSV 的 control_lat_error
    // 会恒为 0，无法判断"规划目标 vs 实际"。泊车发布给控制的就是「参考线 + 平滑速度剖面」路径
    // （横向目标 d=0），故横向误差 = 车态相对参考线的 d − 目标 d（左正，与拼接时符号约定一致）。
    if (plan_start_from_vehicle_)
    {
        const double d_actual = actual_init_d[0];
        const double d_target = 0.0; // 泊车横向目标 = 参考线本身
        plan_2ctrl_msg.latError_dis = d_actual - d_target;
        global_result.lateral_mpc_error = d_actual - d_target;
        global_result.longitudinal_error = 0.0; // 起点即车位（无历史轨迹可比），纵向误差按 0
    }
    global_result.goal_dis = accumulated_s.back() - actual_init_s[0];
    global_result.yaw_error =
        57.3 * std::abs(common::math::NormalizeAngle(
            actual_matched_point.heading() - actual_init_point.theta_init));
    const double start_yaw_limit_deg =
        Config_.FLAGS_plan_mode ? kParkingYawErrorHardLimit
                                : kDrivingStartYawErrorLimitDeg;
    if (global_result.yaw_error > start_yaw_limit_deg)
    {
        ReportPlannerStatus(PLANNER_START_YAW_TOO_FAR,
                            PlannerFaultSource::kFrenetStartYaw);
        std::cout << "[start_pose.reject] yaw_error=" << global_result.yaw_error
                  << " > limit=" << start_yaw_limit_deg
                  << " ref_dir=" << reference_direction << std::endl;
    }

    std::cout << "actual_init_s: " << actual_init_s[0]
              << " actual_init_d: " << actual_init_d[0]
              << " actual_init_d_prime: " << actual_init_d[1]
              << " actual_init_d_pprime: " << actual_init_d[2]
              << std::endl;

    //----------------------判断车辆是否超出道路边界-----------------------（暂未使用）
    // 判断车辆轮廓是否超出道路边界---使用车辆当前的位置（车辆状态信息，非规划起点信息）
    //  新实例path_time或用已创建的
    // auto path_time = std::make_shared<PathTimeGraph>();
    // judge_boundary：发布阶段越界门控用；本处只计算
    std::pair<bool, double> judge_boundary = ptr_path_time_graph_->is_ExceedBoundary(vehicle_state.x, vehicle_state.y,
                                                                                        vehicle_state.theta, local_ReferenceLine);
    //----------------------END----------------------------------------------------

    std::array<double, 3> cur_init_s;
    std::array<double, 3> cur_init_d;
    ComputeMethod::ComputeInitFrenetState(cur_matched_point, planning_init_point, &cur_init_s, &cur_init_d);
    std::cout << "cur_init_s: " << cur_init_s[0]
              << " cur_init_d: " << cur_init_d[0]
              << " cur_init_d_prime: " << cur_init_d[1]
              << " cur_init_d_pprime: " << cur_init_d[2]
              << std::endl;

    // -------------------- 5) PathTimeGraph：时空障碍事实 --------------------
    // 产出：is_follow / left_avoid / right_avoid / is_meeting / 停距 / 绕障轮廓
    // 先把本周期绕障模式写入 PathTimeGraph（区别于普通绕障：超车需更大横向净空），
    // 再 init()，这样 SetupObstacles → CanAvoidObstacle 的左右可通过性按模式取值。
    cycle_is_overtaking_ =
        frame->planning_status.detour_source == static_cast<int>(DetourSource::OVERTAKING);
    global_result.detour_is_overtake = cycle_is_overtaking_;
    // ptr_path_time_graph_->set_detour_mode(
    //     cycle_is_overtaking_ ? PathTimeGraph::DetourMode::OVERTAKE
    //                          : PathTimeGraph::DetourMode::DETOUR);
    ptr_path_time_graph_->set_pose_data(vehicle_state.x, vehicle_state.y, reference_points.back().get_x(), reference_points.back().get_y());
    // 排土线动态过滤框：每周期重算，init 前写入（倒车末段才有值）
    UpdateSandAreaForDumpLine(frame);
    // 搜索范围不超过当前参考线终点，终点外障碍不进入停车/QP/ST统计。
    const double path_search_end_s =
        std::min(cur_init_s[0] + 100.0, accumulated_s.back() + 60.0);
    ptr_path_time_graph_->init(obstacles, local_ReferenceLine, cur_init_s[0], path_search_end_s, // 前瞻多少m lon_decision_horizon
                                0.0, Config_.dynamic_obs_predict_time, cur_init_d, narrow_road_, v_init);
    // ptr_path_time_graph_->set_region_id(current_region_id_);

    // std::cout << "d0------+++----- : " << cur_init_d[0] << std::endl;
    // 跟车标志
    global_result.car_following_model = ptr_path_time_graph_->is_follow();

    // -------------------- 6) 场景决策（改权重/状态码，不发控制）--------------------
    // 先算停障 id，再决策：绕障只由决策下发 enable_detour 触发（方案 B 已取消）
    // 绕障：降纵向碰撞权重、判空隙、连续确认结束
    // 会车：与绕障互斥；右偏 -0.5m + 按 d 三段调横向权重
    // 障碍停车：算 stop_dis，供抑制规划与触发绕障
    UpdateObstacleStopInfo(cur_init_s);
    ApplyDetourDecision(frame, local_ReferenceLine);
    ApplyMeetingDecision(frame, cur_init_d);

    // 上一周期的保持状态必须有本周期事实支撑，避免障碍消失或绕障关闭后继续上报旧码。
    if (IsObstacleStopDistanceCleared(global_result.stop_dis))
    {
        ClearPlannerObstacleStatus();
    }
    if (!Config_.FLAGS_enable_detour)
    {
        ClearPlannerStatus(PLANNER_DETOUR_NOT_ENOUGH);
        ClearPlannerStatus(PLANNER_OVERTAKE_NOT_ENOUGH);
    }

    // -------------------- 7) Lattice 轨迹生成 --------------------
    GenerateLatticeTrajectory(frame, planning_init_point, speed_limit, obstacles,
                                lon_decision_horizon, actual_init_d);

    // -------------------- 8) 无解兜底 / 有解发布 --------------------
    TrajectoryPublishInput publish_input;
    publish_input.speed_limit = speed_limit;
    publish_input.actual_init_s = actual_init_s;
    publish_input.actual_init_d = actual_init_d;
    publish_input.judge_boundary = judge_boundary;
    publish_input.cycle_start_time = beforeTime;
    publish_input.line_cur_index = line_cur_index;
    ProcessTrajectoryAndPublish(frame, publish_input);
}

bool LaneFollowPlanner::ShouldPublishMinimalFallback() const
{
    // 非固定解定位且车辆仍挂挡时，持续发送当前车态以维持控制闭环。
    return gps_status != 42 && gear != 0;
}

void LaneFollowPlanner::PublishNonPlanningFallback(std::shared_ptr<Frame> frame,
                                                    const char *debug_tag)
{
    PublishMinimalTrajectory(frame, kFrameTagNonPlanningBranch, debug_tag, true);
}

void LaneFollowPlanner::HandleNonPlanningBranches(std::shared_ptr<Frame> frame)
{
    if (!set_reference || reference_points.empty())
    {
        SetCycleOutcome(CycleOutcomeReason::kNoReference,
                        !set_reference ? "set_reference=0" : "reference_points.empty");
    }
    else if (gps_status != 42)
    {
        SetCycleOutcome(CycleOutcomeReason::kNoGPS,
                        std::string("gps_status=") + std::to_string(gps_status) + " need=42");
    }

    if (ShouldPublishMinimalFallback())
    {
        PublishNonPlanningFallback(frame, "NonPlanning→MinimalClosedLoop");
        SetCycleOutcome(CycleOutcomeReason::kGpsClosedLoopFallback,
                        "NonPlanning gps!=42 && gear!=0 → keep ctrl closed-loop");
    }
    else if ((ros::Time::now() - obs_park_time_).toSec() > kClearObsInfoAfterSec)
    {
        global_result.stop_dis = 5000.0;
        global_result.peception_obstacles_min_s = 5000.0;
        global_result.peception_obstacles_min_l = 5000.0;
        global_result.mqtt_obstacles_min_s = 5000.0;
        global_result.mqtt_obstacles_min_l = 5000.0;
    }
}

void LaneFollowPlanner::FinalizeCycle(std::shared_ptr<Frame> frame)
{
    // 周期收尾：绕障轮廓可视化 → 状态码收敛 → 回写 Frame 给决策
    // 绕障由决策下发 enable_detour 触发（方案 B 已取消）
    if (Config_.FLAGS_enable_detour == true && !detour_obs_vec_.empty())
    {
        vehicle_plan::DetourObs detour_obs;
        for (auto obs : detour_obs_vec_)
        {
            vehicle_plan::stop_obs detour_obs_points;
            for (auto pt : obs)
            {
                vehicle_plan::Point point;
                point.x = pt.x();
                point.y = pt.y();
                point.speed = 0.0;
                point.yaw = 0.0;
                point.angle = 0.0;
                point.type = 0;
                detour_obs_points.obs_points.emplace_back(point);
            }
            detour_obs.obs_vec.emplace_back(detour_obs_points);
        }
        detour_obs_pub_.publish(detour_obs);
    }

    // 跟车中不向决策上报障碍停车(19/6)：跟随动态目标不是"需绕障停车"，
    // 避免决策侧误判为 OBSTACLE_STOP。
    if (follow_active_this_cycle_)
    {
        ClearPlannerStatus(PLANNER_OBSTACLE_STOP_NEED_DETOUR);
        ClearPlannerStatus(PLANNER_MQTT_OBSTACLE_STOP);
    }

    // 所有周期末状态映射集中在一个入口，避免 Finalize 中多处分支覆盖。
    ResolveFinalPlannerStatus();

    // 最终状态可能在本周期才映射出 19（例如未解状态→19），在这里补一次锁存判断
    UpdateObstacleStop19Hold();

    FollowStopRecoveryMetrics recovery_metrics;
    recovery_metrics.stop_dis = global_result.stop_dis;
    recovery_metrics.mqtt_min_s = global_result.mqtt_obstacles_min_s;
    recovery_metrics.stop_obs_id = global_result.obs_id.empty() ? "NAN" : global_result.obs_id;
    recovery_metrics.stop_obs_type = global_result.obs_type;
    recovery_metrics.car_following_model = global_result.car_following_model;
    // 交通规则侧已负责恢复 cruise/stop/task_status；此处仅用本周期障碍事实再清一次 status。
    const bool obstacle_stop_active =
        cycle_status_.HasStatus(PLANNER_OBSTACLE_STOP_NEED_DETOUR) ||
        cycle_status_.HasStatus(PLANNER_MQTT_OBSTACLE_STOP);
    if (ApplyObstacleStopRecovery(frame, CurrentFollowDistance(),
                                  Config_.FLAGS_follow_distance_hysteresis,
                                  &recovery_metrics, obstacle_stop_active, false))
    {
        ClearPlannerObstacleStatus();
    }

    // 状态已收敛：统一在此决定是否画红并 visualization_obs 一次
    PublishObstacleStopHighlight();

    // 每周期无条件提交一次，避免 cruise==0 时残留上一周期的故障码。
    CommitPlannerStatus(frame);

    // 任务完成只由 task_status 表达；planner_status=0 同时表示正常和完成，不能据此清参考线。
    if (frame->des_status_info.task_status == 3)
    {
        // 末段完成后清空本地参考线快照；PlanningCore 随后依据 task_status=3 持续调用 Stop()。
        set_reference = false;
        reference_points.clear();
        // std::cout << "完成" << std::endl;

        // return true;
    }
    local_result = global_result;

    // 更新规划结果，状态
    UpdatePlannerResult(frame);
    if (cycle_outcome_.reason == CycleOutcomeReason::kUnset)
    {
        SetCycleOutcome(CycleOutcomeReason::kSuppressedNoLattice,
                        "cycle completed without an explicit outcome");
    }
    else
    {
        // Finalize 统一刷新最终快照，避免日志混入上一阶段的旧状态。
        SetCycleOutcome(cycle_outcome_.reason, cycle_outcome_.why);
    }
    cycle_outcome_.task_status = frame->des_status_info.task_status;
    LogCycleOutcome();
}

bool LaneFollowPlanner::RunOnce(std::shared_ptr<Frame> frame)
{
    if (!ValidateInputs(frame))
    {
        cycle_outcome_ = CycleOutcome{};
        cycle_state_ = CycleState{};
        cycle_state_.phase = CyclePhase::kFallback;
        const char *why = (frame == nullptr) ? "frame=null" : "gob_=null";
        cycle_outcome_.reason = CycleOutcomeReason::kInputInvalid;
        cycle_outcome_.why = why;
        cycle_outcome_.published = false;
        LogCycleOutcome();
        return false;
    }

    // 1) 快照输入（参考线/车态/场景）并复位周期标志
    PrepareCycle(frame);
    // 2) 是否抑制 Lattice（贴障/绕障不足时间窗）
    SelectPlannerMode(frame);

    // 3) 主流程入口只判定一次。
    const bool main_plan_eligible = CanEnterMainPlan();
    if (main_plan_eligible)
    {
        SetCyclePhase(CyclePhase::kPlanning);
        PlanWithReference(frame);
    }
    else
    {
        SetCyclePhase(CyclePhase::kFallback);
        HandleNonPlanningBranches(frame);
    }

    // 4) 绕障发布 / 兜底 / 状态收敛 / 回写 Frame
    FinalizeCycle(frame);
    return true;
}

} // namespace planning
} // namespace zpollo
/*!
 * @file lane_follow_scene.cpp
 * @brief LaneFollow 绕障/会车/障碍停距与 Lattice 调用
 */

#include "lane_follow_planner.h"

#include <cmath>
#include <cstddef>
#include <iostream>
#include <limits>

#include "follow_stop_recovery.h"

namespace zpollo {
namespace planning {

void LaneFollowPlanner::ApplyDetourDecision(
    std::shared_ptr<Frame> frame,
    const std::vector<ReferencePoint> &local_reference_line)
{
    // ---- 绕障决策：只改权重/状态，不发控制 ----
    // 决策侧 enable_detour → Config_：后续 Lattice 权重、限速、detour_epsilon 都读此标志
    // （含强行超车：DynamicTrafficRule 已把 type=8 强行超车 映射为 enable_detour）
    // 注：mqtt_allow_detour_* 自动开绕障（方案 B）已取消，绕障只由决策下发 enable_detour。
    Config_.FLAGS_enable_detour = frame->planning_target.enable_detour();
    std::cout << "----------------------FLAGS_enable_detour----"
              << Config_.FLAGS_enable_detour
              << " (decision=" << frame->planning_target.enable_detour()
              << " obs_id=" << global_result.obs_id << ")" << std::endl;

    if (Config_.FLAGS_enable_detour == true)
    {
        // 超车与普通绕障底层是同一套绕障逻辑, 只是来源不同 → 分开上报状态 / 故障码
        const bool is_overtaking =
            frame->planning_status.detour_source == static_cast<int>(DetourSource::OVERTAKING);
        // 强制行车模式：泊车限宽/停点逻辑与绕障横向采样冲突
        Config_.FLAGS_plan_mode = false;
        detour_obs_vec_ = ptr_path_time_graph_->get_detour_obs(); // 供 Finalize 可视化绕障轮廓

        // 降纵向碰撞权重 → 给横向绕行自由度，避免死抱参考线刹停
        Config_.FLAGS_weight_lon_collision = 0.5;

        if (ptr_path_time_graph_->left_avoid() || ptr_path_time_graph_->right_avoid())
        {
            // ST 图判定左右有空隙 → 通知决策「正在绕障」
            Config_.FLAGS_enable_detour = true;
            // 反馈标志在 FinalizeCycle → UpdatePlannerResult 里按 detour_source 统一分开写
            global_result.detour_flag = true;
            std::cout << (is_overtaking ? "------可以超车-----" : "------可以绕障-----") << std::endl;
        }
        else
        {
            // 空间不足 → 超车报"超车空间不足", 普通绕障报"绕障空间不足"，供决策切人工/改策略
            std::cout << (is_overtaking ? "空间不足，无法超车" : "空间不足，无法绕障") << std::endl;
            if (is_overtaking)
            {
                ReportPlannerStatus(PLANNER_OVERTAKE_NOT_ENOUGH,
                                    PlannerFaultSource::kOvertakeSpaceInsufficient);
            }
            else
            {
                ReportPlannerStatus(PLANNER_DETOUR_NOT_ENOUGH,
                                    PlannerFaultSource::kDetourSpaceInsufficient);
            }
        }

        // 回到原车道可恢复：连续 >20 周期确认，防瞬时抖动误关绕障
        if (ptr_path_time_graph_->canRecoverDrive(vehicle_state.x, vehicle_state.y,
                                                    vehicle_state.theta, local_reference_line))
        {
            std::cout << (is_overtaking ? "------超车结束-----" : "------绕障结束-----") << std::endl;
            if (detour_count > 20)
            {
                Config_.FLAGS_enable_detour = false;
                frame->planning_target.set_enable_detour(false);
                frame->planning_status.detour_source = static_cast<int>(DetourSource::NONE);
                detour_count = 0;
            }
            else
            {
                detour_count++;
            }
        }
        else
        {
            detour_count = 0; // 一旦离开可恢复条件，计数清零重来
        }
    }
    else
    {
        detour_count = 0;
    }
}

void LaneFollowPlanner::ApplyMeetingDecision(
    std::shared_ptr<Frame> frame,
    const std::array<double, 3> &cur_init_d)
{
    // ---- 会车决策：与绕障互斥 ----
    // 绕障时横向已在偏航采样，再叠会车偏置会互相打架
    global_result.detour_flag = Config_.FLAGS_enable_detour;

    if (Config_.FLAGS_enable_detour == false)
    {
        recover_count = 0;
        frame->des_status_info.plan_status.detour_flag = false;
        // 正常行驶抬高纵向碰撞权重：优先跟停/减速，不轻易横漂
        Config_.FLAGS_weight_lon_collision = 100.5;

        if (ptr_path_time_graph_->is_meeting())
        {
            // 会车或近零巡航：参考线右偏 -0.5m，给对向留通道
            std::cout << "meet------" << std::endl;
            global_result.meeting_flag = true;
            // Config_.FLAGS_default_reference_line_offset = -0.5;
            // 按 cur_init_d[0] 三段调横向权重，避免侵占对向或左右抖
            // if (cur_init_d[0] < 0.1 && cur_init_d[0] > -0.52)
            // {
            //     // 已在偏置带附近：放松拉回，允许沿偏置带走
            //     Config_.FLAGS_weight_lateral_offset = 1.0;
            //     Config_.FLAGS_weight_lateral_derivative = 500.0;
            //     Config_.FLAGS_weight_lateral_second_order_derivative = 1000.0;
            // }
            // else if (cur_init_d[0] >= 0.1)
            // {
            //     // 偏左（占对向）：强拉回
            //     Config_.FLAGS_weight_lateral_offset = 4000.0;
            //     Config_.FLAGS_weight_lateral_derivative = 4000.0;
            //     Config_.FLAGS_weight_lateral_second_order_derivative = 60000000.0;
            // }
            // else if (cur_init_d[0] <= -0.52)
            // {
            //     // 偏右过多：放松，防左右抖
            //     Config_.FLAGS_weight_lateral_offset = 1.0;
            //     Config_.FLAGS_weight_lateral_derivative = 500.0;
            //     Config_.FLAGS_weight_lateral_second_order_derivative = 1000.0;
            // }
        }
        else
        {
            // 非会车：贴参考线，强横向约束
            global_result.meeting_flag = false;
            Config_.FLAGS_default_reference_line_offset = 0.0;
            Config_.FLAGS_weight_lateral_offset = 4000.0;
            Config_.FLAGS_weight_lateral_derivative = 4000.0;
            Config_.FLAGS_weight_lateral_second_order_derivative = 60000000.0;
        }
    }
    else
    {
        // 绕障中：关会车偏置；横向先放松以便绕行
        global_result.meeting_flag = false;
        Config_.FLAGS_default_reference_line_offset = 0.0;
        Config_.FLAGS_weight_lateral_offset = 1.0;
        Config_.FLAGS_weight_lateral_derivative = 500.0;
        Config_.FLAGS_weight_lateral_second_order_derivative = 2000.0;
        if (ptr_path_time_graph_->get_can_return_lane())
        {
            // 可持续回原车道：连续 >50 周期后强贴线，平滑收束绕障
            recover_count++;
            if (recover_count > 50)
            {
                Config_.FLAGS_weight_lateral_offset = 4000.0;
                Config_.FLAGS_weight_lateral_derivative = 4000.0;
                Config_.FLAGS_weight_lateral_second_order_derivative = 60000000.0;
            }
        }
        else
        {
            recover_count = 0;
        }
    }
    // std::cout << " ----canshu1------: " << Config_.FLAGS_weight_lateral_offset << std::endl;
}

void LaneFollowPlanner::UpdateObstacleStopInfo(const std::array<double, 3> &cur_init_s)
{
    // ---- 障碍停车信息：车前 s 窗口算最近停距 ----
    // 只写 stop_dis / obs_id，不在这里画 Marker。
    const double s_min = cur_init_s[0];
    const double s_max = s_min + 60.0; // 实际生效窗口：车前 60m
    const double obs_dis = ptr_path_time_graph_->Update_obs_stop_s(s_min, s_max);
    global_result.obs_type = ptr_path_time_graph_->get_obs_type();
    if (obs_dis <= s_max)
    {
        global_result.stop_dis = obs_dis - s_min; // 相对车后轴中心的停距
        // 当前挡路障碍实际使用的安全停距 gap（跟车状态窗口随场景分档联动）
        global_result.stop_gap = ptr_path_time_graph_->get_stop_gap();
        const std::string stop_obs_id = ptr_path_time_graph_->get_obs_id();
        // 进入阈值使用跟车距离，退出时增加回差，避免 GPS/MQTT 距离抖动引起模式反复切换。
        const double follow_exit_distance = FollowExitDistance(
            CurrentFollowDistance(), Config_.FLAGS_follow_distance_hysteresis);
        // 当前挡路障碍本身就是车辆类型时，保留跟车标志：
        // 感知车辆不依赖 mqtt 距离，不能用“mqtt 很远”把跟车清掉。
        const bool stop_obs_is_vehicle = IsVehicleObstacleType(global_result.obs_type);
        if (!stop_obs_is_vehicle &&
            ShouldClearCarFollowingModel(stop_obs_id, global_result.mqtt_obstacles_min_s,
                                         follow_exit_distance))
        {
            global_result.car_following_model = false;
        }
        global_result.obs_id =
            (!stop_obs_id.empty() && stop_obs_id != "NAN") ? stop_obs_id : "NAN";
    }
    else
    {
        // 窗口内无有效障碍：7777 表示前方清空（感知障碍消失 / 前车驶出窗口）
        global_result.obs_id = "NAN";
        global_result.stop_dis = kNoObstacleStopDisSentinel;
        global_result.stop_gap = 0.0;
        global_result.mqtt_obstacles_min_s = kNoObstacleStopDisSentinel;
        global_result.car_following_model = false;
    }

    // 障碍消失/无效：清掉上一挡路障碍的类型/速度，避免 FillParkingModeTrajectory 的
    // 跟车判断（obs_type_ 1/2/3 && obs_speed_ >= 1.0）沿用旧值继续按跟车处理
    // （旧值会让 cal_max_a 用已消失障碍的速度当 v_end、end_idx 按 stop_mode-1.5 截）。
    if (global_result.obs_id == "NAN")
    {
        obs_type_ = -100;
        obs_speed_ = 0.0;
    }
}

void LaneFollowPlanner::PublishObstacleStopHighlight()
{
    // 唯一可视化入口：状态已在 ResolveFinal 收敛后再决定高亮并画一次。
    if (!gob_)
    {
        return;
    }
    const std::string blocking_id =
        (!global_result.obs_id.empty() && global_result.obs_id != "NAN")
            ? global_result.obs_id
            : "";

    const bool in_detour = Config_.FLAGS_enable_detour;
    // obs_mode：Lattice 停车窗内挡路且未开绕障，直至停住或决策开启绕障
    const bool blocking_in_stop_range = LP.get_obs_mode() && !blocking_id.empty();
    const bool has_corridor_clip = false;
    // const bool has_corridor_clip =
    //     ptr_path_time_graph_ && ptr_path_time_graph_->HasCorridorClip(blocking_id);

    // 挡路停车阶段 + 有走廊裁剪：原始青、裁剪红；绕障后只红原始（绕障目标为完整障碍）
    const bool show_clip_contrast =
        blocking_in_stop_range && !in_detour && has_corridor_clip;

    if (ptr_path_time_graph_)
    {
        // 仅用于显示：本周期停距计算实际考虑到的障碍物（紫），
        // 停距最小的获胜切片（红）由 Update_obs_stop_s 记录的下标指定。
        gob_->set_considered_obs_ids(ptr_path_time_graph_->get_considered_obs_ids());
        gob_->set_nearest_viz_index(ptr_path_time_graph_->get_nearest_viz_index());
        // ptr_path_time_graph_->SyncCorridorClipViz(show_clip_contrast ? blocking_id : "");
    }

    std::string viz_obs_id = "NAN";
    if (in_detour && !blocking_id.empty())
    {
        viz_obs_id = blocking_id;
    }
    else if (blocking_in_stop_range && !has_corridor_clip && !blocking_id.empty())
    {
        viz_obs_id = blocking_id;
    }

    gob_->set_obs_id(viz_obs_id);
    gob_->visualization_obs();
}

void LaneFollowPlanner::GenerateLatticeTrajectory(
    std::shared_ptr<Frame> frame,
    InitialConditions &planning_init_point,
    double &speed_limit,
    const std::vector<const Obstacle *> &obstacles,
    double lon_decision_horizon,
    const std::array<double, 3> &actual_init_d)
{
    // ---- 轨迹生成：组 PlanningTarget + 调限速/采样带，再调 LatticePlan ----
    // use_what_planner==2 才跑；==100（SelectPlannerMode 抑制）时空过，后续兜底发 102。
    if (use_what_planner == kPlannerModeLattice)
    {
        // 强行超车与普通绕障共用底层，但限速策略相反：
        // 普通绕障压低速（缩短制动距），强行超车必须保持巡航速度才叫"超车"。
        const bool is_overtaking = cycle_is_overtaking_;
        // 初速下限：避免拼接过小 v_init 导致纵向采样退化
        if (v_init < Config_.default_init_speed)
        {
            v_init = Config_.default_init_speed;
        }

        global_result.planning_start_point.x = x_init;
        global_result.planning_start_point.y = y_init;
        global_result.planning_start_point.theta = theta_init;
        global_result.planning_start_point.kappa = kappa_init;
        global_result.planning_start_point.v = v_init;
        global_result.planning_start_point.a = a_init;

        if (v_init < 1.0)
        {
            Config_.FLAGS_weight_centripetal_acceleration = 2.0; // 低速降低向心惩罚
        }

        // ---- 中间限速约束（最终仍以决策 cruise_speed 覆盖）----
        // 横向误差大 / |d|大 → 降速；绕障再强制更低；最后与前进/倒车巡航取 min
        if (v_init < kAbnormalVelocityThreshold)
        {
            if ((std::abs(plan_2ctrl_msg.latError_dis) > 0.45 &&
                 std::abs(kappa_init) > 0.01 && vehicle_state.v > 4.16) ||
                std::abs(actual_init_d[0]) >= 0.8)
            {
                speed_limit = std::min(
                    kParkingProtocolVelocity, std::max(2.7, (v_init - 1.0)));
            }
            if (actual_init_d[0] > 1.0)
            {
                speed_limit = 1.0;
            }
            if (actual_init_d[0] > 1.35)
            {
                speed_limit = 0.5;
            }
        }

        // 普通绕障中间限速：缩短制动距、降横向失控风险；超车保持巡航不压速
        // 普通绕障不再单独压低速（最终限速以决策巡航为准，见下方 speed_limit = cruise）

        if (reference_direction == kRefDirForward)
        {
            speed_limit = std::min(speed_limit, default_cruise_speed);
        }
        if (reference_direction == kRefDirReverse)
        {
            speed_limit = std::min(speed_limit, default_reverse_cruise_speed);
        }

        // 目标近零速但仍有较大初速：缓慢衰减 v_init，避免硬刹采样
        if (std::abs(speed_limit) < 0.1 && planning_init_point.v_init >= 2.77)
        {
            planning_init_point.v_init = std::max(0.0, v_init - 0.04);
        }

        // 最终限速以决策 cruise_speed 为准（上面横向/绕障限速仅作中间约束）
        speed_limit = frame->planning_target.cruise_speed();

        plan_2ctrl_msg.max_v = std::min(8.77, std::max(speed_limit + 0.3, 2.77 + 0.3));
        plan_2ctrl_msg.min_v = std::max(
            -2.0, (std::min(-1.0, -default_reverse_cruise_speed) - 0.3));

        global_result.cruise_v = speed_limit;

        PlanningTarget planning_target(
            speed_limit, frame->planning_target.stop_point(), accumulated_s);
        planning_target.set_cruise_speed(frame->planning_target.cruise_speed());
        planning_target.set_stop_point(true, frame->planning_target.stop_point());

        std::cout << "planning_target.cruise_speed()---"
                  << planning_target.cruise_speed()
                  << " plan_stop=" << planning_target.stop_point() << std::endl;

        // 普通绕障与超车一样保持决策下发的巡航速度（不再压低速），
        // planning_target 的 cruise 即 traffic rule 设置的巡航。
        // 正常：detour_epsilon≈半车道宽；绕障：≈0 → 采样贴边界，逼出绕行空间
        Config_.FLAGS_detour_epsilon =
            Config_.FLAGS_enable_detour
                ? 0.0000001
                : 0.5 * Config_.FLAGS_default_reference_line_width;

        best_path = LP.LatticePlan(planning_init_point, planning_target, obstacles,
                                   accumulated_s, reference_points,
                                   FLAGS_lateral_optimization, init_relative_time,
                                   lon_decision_horizon, ptr_path_time_graph_);
        cycle_status_.ObserveSolverStatus(global_result.planner_status);
    }
}

}  // namespace planning
}  // namespace zpollo

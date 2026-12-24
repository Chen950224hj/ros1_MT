#pragma once

#include <cmath>
#include <iostream>
#include <memory>
#include <string>

#include "../planning_base/common/frame.h"
#include "lane_follow_constants.h"
#include "planner_include/planner_result.h"
#include <object_msgs/Semantic.h>

namespace zpollo {
namespace planning {

// 车辆类障碍物类型，与 object_msgs/Semantic.msg 保持一致。
inline bool IsVehicleObstacleType(const int type)
{
    return type == object_msgs::Semantic::CAR ||
           type == object_msgs::Semantic::TRUCK ||
           type == object_msgs::Semantic::BUS;
}

// 恢复判定用的障碍摘要；交通规则侧从上一周期 Frame 填，Finalize 可用本周期 global_result 覆盖。
struct FollowStopRecoveryMetrics {
    double stop_dis = kNoObstacleStopDisSentinel;
    double mqtt_min_s = kNoObstacleStopDisSentinel;
    std::string stop_obs_id = "NAN";
    int stop_obs_type = -100;
    bool car_following_model = false;
};

// 跟车退出距离 = 跟车距 + 回差（与 UpdateObstacleStopInfo 共用）。
inline double FollowExitDistance(double follow_distance, double follow_hysteresis)
{
    return follow_distance + std::max(0.0, follow_hysteresis);
}

// 与 UpdateObstacleStopInfo 清 car_following_model 条件一致。
inline bool ShouldClearCarFollowingModel(const std::string &stop_obs_id,
                                         double mqtt_obstacles_min_s,
                                         double follow_exit_distance)
{
    return stop_obs_id.find("mqtt") == std::string::npos &&
           mqtt_obstacles_min_s > follow_exit_distance;
}

// Lattice 退出停障写 7000，UpdateObstacleStopInfo 清空写 7777，二者都表示「无有效停障」。
inline bool IsObstacleStopDistanceCleared(double stop_dis)
{
    return !std::isfinite(stop_dis) || stop_dis >= 7000.0 - 1.0;
}

/**
 * 障碍停车(19) 自动恢复。须在交通规则「task_status!=1 → cruise=0」之前调用。
 * restore_planning_target=false：Finalize 仅同步 task/跟车状态，不改 cruise/stop；
 * obstacle_stop_active 由调用方从本周期状态候选传入，避免反读上一帧 primary_fault。
 *
 * 触发：A) 停障距离清空(7000/7777)；B) 跟车前车拉开（mqtt 净距/跟车标志退出）。
 */
inline bool ApplyObstacleStopRecovery(std::shared_ptr<Frame> &frame,
                                      double config_follow_distance,
                                      double follow_hysteresis,
                                      const FollowStopRecoveryMetrics *override_metrics,
                                      bool obstacle_stop_active,
                                      bool restore_planning_target = true)
{
    if (!frame)
    {
        return false;
    }

    // 未传 override 时用上一周期写回 Frame 的障碍摘要。
    FollowStopRecoveryMetrics metrics;
    if (override_metrics != nullptr)
    {
        metrics = *override_metrics;
    }
    else
    {
        metrics.stop_dis = frame->des_status_info.plan_status.stop_dis;
        metrics.mqtt_min_s = frame->des_status_info.obs_status.mqtt_start_s;
        metrics.stop_obs_id = frame->planning_status.obs_id.empty()
                                  ? "NAN"
                                  : frame->planning_status.obs_id;
        metrics.stop_obs_type = static_cast<int>(
            frame->des_status_info.obs_status.outline_obs.semantic.type);
        metrics.car_following_model =
            frame->des_status_info.plan_status.car_following_model;
    }

    // 绕障指令进行中不抢恢复。
    if (!obstacle_stop_active || frame->planning_target.enable_detour())
    {
        return false;
    }

    // 跟车距离不再听决策覆盖：由调用方传入当前挡路障碍实际生效的安全停距 gap
    const double follow_distance = config_follow_distance;
    const double follow_exit =
        FollowExitDistance(follow_distance, follow_hysteresis);

    const bool window_cleared = IsObstacleStopDistanceCleared(metrics.stop_dis);
    // 前车仍是最近 mqtt 停障时也要能退出，故不能要求「非 mqtt」。
    const bool mqtt_pulled_away =
        metrics.stop_obs_id.find("mqtt") != std::string::npos &&
        metrics.mqtt_min_s > follow_exit;
    // mqtt_min_s=7000/7777 是「本周期无 mqtt」哨兵，不能当成「前车已拉开」。
    const bool has_real_mqtt =
        std::isfinite(metrics.mqtt_min_s) &&
        metrics.mqtt_min_s < 7000.0 - 1.0;
    // 停障已非 mqtt 且真实 mqtt 净距已超过退出距（跟车标志清零同源条件）。
    // 当前挡路障碍本身是车辆类型时，不因“mqtt 很远”判定跟车退出。
    const bool stop_obs_is_vehicle = IsVehicleObstacleType(metrics.stop_obs_type);
    const bool follow_cleared =
        has_real_mqtt && !stop_obs_is_vehicle &&
        ShouldClearCarFollowingModel(metrics.stop_obs_id, metrics.mqtt_min_s,
                                     follow_exit);

    // 不再使用 !car_following && stop_dis>1：纯感知/模拟停障时标志本就是 false，
    // stop_dis 略大于 1m 就会误恢复。跟车退出改走 mqtt_pulled_away / follow_cleared；
    // 障碍消失走 window_cleared。
    if (!window_cleared && !mqtt_pulled_away && !follow_cleared)
    {
        return false;
    }

    const char *reason = window_cleared     ? "window_cleared"
                         : mqtt_pulled_away ? "mqtt_pulled_away"
                                            : "follow_cleared";
    std::cout << "[obstacle_stop.recovered] reason=" << reason
              << " where=" << (restore_planning_target ? "traffic_rule" : "finalize")
              << " stop_dis=" << metrics.stop_dis
              << " mqtt_min_s=" << metrics.mqtt_min_s
              << " obs_id=" << metrics.stop_obs_id
              << " obs_type=" << metrics.stop_obs_type
              << " car_following=" << metrics.car_following_model
              << " follow_exit=" << follow_exit
              << " restore_target=" << restore_planning_target
              << std::endl;

    // 强制行驶中，避免空挡分支再因 fault19 把 status 钉回 2。
    frame->des_status_info.task_status = 1;
    frame->des_status_info.plan_status.car_following_model = false;

    if (restore_planning_target && frame->current_reference_line)
    {
        const double road_speed =
            frame->des_status_info.plan_status.current_road_limit.limit_vel;
        if (road_speed > 0.0)
        {
            frame->planning_target.set_cruise_speed(road_speed);
        }
        frame->planning_target.set_stop_point(
            true, frame->current_reference_line->get_accumulated_s().back());
        frame->planning_target.set_enable_detour(false);
    }
    return true;
}

} // namespace planning
} // namespace zpollo

#pragma once

#include <memory>

#include "planning_data_config.h"
using zoomlion_planning::TrajectoryPoint;

namespace zoomlion_planning {

// /**
//  * @brief U型掉头规划，接口
//  * @param[in] start_pose    开始位姿 ENU坐标
//  * @param[in] start_speed    起点速度  m/s
//  * @param[in] end_pose      结束位姿 ENU坐标
//  * @param[in] start_speed    终点速度  m/s
//  * @param[in] is_consider_boundary      是否考虑边界限制，false：不考虑
//  * @param[in] boundary          掉头区域边界
//  * @param[in] vehicle_param          车辆参数属性
//  * @param[in] implement_param          机具参数属性
//  * @param[in] kinematic_limt       车辆运动限制
//  * @param[in] discretization       路径点的离散程度，默认为0.2
//  * @param[in] is_change_kappa       是否允许曲率突变 true:可以突变
//  * @param[out] result_message       规划结果详细描述
//  * @param[out] trajectory_ptr           规划结果轨迹
//  *
//  * @return 规划结果类型（是否成功）
//  */
// TurnAroundResultType UTurnPlanning(
//     const Pose2D& start_pose, const double start_speed, const Pose2D& end_pose,
//     const double end_speed, const bool is_consider_boundary, const Outline2D& boundary,
//     const VehicleParam& vehicle_param, const ImplementParam& implement_param,
//     const KinematicLimit& kinematic_limt, const bool is_change_kappa, std::string&
//     result_message, std::shared_ptr<std::list<TrajectoryPoint>> trajectory_ptr, const double
//     discretization = 0.2);

/**
 * @brief 掉头规划接口
 * @param[in] start_pose    开始位姿 ENU坐标
 * @param[in] end_pose      结束位姿 ENU坐标
 * @param[in] is_consider_boundary      是否考虑边界限制，false：不考虑
 * @param[in] boundary          掉头区域边界
 * @param[in] vehicle_param          车辆参数属性
 * @param[in] implement_param          机具参数属性
 * @param[in] kinematic_limt       车辆运动限制
 * @param[in] discretization       路径点的离散程度，默认为0.2
 *
 * @return 掉头规划结果（是否成功,轨迹点）
 */
TurnPlanningResult TurnPlanning(const Pose2D &start_pose, const Pose2D &end_pose,
                                const bool is_consider_boundary, const Boundary &boundary,
                                const VehicleParam &vehicle_param,
                                const ImplementParam &implement_param,
                                const KinematicParam &kinematic_limt, const TurnType &type,
                                const double turn_switch_extend_dis,
                                const double discretization = 0.2);

// /**
//  * @brief 鱼尾型掉头规划，接口
//  * @param[in] start_pose    开始位姿 ENU坐标
//  * @param[in] start_speed    起点速度  m/s
//  * @param[in] end_pose      结束位姿 ENU坐标
//  * @param[in] start_speed    终点速度  m/s
//  * @param[in] is_consider_boundary      是否考虑边界限制，false：不考虑
//  * @param[in] boundary          掉头区域边界
//  * @param[in] vehicle_param          车辆参数属性
//  * @param[in] implement_param          机具参数属性
//  * @param[in] kinematic_limt       车辆运动限制
//  * @param[in] discretization       路径点的离散程度，默认为0.2
//  * @param[out] result_message       规划结果详细描述
//  * @param[out] trajectory_ptr           规划结果轨迹
//  * @return 规划结果类型（是否成功）
//  */
// TurnAroundResultType ATurnPlanning(
//     const Pose2D& start_pose, const double start_speed, const Pose2D& end_pose,
//     const double end_speed, bool is_consider_boundary, const Outline2D& boundary,
//     const VehicleParam& vehicle_param, const ImplementParam& implement_param,
//     const KinematicLimitTwoWay& kinematic_limt_A, std::string& result_message,
//     std::shared_ptr<std::list<TrajectoryPoint>> trajectory_ptr, const double discretization =
//     0.2);

}  // namespace zoomlion_planning
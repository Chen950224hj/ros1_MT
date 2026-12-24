#pragma once

#include <string>

#include "steering_plan/planning_data_config.h"

using zoomlion_planning::TrajectoryPoint;
namespace zoomlion_planning {

// 转弯规划器
class SteeringPathPlanner {
 public:
  explicit SteeringPathPlanner(const bool is_consider_boundary, const Boundary &boundary,
                               const KinematicParam &kinematic_limt,
                               const VehicleParam &vehicle_param,
                               const ImplementParam &implement_param,
                               const double turn_switch_extend_dis);

  ~SteeringPathPlanner() = default;

  TurnPlanningResult UPlan(const Pose2D &start_pose, const double start_speed,
                           const Pose2D &end_pose, const double end_speed, const double sigma_max,
                           const double discretization, const bool forward);

  TurnPlanningResult APlan(const Pose2D &start_pose, const double start_speed,
                           const Pose2D &end_pose, const double end_speed, const double sigma_max,
                           const double discretization);

  TurnPlanningResult SearchPlan(const Pose2D &start_pose, const double start_speed,
                                const Pose2D &end_pose, const double end_speed,
                                const double discretization);

  // bool USpeedPlan(const int start_index, const int end_index, const double start_speed,
  //                 const double end_speed, const double start_time, const bool is_upath);
  // bool ASpeedPlan(const double start_speed, const double end_speed);

  bool boundaryDetection(const Outline2D &v_corners) const;

  // bool kappaDetection();

  bool inputDetection(const Pose2D &start_pose, const Pose2D &end_pose);

  std::vector<Pose2D> get_Upath() const { return steering_Upath_; }

  std::vector<Pose2D> get_Apath() const { return steering_Apath_; }

  std::vector<std::vector<Pose2D>> get_Upath_list() const { return steering_Upath_list_; }

  std::vector<std::vector<Pose2D>> get_Apath_list() const { return steering_Apath_list_; }

  std::vector<Outline2D> get_U_corner() const { return U_corner_list_; }

  std::vector<Outline2D> get_A_corner() const { return A_corner_list_; }

  std::string get_result_msg() const { return result_msg_; }

  std::vector<TrajectoryPoint> get_Utrajectory() const { return Upath_trajectory_; }

  std::vector<TrajectoryPoint> get_Atrajectory() const { return Apath_trajectory_; }

  // void setUSpeedLimit(const KinematicLimit& kinematic_limt);

  // void setASpeedLimit(const KinematicLimitTwoWay& kinematic_limt_A);

  void setKappaFlag(const bool is_change_kappa) { is_change_kappa_ = is_change_kappa; }

 private:
  std::vector<double> speedGenerate(const std::vector<TrajectoryPoint> &ref_points,
                                    const double start_speed, const double end_speed,
                                    const double max_straight_v);

  std::vector<std::vector<State>> addSwitchGearLength(
      const std::vector<std::vector<State>> &path_list, const double len,
      const double discretization);
  // void TSpeed(const double start_v, const double end_v, const int start_index, const int
  // end_index,
  //             const double start_time, const double v_sign);

  // bool calChangeIndex(const double limit_v, const double end_v, const int mid_index,
  //                     const int end_index, const double max_dec, const bool is_upath,
  //                     int& change_index);
  double curvature(const zoomlion_planning::Point2D &p0, const zoomlion_planning::Point2D &p1,
                   const zoomlion_planning::Point2D &p2);
  double normalizeTo2Pi(double angle);

 private:
  Outline2D vehicle_;  // 车辆坐标系下的角点信息
  Boundary boundary_;  // 边界信息
  ImplementParam implement_param_;
  VehicleParam vehicle_param_;
  double max_steer_speed_;              // 最大转弯角速度
  double max_steer_;                    // 最大转弯角
  double wheelbase_;                    // 轴距
  double min_radius_;                   // 最小转弯半径
  double max_kappa_;                    // 最大曲率
  bool is_consider_boundary_;           // 是否考虑边界限制
  std::vector<Pose2D> steering_Upath_;  // 转弯规划路径
  std::vector<Pose2D> steering_Apath_;  // 转弯规划路径

  bool is_change_kappa_;  // 是否允许U型掉头的曲率突变  true：可以突变

  KinematicParam kinematic_limt_;  // 车辆运动限制

  std::vector<TrajectoryPoint> Upath_trajectory_;  // 轨迹
  std::vector<TrajectoryPoint> Apath_trajectory_;  // 轨迹

  std::vector<std::vector<Pose2D>> steering_Apath_list_;
  std::vector<std::vector<Pose2D>> steering_Upath_list_;

  // std::vector<State> path_;

  std::vector<Outline2D> U_corner_list_;  // 从左下角顺时针0-3；
  std::vector<Outline2D> A_corner_list_;  // 从左下角顺时针0-3；

  bool can_switch_kappa_mutate_;   // 是否支持原地转向
  double turn_switch_extend_dis_;  // 换档直线距离

  // 速度参数
  // double max_v_turn_for_angle_;
  double max_v_turn_forward_;
  double max_a_;
  double max_dec_;
  double max_v_turn_backward_;
  double max_v_turn_limit_;

  // 描述
  std::string result_msg_;
};

}  // namespace zoomlion_planning
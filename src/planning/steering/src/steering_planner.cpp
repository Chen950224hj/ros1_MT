
#include "steering_plan/steering_planner.h"

#include <iostream>

#include "steering_plan/Reeds_Shepp/hc_reeds_shepp_state_space.hpp"
#include "steering_plan/a_star_planner/dynamicvoronoi.h"
#include "steering_plan/a_star_planner/hybrid_a_star.h"
#include "steering_plan/a_star_planner/quintic_spline.h"
#include "steering_plan/a_star_planner/smooth.h"
#include "steering_plan/a_star_planner/smooth_esdf.h"
#include "steering_plan/a_star_planner/smoother.h"
#include "steering_plan/common/math_tool.h"
#include "steering_plan/dubins/cc_dubins_state_space.hpp"
#include "steering_plan/dubins/dubins_state_space.hpp"

using namespace zoomlion_planning;
using namespace steering;
using namespace Math;
using zoomlion_planning::TrajectoryPoint;

SteeringPathPlanner::SteeringPathPlanner(const bool is_consider_boundary, const Boundary &boundary,
                                         const KinematicParam &kinematic_limt,
                                         const VehicleParam &vehicle_param,
                                         const ImplementParam &implement_param,
                                         const double turn_switch_extend_dis) {
  is_consider_boundary_ = is_consider_boundary;
  turn_switch_extend_dis_ = turn_switch_extend_dis;
  boundary_ = boundary;
  min_radius_ = vehicle_param.common.min_radius;
  max_kappa_ = 1.0 / min_radius_;
  vehicle_ = vehicle_param.common.outline;
  vehicle_param_ = vehicle_param;
  implement_param_ = implement_param;
  kinematic_limt_ = kinematic_limt;
  can_switch_kappa_mutate_ = kinematic_limt.can_switch_kappa_mutate;
  if (vehicle_param.type == VehicleType::VEHICLE_TYPE_ACKMAN) {
    max_steer_speed_ = vehicle_param.ackman.max_steer_angular_speed;
    max_steer_ = vehicle_param.ackman.max_steer_theta;
    wheelbase_ = vehicle_param.ackman.wheelbase;
  } else if (vehicle_param.type == VehicleType::VEHICLE_TYPE_ARTICULATE) {
    max_steer_speed_ = vehicle_param.articulate.max_steer_angular_speed;
    max_steer_ = vehicle_param.articulate.max_steer_theta;
    wheelbase_ = vehicle_param.articulate.l1;
  }
  if (!implement_param_.rigidity.can_raise &&
      std::abs(implement_param_.rigidity.max_working_kappa) > 10e-6) {
    min_radius_ = 1.0 / implement_param_.rigidity.max_working_kappa;
    max_kappa_ = implement_param_.rigidity.max_working_kappa;
  }

  max_a_ = std::abs(kinematic_limt_.acc);
  max_dec_ = std::abs(kinematic_limt_.dec);
  max_v_turn_forward_ = std::abs(kinematic_limt_.speed_forward_straight_limit);
  max_v_turn_backward_ = std::abs(kinematic_limt_.speed_turning_backward_limit);
  if (!implement_param_.rigidity.can_raise &&
      std::abs(implement_param_.rigidity.max_working_speed_backward) > 10e-6) {
    max_v_turn_backward_ = std::min(max_v_turn_backward_,
                                    std::abs(implement_param_.rigidity.max_working_speed_backward));
  }
  steering_Apath_.clear();
  steering_Upath_.clear();
  // path_.clear();
  U_corner_list_.clear();
  A_corner_list_.clear();

  Upath_trajectory_.clear();
  Apath_trajectory_.clear();
  steering_Apath_list_.clear();
  steering_Upath_list_.clear();

  result_msg_.clear();
  result_msg_ = "PLAN INIT!";
}

// void SteeringPathPlanner::setUSpeedLimit(const KinematicLimit& kinematic_limt) {
//   kinematic_limt_ = kinematic_limt;
//   max_v_turn_forward_ = kinematic_limt.speed_forward_limit;
// }

// void SteeringPathPlanner::setASpeedLimit(const KinematicLimitTwoWay& kinematic_limt_A) {
//   kinematic_limt_A_ = kinematic_limt_A;
//   max_v_turn_for_angle_ = max_steer_speed_ * min_radius_;
//   max_v_turn_forward_ = kinematic_limt_A.speed_forward_limit;
//   max_a_ = kinematic_limt_A.max_acc;
//   max_dec_ = kinematic_limt_A.max_stop_acc;
//   max_v_turn_backward_ = kinematic_limt_A.speed_backward_limit;
// }

bool SteeringPathPlanner::inputDetection(const Pose2D &start_pose, const Pose2D &end_pose) {
  // if (is_consider_boundary_ &&boundary_.points.empty()) return false;
  // if (vehicle_.points.empty() || vehicle_.points.size() > 4) return false;
  // if (start_pose.empty()) return false;
  // if (end_pose.empty()) return false;
  if (std::abs(start_pose.x - end_pose.x) < 0.1 && std::abs(start_pose.y - end_pose.y) < 0.1 &&
      std::abs(start_pose.theta - end_pose.theta) < 0.01) {
    result_msg_ = "The starting point is the same as the ending point! ";
    return false;
  }
  if (min_radius_ > 50) {
    result_msg_ = "The min_radius is too large!";
    return false;
  }
  // if (start_speed > max_v_turn_forward_ || end_speed > max_v_turn_forward_) {
  //   result_msg_ = "The start or end speed is greater than turn limit!";
  //   return false;
  // }
  return true;
}

bool SteeringPathPlanner::boundaryDetection(const Outline2D &v_corners) const {
  int size = boundary_.polygon.points.points.size();
  // std::cout<<"boundary_.size: "<< size << std::endl;
  // 多边形边界碰撞检测
  for (int i = 0, j = size - 1; i < size; j = i++) {
    if (LineMethod::doIntersect(v_corners.points[0], v_corners.points[1],
                                boundary_.polygon.points.points[i],
                                boundary_.polygon.points.points[j]))
      return true;
    if (LineMethod::doIntersect(v_corners.points[1], v_corners.points[2],
                                boundary_.polygon.points.points[i],
                                boundary_.polygon.points.points[j]))
      return true;
    if (LineMethod::doIntersect(v_corners.points[2], v_corners.points[3],
                                boundary_.polygon.points.points[i],
                                boundary_.polygon.points.points[j]))
      return true;
    if (LineMethod::doIntersect(v_corners.points[3], v_corners.points[0],
                                boundary_.polygon.points.points[i],
                                boundary_.polygon.points.points[j]))
      return true;
  }
  return false;
}

TurnPlanningResult SteeringPathPlanner::UPlan(const Pose2D &start_pose, const double start_speed,
                                              const Pose2D &end_pose, const double end_speed,
                                              const double sigma_max, const double discretization,
                                              const bool is_forward) {
  // path_.clear();
  TurnPlanningResult result;
  double max_v_turn_for_angle = std::abs(max_steer_speed_ / (wheelbase_ * sigma_max));
  double max_v_lateral = std::abs(kinematic_limt_.max_centripetal_acc * min_radius_);
  max_v_turn_limit_ =
      std::min({max_v_turn_for_angle, kinematic_limt_.speed_turning_backward_limit, max_v_lateral});
  steering_Upath_.clear();
  U_corner_list_.clear();
  steering_Upath_list_.clear();
  Upath_trajectory_.clear();
  const double epsilon = 1e-9;
  if (!inputDetection(start_pose, end_pose)) {
    result.error.error_type = CallbackType::CALLBACK_TYPE_PARAM_ERROR;
    result.error.message = result_msg_;
    result.ref_points.clear();
    return result;
  }
  // std::vector<std::vector<State>> path_list;
  // std::vector<Point2D> vehicle;
  // double max_kappa = 0.0;

  double distance =
      std::sqrt(std::pow(end_pose.y - start_pose.y, 2) + std::pow(end_pose.x - start_pose.x, 2));
  double best_kappa = max_kappa_;
  if (distance > 2 * min_radius_ && distance <= 2 * (min_radius_ + 1)) {
    best_kappa = 1.0 / (min_radius_ + 1);
  }
  // std::cout << "best_kappa: " << best_kappa << std::endl;
  // std::cout << "sigma_max: " << sigma_max << std::endl;

  std::vector<std::vector<State>> path_list;
  State start(start_pose.x, start_pose.y, start_pose.theta, start_pose.kappa, 0);
  State goal(end_pose.x, end_pose.y, end_pose.theta, end_pose.kappa, 0);

  if (is_change_kappa_) {
    Dubins_State_Space state_space_dubins(max_kappa_, discretization, true);
    auto path = state_space_dubins.get_path(start, goal);
    path_list.emplace_back(path);
  } else {
    CC_Dubins_State_Space state_space(best_kappa, sigma_max, discretization, is_forward);
    path_list.clear();
    path_list = state_space.get_path_list(start, goal, can_switch_kappa_mutate_);
  }

  if (path_list.empty()) {
    result.error.error_type = CallbackType::CALLBACK_TYPE_FAILURE;
    result.error.message = "Turn path plan failure";
    result.ref_points.clear();
    return result;
  }

  //   for (int i = 0; i < path_list.size(); i++) {
  //     for (auto point : path_list[i]) {
  //       Pose2D pose_tmp;
  //       std::vector<Pose2D> path_tmp;
  //       pose_tmp.x = point.x;
  //       pose_tmp.y = point.y;
  //       pose_tmp.theta = point.theta;
  //       pose_tmp.kappa = point.kappa;
  //       path_tmp.emplace_back(pose_tmp);
  //       steering_Upath_list_.emplace_back(path_tmp);
  //     }
  //   }

  for (int i = 0; i < path_list.size(); i++) {
    double distance = 0;
    Pose2D pose_last;
    bool is_first = true;
    for (auto point : path_list[i]) {
      TrajectoryPoint trajectory_tmp;
      Pose2D pose_tmp;
      pose_tmp.x = point.x;
      pose_tmp.y = point.y;
      pose_tmp.theta = point.theta;
      pose_tmp.kappa = point.kappa;
      // 计算累积距离
      if (is_first) {
        distance = 0;
        is_first = false;
      } else {
        double dis_tmp = LineMethod::calculateDistance(pose_tmp, pose_last);
        distance += dis_tmp;
      }
      // std::cout<<"distance: " << distance<<std::endl;
      trajectory_tmp.dis = distance;
      trajectory_tmp.x = point.x;
      trajectory_tmp.y = point.y;
      trajectory_tmp.theta = point.theta;
      trajectory_tmp.kappa = point.kappa;
      trajectory_tmp.type = TrajectoryType::TRAJECTORY_TYPE_NOT_WORK;
      if (point.d > 0) {
        if (std::abs(point.kappa) > 0.001) {
          trajectory_tmp.speed = max_v_turn_limit_;
        } else {
          trajectory_tmp.speed = max_v_turn_forward_;
        }
      } else {
        if (std::abs(point.kappa) > 0.001) {
          trajectory_tmp.speed = -max_v_turn_limit_;
        } else {
          trajectory_tmp.speed = -max_v_turn_forward_;
        }
      }

      Pose2D implement_pose_v;
      implement_pose_v.x = -(implement_param_.common.work_center_to_mount_axle +
                             vehicle_param_.common.ref_point_to_mount);
      implement_pose_v.y = implement_param_.common.work_center_lateral_offset;
      implement_pose_v.theta = 0.0;
      implement_pose_v.kappa = 0.0;
      // std::cout<<"方向： "<< point.d << std::endl;
      auto v_corner = CoordinateMethod::calVehicleCorner(pose_tmp, vehicle_);
      Pose2D implement_pose = CoordinateMethod::vehicle2Cartesian(pose_tmp, implement_pose_v);
      auto implement_corner = CoordinateMethod::calVehicleCorner(
          implement_pose, implement_param_.common.outline_work_center);
      auto all_corner = CoordinateMethod::cornerSplice(v_corner, implement_corner);
      // std::cout<< "vehicle_.size(): " << v_corner.points.size()<<std::endl;
      // std::cout<< "implement_corner.size(): " <<
      // implement_corner.points.size()<<std::endl;

      // 若考虑边界约束
      if (is_consider_boundary_) {
        Point2D point_tmp;
        point_tmp.x = point.x;
        point_tmp.y = point.y;
        // 点不在空间内部
        if (!LineMethod::isPointInPolygon(point_tmp, boundary_.polygon.points)) {
          result_msg_ = "The point is outside of space !";
          steering_Upath_.clear();
          U_corner_list_.clear();
          Upath_trajectory_.clear();
          if (i == path_list.size() - 1) {
            result.error.error_type = CallbackType::CALLBACK_TYPE_FAILURE;
            result.error.message = result_msg_;
            result.ref_points.clear();
            return result;
          }
          break;
          // 车辆轮廓检测
        } else {
          if (boundaryDetection(v_corner) && boundaryDetection(implement_corner)) {
            result_msg_ = "Boundary  collision !";
            steering_Upath_.clear();
            U_corner_list_.clear();
            Upath_trajectory_.clear();
            if (i == path_list.size() - 1) {
              result.error.error_type = CallbackType::CALLBACK_TYPE_FAILURE;
              result.error.message = result_msg_;
              result.ref_points.clear();
              return result;
            }
            break;
          } else {
            steering_Upath_.emplace_back(pose_tmp);
            // auto all_corner = CoordinateMethod::cornerSplice(v_corner,
            // implement_corner);
            U_corner_list_.emplace_back(all_corner);
            Upath_trajectory_.emplace_back(trajectory_tmp);
            // result.ref_points.emplace_back(trajectory_tmp);
            // U_corner_list_.emplace_back(v_corner);
          }
        }
      } else {
        steering_Upath_.emplace_back(pose_tmp);
        U_corner_list_.emplace_back(all_corner);
        // U_corner_list_.emplace_back(v_corner);
        Upath_trajectory_.emplace_back(trajectory_tmp);
        // result.ref_points.emplace_back(trajectory_tmp);
      }

      // 运动学限制检测（曲率检测）
      if (std::abs(point.kappa) > max_kappa_ + epsilon) {
        steering_Upath_.clear();
        U_corner_list_.clear();
        Upath_trajectory_.clear();
        result_msg_ = "  The curvature constraint is not satisfied !  ";
        if (i == path_list.size() - 1) {
          result.error.error_type = CallbackType::CALLBACK_TYPE_FAILURE;
          result.error.message = result_msg_;
          result.ref_points.clear();
          return result;
        }
        break;
      }
      pose_last = pose_tmp;
    }
    break;  // 找到满足条件的路径后退出循环。
  }
  // 终点速度设置为0
  Upath_trajectory_.back().speed = 0;

  // 新方法速度规划
  if (kinematic_limt_.is_consider_turning_speed_change) {
    auto speed_vec = speedGenerate(Upath_trajectory_, start_speed, end_speed, max_v_turn_forward_);
    if (!speed_vec.empty() && speed_vec.size() == Upath_trajectory_.size()) {
      for (int i = 0; i < speed_vec.size(); ++i) {
        Upath_trajectory_[i].speed = speed_vec[i];
      }
    } else {
      result_msg_ = "Speed plan fail ! ";
      result.error.error_type = CallbackType::CALLBACK_TYPE_FAILURE;
      result.error.message = result_msg_;
      result.ref_points.clear();
      return result;
    }
  }

  // // 速度规划
  // if (kinematic_limt_.is_consider_turning_speed_change) {
  //   if (USpeedPlan(0, Upath_trajectory_.size() - 1, start_speed, end_speed, 0.0, true)) {
  //     for (auto point : Upath_trajectory_) {
  //       if (std::abs(point.speed) > std::abs(max_v_turn_forward_ + 0.01)) {
  //         std::cout << "max_v_turn_forward_: " << max_v_turn_forward_ << std::endl;
  //         result_msg_ = "Speed out of limit ! ";
  //         result.error.error_type = CallbackType::CALLBACK_TYPE_FAILURE;
  //         result.error.message = result_msg_;
  //         result.ref_points.clear();
  //         return result;
  //       }
  //       if (std::abs(point.kappa) > 0.01) {
  //         if (std::abs(point.speed) >
  //             std::abs((1 / point.kappa) * kinematic_limt_.max_centripetal_acc) + 0.01) {
  //           result_msg_ = "Speed out of limit ! ";
  //           result.error.error_type = CallbackType::CALLBACK_TYPE_FAILURE;
  //           result.error.message = result_msg_;
  //           result.ref_points.clear();
  //           return result;
  //         }
  //       }
  //     }
  //   } else {
  //     result_msg_ = "Speed plan fail ! ";
  //     result.error.error_type = CallbackType::CALLBACK_TYPE_FAILURE;
  //     result.error.message = result_msg_;
  //     result.ref_points.clear();
  //     return result;
  //   }
  // }
  result.error.error_type = CallbackType::CALLBACK_TYPE_SUCCESS;
  result.error.message = "UTurn planning success!";
  result.ref_points = Upath_trajectory_;
  // std::cout << "U_corner_list_.size()" << U_corner_list_.size() << std::endl;
  return result;
}

// 鱼尾型掉头规划
TurnPlanningResult SteeringPathPlanner::APlan(const Pose2D &start_pose, const double start_speed,
                                              const Pose2D &end_pose, const double end_speed,
                                              const double sigma_max, const double discretization) {
  // path_.clear();
  TurnPlanningResult result;
  steering_Apath_.clear();
  A_corner_list_.clear();
  steering_Apath_list_.clear();
  Apath_trajectory_.clear();
  const double epsilon = 1e-9;
  double max_v_turn_for_angle = std::abs(max_steer_speed_ / (wheelbase_ * sigma_max));
  double max_v_lateral = std::abs(kinematic_limt_.max_centripetal_acc * min_radius_);
  max_v_turn_limit_ =
      std::min({max_v_turn_for_angle, kinematic_limt_.speed_turning_backward_limit, max_v_lateral});
  if (!inputDetection(start_pose, end_pose)) {
    result.error.error_type = CallbackType::CALLBACK_TYPE_PARAM_ERROR;
    result.error.message = result_msg_;
    result.ref_points.clear();
    return result;
  }
  // std::cout << "start_speed: " << start_speed << std::endl;
  // std::cout << "end_speed: " << end_speed << std::endl;

  // std::vector<std::vector<State>> path_list;
  // std::vector<Point2D> vehicle;
  // double max_kappa = 0.0;
  // if (!implement_param_.rigid_parma.can_raise ||
  //     !implement_param_.rigid_parma.should_raise_when_truning ||
  //     !implement_param_.rigid_parma.shoule_raise_when_backward) {
  //   min_radius_ = implement_param_.rigid_parma.min_radius_vehicle_rear_axle;
  //   max_kappa_ = 1.0 / min_radius_;
  // }
  double distance =
      std::sqrt(std::pow(end_pose.y - start_pose.y, 2) + std::pow(end_pose.x - start_pose.x, 2));
  double best_kappa = max_kappa_;
  if (distance > 2 * min_radius_ && distance <= 2 * (min_radius_ + 1)) {
    best_kappa = 1.0 / (min_radius_ + 1);
  }
  HC_Reeds_Shepp_State_Space state_space_rs(best_kappa, sigma_max, discretization);
  State start(start_pose.x, start_pose.y, start_pose.theta, start_pose.kappa, 0);
  State goal(end_pose.x, end_pose.y, end_pose.theta, end_pose.kappa, 0);
  auto path_list = state_space_rs.get_path_list(start, goal, can_switch_kappa_mutate_);
  if (path_list.empty()) {
    result.error.error_type = CallbackType::CALLBACK_TYPE_FAILURE;
    result.error.message = "Turn path plan failure";
    result.ref_points.clear();
    return result;
  }

  // 增加换档直线
  if (!can_switch_kappa_mutate_ && turn_switch_extend_dis_ > 0.2) {
    auto paths = addSwitchGearLength(path_list, turn_switch_extend_dis_, discretization);
    path_list = paths;
  }

  // 存储所有路径，用于可视化，进行路径分析。正式程序此部分可注释，仅用于测试分析
  //    for (int i = 0; i < path_list.size(); i++) {
  //      for (auto point : path_list[i]) {
  //        Pose2D pose_tmp;
  //        std::vector<Pose2D> path_tmp;
  //        pose_tmp.x = point.x;
  //        pose_tmp.y = point.y;
  //        pose_tmp.theta = point.theta;
  //        pose_tmp.kappa = point.kappa;
  //        path_tmp.emplace_back(pose_tmp);
  //        steering_Apath_list_.emplace_back(path_tmp);
  //      }
  //    }
  std::vector<int> index_vec;
  for (int i = 0; i < path_list.size(); i++) {
    double distance = 0.0;
    Pose2D pose_last;
    bool is_first = true;
    double last_d = path_list[i].front().d;
    int cnt = 0;
    index_vec.clear();
    for (auto point : path_list[i]) {
      TrajectoryPoint trajectory_tmp;
      Pose2D pose_tmp;
      pose_tmp.x = point.x;
      pose_tmp.y = point.y;
      pose_tmp.theta = point.theta;
      pose_tmp.kappa = point.kappa;
      // if(pose_tmp == pose_last) continue;
      // 计算累积距离
      if (is_first) {
        distance = 0.0;
        is_first = false;
      } else {
        double dis_tmp = LineMethod::calculateDistance(pose_tmp, pose_last);
        distance += dis_tmp;
      }
      // std::cout<<"distance: " << distance<<std::endl;
      trajectory_tmp.dis = distance;
      trajectory_tmp.x = point.x;
      trajectory_tmp.y = point.y;
      trajectory_tmp.theta = point.theta;
      trajectory_tmp.kappa = point.kappa;
      trajectory_tmp.type = TrajectoryType::TRAJECTORY_TYPE_NOT_WORK;
      if (point.d > 0) {
        if (std::abs(point.kappa) > 0.001) {
          trajectory_tmp.speed = max_v_turn_limit_;
        } else {
          trajectory_tmp.speed = max_v_turn_forward_;
        }
      } else {
        if (std::abs(point.kappa) > 0.001) {
          trajectory_tmp.speed = -max_v_turn_limit_;
        } else {
          trajectory_tmp.speed = -(std::abs(kinematic_limt_.speed_turning_backward_limit));
        }
      }
      if (point.d != last_d) {
        index_vec.emplace_back(cnt);
        Apath_trajectory_.back().speed = 0.0;
      }

      Pose2D implement_pose_v;
      implement_pose_v.x = -(implement_param_.common.work_center_to_mount_axle +
                             vehicle_param_.common.ref_point_to_mount);
      implement_pose_v.y = implement_param_.common.work_center_lateral_offset;
      implement_pose_v.theta = 0.0;
      implement_pose_v.kappa = 0.0;
      // std::cout<<"方向： "<< point.d << std::endl;
      auto v_corner = CoordinateMethod::calVehicleCorner(pose_tmp, vehicle_);
      Pose2D implement_pose = CoordinateMethod::vehicle2Cartesian(pose_tmp, implement_pose_v);
      auto implement_corner = CoordinateMethod::calVehicleCorner(
          implement_pose, implement_param_.common.outline_work_center);
      auto all_corner = CoordinateMethod::cornerSplice(v_corner, implement_corner);

      // 若考虑边界约束
      if (is_consider_boundary_) {
        Point2D point_tmp;
        point_tmp.x = point.x;
        point_tmp.y = point.y;
        // 点不在空间内部
        if (!LineMethod::isPointInPolygon(point_tmp, boundary_.polygon.points)) {
          result_msg_ = "The point is outside of space !";
          steering_Apath_.clear();
          A_corner_list_.clear();
          Apath_trajectory_.clear();
          if (i == path_list.size() - 1) {
            result.error.error_type = CallbackType::CALLBACK_TYPE_FAILURE;
            result.error.message = result_msg_;
            result.ref_points.clear();
            return result;
          }
          break;
          // 车辆轮廓检测
        } else {
          if (boundaryDetection(v_corner) && boundaryDetection(implement_corner)) {
            result_msg_ = "Boundary  collision !";
            // std::cout<<"点的坐标x：" << point.x << std::endl;
            // std::cout<<"点的坐标y：" << point.y << std::endl;
            // std::cout<<"点的坐标theta：" << point.theta << std::endl;
            steering_Apath_.clear();
            A_corner_list_.clear();
            Apath_trajectory_.clear();
            if (i == path_list.size() - 1) {
              result.error.error_type = CallbackType::CALLBACK_TYPE_FAILURE;
              result.error.message = result_msg_;
              result.ref_points.clear();
              return result;
            }
            break;
          } else {
            steering_Apath_.emplace_back(pose_tmp);
            // A_corner_list_.emplace_back(v_corner);
            A_corner_list_.emplace_back(all_corner);
            Apath_trajectory_.emplace_back(trajectory_tmp);
          }
        }
      } else {
        steering_Apath_.emplace_back(pose_tmp);
        // A_corner_list_.emplace_back(v_corner);
        A_corner_list_.emplace_back(all_corner);
        Apath_trajectory_.emplace_back(trajectory_tmp);
      }

      // 运动学限制检测（曲率检测）
      if (std::abs(point.kappa) > max_kappa_ + epsilon) {
        steering_Apath_.clear();
        A_corner_list_.clear();
        Apath_trajectory_.clear();
        result_msg_ = "  The curvature constraint is not satisfied ! ";
        if (i == path_list.size() - 1) {
          result.error.error_type = CallbackType::CALLBACK_TYPE_FAILURE;
          result.error.message = result_msg_;
          result.ref_points.clear();
          return result;
        }
        break;
      }
      pose_last = pose_tmp;
      last_d = point.d;
      cnt++;
    }
    index_vec.emplace_back(cnt);
    break;  // 找到满足条件的路径后退出循环。
  }
  Apath_trajectory_.back().speed = 0.0;

  // 速度规划
  if (kinematic_limt_.is_consider_turning_speed_change) {
    if (!Apath_trajectory_.empty() && Apath_trajectory_.size() == index_vec.back()) {
      int cur_idx = 0;
      bool is_forward = true;
      for (int i = 0; i < index_vec.size(); ++i) {
        std::vector<TrajectoryPoint> tmp_traj(Apath_trajectory_.begin() + cur_idx,
                                              Apath_trajectory_.begin() + index_vec[i]);
        double max_v = 0.0;
        if (tmp_traj.front().speed > 0) {
          max_v = max_v_turn_forward_;
          is_forward = true;
        } else {
          max_v = std::abs(max_v_turn_backward_);
          is_forward = false;
        }
        auto speed_vec = speedGenerate(tmp_traj, start_speed, end_speed, max_v);
        for (int j = 0; j < tmp_traj.size(); ++j) {
          if (is_forward) {
            Apath_trajectory_[cur_idx + j].speed = speed_vec[j];
          } else {
            Apath_trajectory_[cur_idx + j].speed = -speed_vec[j];
          }
        }
        cur_idx = index_vec[i];
      }
    } else {
      result_msg_ = "Speed plan fail ! ";
      result.error.error_type = CallbackType::CALLBACK_TYPE_FAILURE;
      result.error.message = result_msg_;
      result.ref_points.clear();
      return result;
    }
  }

  // // 速度规划
  // if (ASpeedPlan(start_speed, end_speed)) {
  //   for (auto point : Apath_trajectory_) {
  //     if (point.speed >= 0 && std::abs(point.kappa - 0) > 0.01) {
  //       if (std::abs(point.speed) > std::abs(max_v_turn_forward_ + 0.01) ||
  //           std::abs(point.speed) > std::abs((1 / point.kappa) * max_steer_speed_) + 0.01) {
  //         result_msg_ = "Speed out of limit ! ";
  //         return TurnAroundResultType::FAIL_KINEMATIC_LIMIT;
  //       }
  //     }
  //     if (point.speed < 0 && std::abs(point.kappa - 0) > 0.01) {
  //       if (std::abs(point.speed) > std::abs(max_v_turn_backward_ + 0.01) ||
  //           std::abs(point.speed) > std::abs((1 / point.kappa) * max_steer_speed_) + 0.01) {
  //         result_msg_ = "Speed out of limit ! ";
  //         return TurnAroundResultType::FAIL_KINEMATIC_LIMIT;
  //       }
  //     }
  //   }
  // } else {
  //   result_msg_ = "speed plan fail: ";
  //   return TurnAroundResultType::FAIL_KINEMATIC_LIMIT;
  // }
  // std::cout<<"A_corner_list_.size()" << U_corner_list_.size() << std::endl;
  result.error.error_type = CallbackType::CALLBACK_TYPE_SUCCESS;
  result_msg_ = "ATurn planning success!";
  result.error.message = result_msg_;
  result.ref_points = Apath_trajectory_;
  return result;
}

TurnPlanningResult SteeringPathPlanner::SearchPlan(const Pose2D &start_pose,
                                                   const double start_speed, const Pose2D &end_pose,
                                                   const double end_speed,
                                                   const double discretization) {
  TurnPlanningResult result;

  // 输入参数检测
  if (!inputDetection(start_pose, end_pose)) {
    result.error.error_type = CallbackType::CALLBACK_TYPE_PARAM_ERROR;
    result.error.message = result_msg_;
    result.ref_points.clear();
    return result;
  }

  if (is_consider_boundary_ && boundary_.polygon.points.points.size() < 4) {
    result.error.error_type = CallbackType::CALLBACK_TYPE_PARAM_ERROR;
    result_msg_ = "boundary points is error";
    result.error.message = result_msg_;
    result.ref_points.clear();
    return result;
  }
  double cal_angle_rad = atan(wheelbase_ / min_radius_);
  double steering_angle = (cal_angle_rad) * 180 / M_PI;  // 转换为度数。(适当限制)
  int steering_angle_discrete_num = 2;
  double wheel_base = wheelbase_;  // 轴距，即前后轮的距离
  double segment_length = 1.0;     // 每一段采样的长度
  int segment_length_discrete_num = 5;
  double steering_penalty = 1.2;
  double steering_change_penalty = 1.5;
  double reversing_penalty = 2.0;
  double shot_distance = 10.0;

  bool reverse_enable = false;
  auto kinodynamic_astar_searcher_ptr = std::make_shared<HybridAStar>(
      steering_angle, steering_angle_discrete_num, segment_length, segment_length_discrete_num,
      wheel_base, steering_penalty, reversing_penalty, steering_change_penalty, shot_distance, 72,
      reverse_enable);

  double boundary_max_x = std::numeric_limits<double>::min();
  double boundary_max_y = std::numeric_limits<double>::min();
  double boundary_min_x = std::numeric_limits<double>::max();
  double boundary_min_y = std::numeric_limits<double>::max();
  for (const auto &pt : boundary_.polygon.points.points) {
    boundary_max_x = std::max(boundary_max_x, pt.x);
    boundary_max_y = std::max(boundary_max_y, pt.y);
    boundary_min_x = std::min(boundary_min_x, pt.x);
    boundary_min_y = std::min(boundary_min_x, pt.y);
  }
  // 地图膨胀2m
  boundary_min_x -= 2;
  boundary_min_y -= 2;
  boundary_max_x += 2;
  boundary_max_y += 2;

  double map_width = boundary_max_x - boundary_min_x;
  double map_height = boundary_max_y - boundary_min_y;

  if (vehicle_.points.size() != 4 ||
      implement_param_.common.outline_work_center.points.size() != 4) {
    result.error.error_type = CallbackType::CALLBACK_TYPE_FAILURE;
    result_msg_ = "vehicle or implement points is error ";
    result.error.message = result_msg_;
    result.ref_points.clear();
    return result;
  }
  // 车辆宽度
  double car_width = std::abs(vehicle_.points[2].y - vehicle_.points[0].y);
  double implement_width = std::abs(implement_param_.common.outline_work_center.points[2].y -
                                    implement_param_.common.outline_work_center.points[0].y);
  double car_length = std::abs(vehicle_.points[2].x - vehicle_.points[0].x);
  double implement_length = std::abs(implement_param_.common.outline_work_center.points[2].x -
                                     implement_param_.common.outline_work_center.points[0].x);
  // 车辆与机具整体的box
  double box_width = std::max(car_width, implement_width);
  double box_length = car_length + implement_length;
  double box_rear_dis = implement_length + vehicle_param_.common.ref_point_to_mount;

  // 初始化
  kinodynamic_astar_searcher_ptr->Init(0.0, map_width, 0.0, map_height, box_length, box_width,
                                       box_rear_dis, 1.0, discretization);

  // // 平滑2---
  // std::vector<Eigen::Vector2d> obstacles;
  // std::vector<Eigen::Vector2d> refer_obstacles;

  // 平衡3---
  int width_int = static_cast<int>(map_width / discretization);
  int height_int = static_cast<int>(map_height / discretization);

  // 分配 binMap[x][y]：x ∈ [0, width), y ∈ [0, height)
  bool **binMap = new bool *[width_int];  // x 方向
  // std::cout << "binMap = " << binMap << std::endl;
  for (int x = 0; x < width_int; ++x) {
    binMap[x] = new bool[height_int];  // y 方向
    // std::cout << "binMap[" << x << "] = " << binMap[x] << std::endl;
  }

  // 填充数据：遍历所有 x, y
  for (int x = 0; x < width_int; ++x) {
    for (int y = 0; y < height_int; ++y) {
      // ROS costmap data 是 row-major: index = y * width + x
      binMap[x][y] = 0;  // 或根据你的障碍物阈值判断
    }
  }

  // 边界障碍物设置
  if (is_consider_boundary_) {
    auto discrete_points = Math::LineMethod::interpolate(boundary_.polygon.points.points, 1.0);
    for (auto pt : discrete_points) {
      double map_x = pt.x - boundary_min_x;
      double map_y = pt.y - boundary_min_y;
      kinodynamic_astar_searcher_ptr->SetObstacle(map_x, map_y);
      // 平滑2----
      // obstacles.emplace_back(pt.x, pt.y);
      // 平滑3
      int map_x_int = map_x / discretization;
      int map_y_int = map_y / discretization;
      if (map_x_int >= 0 && map_x_int < width_int && map_y_int >= 0 && map_y_int < height_int) {
        binMap[map_x_int][map_y_int] = 1;
      }
    }
  }
  // 平滑3
  // DVORONOI::DynamicVoronoi voronoiDiagram;
  auto voronoiPtr = std::make_unique<DVORONOI::DynamicVoronoi>();
  SMOOTHER::Smoother smoother;  // 路径平滑实体
  voronoiPtr->initializeMap(width_int, height_int, discretization,
                            binMap);  // 注意这里传入到DynamicVoronoi里并进行保存，所以没有delete
  voronoiPtr->update();
  /// maximum possible curvature of the non-holonomic vehicle
  float kappaMax = 1.f / (wheel_base * 57.3 / steering_angle * 1.1);
  /// maximum distance to obstacles that is penalized
  float obsDMax = box_width * 0.5 + 0.5;  // = Constants::minRoadWidth;
  /// maximum distance for obstacles to influence the voronoi field
  float vorObsDMax = box_width * 0.5 + 0.5;  // = Constants::minRoadWidth;
  smoother.setVoronoi(std::move(voronoiPtr));
  smoother.init(kappaMax, obsDMax, vorObsDMax);

  // 搜索
  Vec3d start_state =
      Vec3d(start_pose.x - boundary_min_x, start_pose.y - boundary_min_y, start_pose.theta);
  Vec3d goal_state =
      Vec3d(end_pose.x - boundary_min_x, end_pose.y - boundary_min_y, end_pose.theta);

  std::vector<zoomlion_planning::TrajectoryPoint> search_traj;
  if (kinodynamic_astar_searcher_ptr->Search(start_state, goal_state)) {
    auto path = kinodynamic_astar_searcher_ptr->GetPath();
    // 平滑1----------
    // steering::Smoother smoother;
    // auto smooth_path = smoother.smoothPath(path);
    // path = smooth_path;

    // 平滑3
    smoother.tracePath(path);
    // Timer smooth_used_time;
    smoother.smoothPath();
    // std::cout << "Soomthen the path time(ms): " << smooth_used_time.End() << "\n" << std::endl;
    auto path_smoothed = smoother.getPath();
    path = path_smoothed;

    // // 平滑2----测试------
    // auto smoother_ptr_ = std::make_shared<ESDF::Smoother>();
    // smoother_ptr_->set_w_ref(0.5);
    // auto sdf_map_ptr_ = std::make_shared<SDFMap2D>();
    // auto sdf_map_refer_ptr_ = std::make_shared<SDFMap2D>();
    // // for (auto pt : path) {
    // //   refer_obstacles.emplace_back(pt.x() + boundary_min_x, pt.y() + boundary_min_y);
    // // }
    // int w_size = static_cast<int>(map_width / discretization);
    // int h_size = static_cast<int>(map_height / discretization);

    // sdf_map_ptr_->initMap(Eigen::Vector2d(0.0, 0.0), Eigen::Vector2i(w_size, h_size),
    //                       discretization, obstacles);
    // sdf_map_refer_ptr_->initMap(Eigen::Vector2d(0.0, 0.0), Eigen::Vector2i(w_size, h_size),
    //                             discretization, refer_obstacles);
    // VectorVec3d sample_path;
    // for (int i = 0; i < static_cast<int>(path.size()) - 5; i += 5) {
    //   Vec3d tmp_3d(path[i].x(), path[i].y(), path[i].z());
    //   // std::cout << "x: " << tmp_3d.x() << "y: " << tmp_3d.y() << std::endl;
    //   sample_path.push_back(tmp_3d);
    // }

    // // 添加终点
    // sample_path.push_back(goal_state);
    // smoother_ptr_->optimize(sdf_map_ptr_, sdf_map_refer_ptr_, sample_path);
    // VectorVec3d smooth_path;
    // smoother_ptr_->getSmoothPath(smooth_path);
    // // 五次多项式插值
    // VectorVec3d quintic_path = QuinticSpline::fitQuinticSpline(smooth_path, 0.1, 1.0);
    // VectorVec4d result_path;
    // for (auto pt : smooth_path) {
    //   Vec4d tmp_pt(pt.x(), pt.y(), pt.z(), 0);
    //   result_path.emplace_back(tmp_pt);
    // }
    // path = result_path;

    double distance = 0;
    Pose2D pose_last;
    bool is_first = true;
    for (int i = 0; i < path.size(); ++i) {
      TrajectoryPoint trajectory_tmp;
      Pose2D pose_tmp;
      pose_tmp.x = path[i].x() + boundary_min_x;
      pose_tmp.y = path[i].y() + boundary_min_y;
      pose_tmp.theta = normalizeTo2Pi(path[i].z());
      if (i == 0 || i == path.size() - 1) {
        pose_tmp.kappa = start_pose.kappa;
      } else {
        zoomlion_planning::Point2D p0{path[i - 1].x(), path[i - 1].y()};
        zoomlion_planning::Point2D p1{path[i].x(), path[i].y()};
        zoomlion_planning::Point2D p2{path[i + 1].x(), path[i + 1].y()};
        double cal_kappa = curvature(p0, p1, p2);
        if (std::abs(cal_kappa) > max_kappa_ + 0.05) {
          pose_tmp.kappa = pose_last.kappa;
        } else {
          pose_tmp.kappa = cal_kappa;
        }
      }
      // 计算累积距离
      if (is_first) {
        distance = 0;
        is_first = false;
      } else {
        double dis_tmp = LineMethod::calculateDistance(pose_tmp, pose_last);
        distance += dis_tmp;
      }
      trajectory_tmp.dis = distance;
      trajectory_tmp.x = pose_tmp.x;
      trajectory_tmp.y = pose_tmp.y;
      trajectory_tmp.theta = pose_tmp.theta;
      trajectory_tmp.kappa = pose_tmp.kappa;
      trajectory_tmp.type = TrajectoryType::TRAJECTORY_TYPE_NOT_WORK;
      if (path[i].w() == 1) {
        if (std::abs(pose_tmp.kappa) > 0.001) {
          trajectory_tmp.speed = max_v_turn_limit_;
        } else {
          trajectory_tmp.speed = max_v_turn_forward_;
        }
      } else {
        if (std::abs(pose_tmp.kappa) > 0.001) {
          trajectory_tmp.speed = -max_v_turn_limit_;
        } else {
          trajectory_tmp.speed = -max_v_turn_forward_;
        }
      }
      Pose2D implement_pose_v;
      implement_pose_v.x = -(implement_param_.common.work_center_to_mount_axle +
                             vehicle_param_.common.ref_point_to_mount);
      implement_pose_v.y = implement_param_.common.work_center_lateral_offset;
      implement_pose_v.theta = 0.0;
      implement_pose_v.kappa = 0.0;
      auto v_corner = CoordinateMethod::calVehicleCorner(pose_tmp, vehicle_);
      Pose2D implement_pose = CoordinateMethod::vehicle2Cartesian(pose_tmp, implement_pose_v);
      auto implement_corner = CoordinateMethod::calVehicleCorner(
          implement_pose, implement_param_.common.outline_work_center);
      auto all_corner = CoordinateMethod::cornerSplice(v_corner, implement_corner);

      // 若考虑边界约束
      if (is_consider_boundary_) {
        Point2D point_tmp;
        point_tmp.x = pose_tmp.x;
        point_tmp.y = pose_tmp.y;
        // 点不在空间内部
        if (!LineMethod::isPointInPolygon(point_tmp, boundary_.polygon.points)) {
          result_msg_ = "The point is outside of space !";
          search_traj.clear();
          result.error.error_type = CallbackType::CALLBACK_TYPE_FAILURE;
          result.error.message = result_msg_;
          result.ref_points.clear();
          return result;
          // 车辆轮廓检测
        } else {
          if (boundaryDetection(v_corner) && boundaryDetection(implement_corner)) {
            result_msg_ = "Boundary  collision !";
            search_traj.clear();
            result.error.error_type = CallbackType::CALLBACK_TYPE_FAILURE;
            result.error.message = result_msg_;
            result.ref_points.clear();
            return result;
          } else {
            search_traj.emplace_back(trajectory_tmp);
          }
        }
      } else {
        search_traj.emplace_back(trajectory_tmp);
      }
      // // 运动学限制检测（曲率检测）
      // if (std::abs(pose_tmp.kappa) > max_kappa_ + epsilon) {
      //   search_traj.clear();
      //   result_msg_ = "  The curvature constraint is not satisfied !  ";
      //   result.error.error_type = CallbackType::CALLBACK_TYPE_FAILURE;
      //   result.error.message = result_msg_;
      //   result.ref_points.clear();
      //   return result;
      // }
      pose_last = pose_tmp;
    }
    // 终点速度设置为0
    search_traj.back().speed = 0;
  } else {
    result_msg_ = "Search plan fail ! ";
    result.error.error_type = CallbackType::CALLBACK_TYPE_FAILURE;
    result.error.message = result_msg_;
    result.ref_points.clear();
    return result;
  }

  // 速度规划
  if (kinematic_limt_.is_consider_turning_speed_change) {
    auto speed_vec = speedGenerate(search_traj, start_speed, end_speed, max_v_turn_forward_);
    if (!speed_vec.empty() && speed_vec.size() == search_traj.size()) {
      for (int i = 0; i < speed_vec.size(); ++i) {
        search_traj[i].speed = speed_vec[i];
      }
    } else {
      result_msg_ = "Speed plan fail ! ";
      result.error.error_type = CallbackType::CALLBACK_TYPE_FAILURE;
      result.error.message = result_msg_;
      result.ref_points.clear();
      return result;
    }
  }

  result.error.error_type = CallbackType::CALLBACK_TYPE_SUCCESS;
  result.error.message = "Search planning success!";
  result.ref_points = search_traj;

  return result;
}

double SteeringPathPlanner::curvature(const zoomlion_planning::Point2D &p0,
                                      const zoomlion_planning::Point2D &p1,
                                      const zoomlion_planning::Point2D &p2) {
  // 使用三点估算曲率
  double dx1 = p1.x - p0.x;
  double dy1 = p1.y - p0.y;
  double dx2 = p2.x - p1.x;
  double dy2 = p2.y - p1.y;

  // double k = fabs(dx1 * dy2 - dy1 * dx2) / pow(dx1 * dx1 + dy1 * dy1, 1.5);
  double k = (dx1 * dy2 - dy1 * dx2) / pow(dx1 * dx1 + dy1 * dy1, 1.5);

  return k;
}

double SteeringPathPlanner::normalizeTo2Pi(double angle) {
  // 先对 2π 取模，确保在 [-2π, 2π] 范围内（处理极大/极小值）
  angle = std::fmod(angle, 2.0 * M_PI);

  // 如果是负数，加 2π 转为正
  if (angle < 0) {
    angle += 2.0 * M_PI;
  }

  return angle;
}

// bool SteeringPathPlanner::USpeedPlan(const int start_index, const int end_index,
//                                      const double start_speed, const double end_speed,
//                                      const double start_time, const bool is_upath) {
//   if (is_upath) {
//     double max_turn_v_for_angle = std::abs(max_steer_speed_ * min_radius_);
//     double max_turn_v_limit = std::abs(kinematic_limt_.speed_forward_limit);
//     double max_a = std::abs(kinematic_limt_.max_acc);
//     double max_dec = std::abs(kinematic_limt_.max_stop_acc);
//     if (Upath_trajectory_.empty()) {
//       return false;
//     }
//     Upath_trajectory_[start_index].speed = start_speed;
//     Upath_trajectory_[end_index].speed = end_speed;
//     // int start_index = 0;
//     // int end_index = Upath_trajectory_.size() - 1;
//     // int mid_index = int((end_index + start_index) / 2);
//     int mid_index = start_index;

//     double limit_v = max_v_turn_limit_;
//     int change_index = 0;
//     bool is_change =
//         calChangeIndex(limit_v, end_speed, mid_index, end_index, max_dec, true,
//         change_index);
//     double time = start_time;
//     // std::cout << "size: " << Upath_trajectory_.size() << std::endl;
//     // std::cout << "change_index: " << change_index << std::endl;

//     // 终点无需减速
//     if (!is_change) {
//       for (size_t i = start_index; i <= end_index; i++) {
//         if (i == start_index) {
//           Upath_trajectory_[start_index].speed = start_speed;
//           Upath_trajectory_[start_index].relative_time = time;
//         } else {
//           double s =
//               Upath_trajectory_[i].dis_accumulation - Upath_trajectory_[i -
//               1].dis_accumulation;
//           double v0 = Upath_trajectory_[i - 1].speed;
//           // 减速
//           if (v0 > limit_v) {
//             double t_tmp1 = (-v0 + std::sqrt(v0 * v0 + 2 * max_dec * s)) / max_dec;
//             // double t_tmp2 = (-v0 - std::sqrt(v0 * v0 + 2 * max_a * s)) /
//             // max_a; double t_tmp = t_tmp1 > t_tmp2 ? t_tmp1 : t_tmp2;
//             double v1 = v0 - max_dec * t_tmp1;
//             if (v1 < limit_v) {
//               Upath_trajectory_[i].speed = limit_v;
//               time = time + t_tmp1;
//               Upath_trajectory_[i].relative_time = time;
//             } else {
//               Upath_trajectory_[i].speed = v1;
//               time += t_tmp1;
//               //  std::cout<<"time3: " << time << std::endl;
//               Upath_trajectory_[i].relative_time = time;
//             }
//             // 加速
//           } else if (v0 < limit_v) {
//             double t_tmp1 = (-v0 + std::sqrt(v0 * v0 + 2 * max_a * s)) / max_a;
//             double v1 = v0 + max_a * t_tmp1;
//             if (v1 > limit_v) {
//               Upath_trajectory_[i].speed = limit_v;
//               time = time + t_tmp1;
//               Upath_trajectory_[i].relative_time = time;
//             } else {
//               Upath_trajectory_[i].speed = v1;
//               time += t_tmp1;
//               //  std::cout<<"time3: " << time << std::endl;
//               Upath_trajectory_[i].relative_time = time;
//             }
//           } else {
//             double t_tmp1 = s / limit_v;
//             Upath_trajectory_[i].speed = limit_v;
//             time = time + t_tmp1;
//             Upath_trajectory_[i].relative_time = time;
//           }
//         }
//       }
//       // 终点需要减速
//     } else {
//       for (size_t i = start_index; i <= end_index; i++) {
//         if (i == start_index) {
//           Upath_trajectory_[start_index].speed = start_speed;
//           Upath_trajectory_[start_index].relative_time = time;
//         } else {
//           double s =
//               Upath_trajectory_[i].dis_accumulation - Upath_trajectory_[i -
//               1].dis_accumulation;
//           double v0 = Upath_trajectory_[i - 1].speed;
//           // 到达减速点，开始减速
//           if (i > change_index) {
//             double t_tmp1 = (-v0 + std::sqrt(v0 * v0 + 2 * max_dec * s)) / max_dec;
//             double v1 = v0 - max_dec * t_tmp1;
//             if (v1 < end_speed) v1 = end_speed;
//             Upath_trajectory_[i].speed = v1;
//             time = time + t_tmp1;
//             Upath_trajectory_[i].relative_time = time;
//             continue;
//           }
//           // 未到达减速点，
//           // 减速
//           if (v0 > limit_v) {
//             double t_tmp1 = (-v0 + std::sqrt(v0 * v0 + 2 * max_dec * s)) / max_dec;
//             double v1 = v0 - max_dec * t_tmp1;
//             if (v1 < limit_v) {
//               Upath_trajectory_[i].speed = limit_v;
//               time = time + t_tmp1;
//               Upath_trajectory_[i].relative_time = time;
//             } else {
//               Upath_trajectory_[i].speed = v1;
//               time += t_tmp1;
//               //  std::cout<<"time3: " << time << std::endl;
//               Upath_trajectory_[i].relative_time = time;
//             }
//             // 加速
//           } else if (v0 < limit_v) {
//             double t_tmp1 = (-v0 + std::sqrt(v0 * v0 + 2 * max_a * s)) / max_a;
//             double v1 = v0 + max_a * t_tmp1;
//             if (v1 > limit_v) {
//               Upath_trajectory_[i].speed = limit_v;
//               time = time + t_tmp1;
//               Upath_trajectory_[i].relative_time = time;
//             } else {
//               Upath_trajectory_[i].speed = v1;
//               time += t_tmp1;
//               //  std::cout<<"time3: " << time << std::endl;
//               Upath_trajectory_[i].relative_time = time;
//             }
//           } else {
//             double t_tmp1 = s / limit_v;
//             Upath_trajectory_[i].speed = limit_v;
//             time = time + t_tmp1;
//             Upath_trajectory_[i].relative_time = time;
//           }
//         }
//       }
//       return true;
//     }

//     // 鱼尾型掉头路径里无换档的速度规划
//   } else {
//     double max_turn_v_for_angle = std::abs(max_steer_speed_ * min_radius_);
//     double max_turn_v_limit = std::abs(kinematic_limt_A_.speed_forward_limit);
//     double max_a = std::abs(kinematic_limt_A_.max_acc);
//     double max_dec = std::abs(kinematic_limt_A_.max_stop_acc);
//     if (Apath_trajectory_.empty()) {
//       return false;
//     }
//     // std::cout << "max_turn_v_for_angle: " << max_turn_v_for_angle <<
//     // std::endl; std::cout << "max_turn_v_limit: " << max_turn_v_limit <<
//     // std::endl; std::cout << "start_speed--2: " << start_speed << std::endl;
//     Apath_trajectory_[start_index].speed = start_speed;
//     Apath_trajectory_[end_index].speed = end_speed;
//     // int start_index = 0;
//     // int end_index = Apath_trajectory_.size() - 1;
//     // int mid_index = int((end_index + start_index) / 2);
//     int mid_index = start_index;

//     double limit_v = std::min(max_turn_v_limit, max_turn_v_for_angle);
//     int change_index = 0;
//     // std::cout << "end_index2: " << end_index << std::endl;
//     // std::cout << "limit_v: " << limit_v << std::endl;
//     // std::cout << "end_v--2: " << end_speed << std::endl;

//     bool is_change =
//         calChangeIndex(limit_v, end_speed, mid_index, end_index, max_dec, false,
//         change_index);
//     double time = start_time;
//     // std::cout << "size: " << Apath_trajectory_.size() << std::endl;
//     // std::cout << "change_index: " << change_index << std::endl;

//     // 终点无需减速
//     if (!is_change) {
//       for (size_t i = start_index; i <= end_index; i++) {
//         if (i == start_index) {
//           Apath_trajectory_[start_index].speed = start_speed;
//           Apath_trajectory_[start_index].relative_time = time;
//         } else {
//           double s =
//               Apath_trajectory_[i].dis_accumulation - Apath_trajectory_[i -
//               1].dis_accumulation;
//           double v0 = Apath_trajectory_[i - 1].speed;
//           // 减速
//           if (v0 > limit_v) {
//             double t_tmp1 = (-v0 + std::sqrt(v0 * v0 + 2 * max_dec * s)) / max_dec;
//             double v1 = v0 - max_dec * t_tmp1;
//             if (v1 < limit_v) {
//               Apath_trajectory_[i].speed = limit_v;
//               time = time + t_tmp1;
//               Apath_trajectory_[i].relative_time = time;
//             } else {
//               Apath_trajectory_[i].speed = v1;
//               time += t_tmp1;
//               //  std::cout<<"time3: " << time << std::endl;
//               Apath_trajectory_[i].relative_time = time;
//             }
//             // 加速
//           } else if (v0 < limit_v) {
//             double t_tmp1 = (-v0 + std::sqrt(v0 * v0 + 2 * max_a * s)) / max_a;
//             double v1 = v0 + max_a * t_tmp1;
//             if (v1 > limit_v) {
//               Apath_trajectory_[i].speed = limit_v;
//               time = time + t_tmp1;
//               Apath_trajectory_[i].relative_time = time;
//             } else {
//               Apath_trajectory_[i].speed = v1;
//               time += t_tmp1;
//               //  std::cout<<"time3: " << time << std::endl;
//               Apath_trajectory_[i].relative_time = time;
//             }
//           } else {
//             double t_tmp1 = s / limit_v;
//             Apath_trajectory_[i].speed = limit_v;
//             time = time + t_tmp1;
//             Apath_trajectory_[i].relative_time = time;
//           }
//         }
//       }
//       // 终点需要减速
//     } else {
//       for (size_t i = start_index; i <= end_index; i++) {
//         if (i == start_index) {
//           Apath_trajectory_[start_index].speed = start_speed;
//           Apath_trajectory_[start_index].relative_time = time;
//         } else {
//           double s =
//               Apath_trajectory_[i].dis_accumulation - Apath_trajectory_[i -
//               1].dis_accumulation;
//           double v0 = Apath_trajectory_[i - 1].speed;
//           // 到达减速点，开始减速
//           if (i > change_index) {
//             double t_tmp1 = (-v0 + std::sqrt(v0 * v0 + 2 * max_dec * s)) / max_dec;
//             double v1 = v0 - max_dec * t_tmp1;
//             if (v1 < end_speed) v1 = end_speed;
//             Apath_trajectory_[i].speed = v1;
//             time = time + t_tmp1;
//             Apath_trajectory_[i].relative_time = time;
//             continue;
//           }
//           // 未到达减速点，
//           // 减速
//           if (v0 > limit_v) {
//             double t_tmp1 = (-v0 + std::sqrt(v0 * v0 + 2 * max_dec * s)) / max_dec;
//             double v1 = v0 - max_dec * t_tmp1;
//             if (v1 < limit_v) {
//               Apath_trajectory_[i].speed = limit_v;
//               time = time + t_tmp1;
//               Apath_trajectory_[i].relative_time = time;
//             } else {
//               Apath_trajectory_[i].speed = v1;
//               time += t_tmp1;
//               //  std::cout<<"time3: " << time << std::endl;
//               Apath_trajectory_[i].relative_time = time;
//             }
//             // 加速
//           } else if (v0 < limit_v) {
//             double t_tmp1 = (-v0 + std::sqrt(v0 * v0 + 2 * max_a * s)) / max_a;
//             double v1 = v0 + max_a * t_tmp1;
//             if (v1 > limit_v) {
//               Apath_trajectory_[i].speed = limit_v;
//               time = time + t_tmp1;
//               Apath_trajectory_[i].relative_time = time;
//             } else {
//               Apath_trajectory_[i].speed = v1;
//               time += t_tmp1;
//               //  std::cout<<"time3: " << time << std::endl;
//               Apath_trajectory_[i].relative_time = time;
//             }
//           } else {
//             double t_tmp1 = s / limit_v;
//             Apath_trajectory_[i].speed = limit_v;
//             time = time + t_tmp1;
//             Apath_trajectory_[i].relative_time = time;
//           }
//         }
//       }
//       return true;
//     }
//   }
//   return true;
// }

// bool SteeringPathPlanner::ASpeedPlan(const double start_speed, const double end_speed) {
//   if (Apath_trajectory_.empty()) {
//     return false;
//   }
//   std::vector<int> num_index;
//   num_index.emplace_back(0);
//   double last_v = Apath_trajectory_[0].speed;
//   for (size_t i = 1; i < Apath_trajectory_.size(); i++) {
//     double cur_v = Apath_trajectory_[i].speed;
//     // std::cout<< "cur_v = "<< cur_v << std::endl;

//     if (last_v * cur_v < 0) {
//       num_index.emplace_back(i);
//       if (i == Apath_trajectory_.size() - 1) break;
//     }
//     if (i == Apath_trajectory_.size() - 1 && i != num_index[num_index.size() - 1]) {
//       num_index.emplace_back(i);
//     }
//     last_v = cur_v;
//   }
//   // 如果没有倒车换档，直接使用U型规划，返回
//   if (num_index.size() == 2) {
//     if (USpeedPlan(0, Apath_trajectory_.size() - 1, start_speed, end_speed, 0.0, false)) {
//       return true;
//     } else {
//       return false;
//     }
//   }

//   Apath_trajectory_[0].speed = start_speed;
//   Apath_trajectory_[Apath_trajectory_.size() - 1].speed = end_speed;

//   for (int i = 1; i < num_index.size(); i++) {
//     if (i == 1) {
//       if (!USpeedPlan(num_index[i - 1], num_index[i], start_speed, 0.0,
//                       Apath_trajectory_[num_index[i - 1]].relative_time, false)) {
//         // std::cout << "first speed plan success" << std::endl;
//         return false;
//       }
//       // int mid = int((num_index[i] + num_index[i - 1]) / 2);
//       // std::cout << "start_speed = " << start_speed << std::endl;
//       // std::cout << "start_index = " << num_index[i - 1] << std::endl;
//       // std::cout << "end_index = " << num_index[i] << std::endl;
//       // std::cout<< "start_time = "<<
//       // Apath_trajectory_[num_index[i-1]].relative_time << std::endl;
//       // std::cout<< "v_sign = "<< Apath_trajectory_[mid].speed << std::endl;
//       // std::cout<< "max_v_turn_forward_ = "<< max_v_turn_forward_ <<
//       // std::endl;

//       // TSpeed(start_speed, 0, num_index[i - 1], num_index[i],
//       //        Apath_trajectory_[num_index[i - 1]].relative_time,
//       //        Apath_trajectory_[mid].speed);
//       // Apath_trajectory_[num_index[i]].relative_time =
//       // Apath_trajectory_[num_index[i]].relative_time + 0.5;
//     } else if (i == num_index.size() - 1) {
//       // int mid = int((num_index[i] + num_index[i - 1]) / 2);
//       // std::cout << "2mid = " << mid << std::endl;
//       // std::cout << "2start_index = " << num_index[i - 1] << std::endl;
//       // std::cout << "2end_index = " << num_index[i] << std::endl;
//       // std::cout << "2start_time = "
//       //           << Apath_trajectory_[num_index[i - 1]].relative_time
//       //           << std::endl;
//       // std::cout << "2v_sign = " << Apath_trajectory_[mid].speed << std::endl;
//       // std::cout << "2max_v_turn_forward_ = " << max_v_turn_forward_
//       //           << std::endl;
//       // TSpeed(0, end_speed, num_index[i - 1], num_index[i],
//       //        Apath_trajectory_[num_index[i - 1]].relative_time,
//       //        Apath_trajectory_[mid].speed);
//       if (!USpeedPlan(num_index[i - 1], num_index[i], 0.0, end_speed,
//                       Apath_trajectory_[num_index[i - 1]].relative_time, false)) {
//         return false;
//       }
//     } else {
//       int mid = int((num_index[i] + num_index[i - 1]) / 2);
//       // std::cout<< "3mid = "<< mid << std::endl;
//       // std::cout<< "3start_index = "<< num_index[i-1] << std::endl;
//       // std::cout<< "3end_index = "<< num_index[i] << std::endl;
//       // std::cout<< "3start_time = "<<
//       // Apath_trajectory_[num_index[i-1]].relative_time << std::endl;
//       // std::cout<< "3v_sign = "<< Apath_trajectory_[mid].speed << std::endl;
//       // std::cout<< "3max_v_turn_forward_ = "<< max_v_turn_forward_ <<
//       // std::endl;
//       TSpeed(0, 0, num_index[i - 1], num_index[i],
//              Apath_trajectory_[num_index[i - 1]].relative_time,
//              Apath_trajectory_[mid].speed);
//       // Apath_trajectory_[num_index[i]].relative_time =
//       // Apath_trajectory_[num_index[i]].relative_time + 0.5;
//     }
//   }
//   return true;
// }

// void SteeringPathPlanner::TSpeed(const double start_v, const double end_v, const int
// start_index,
//                                  const int end_index, const double start_time,
//                                  const double v_sign) {
//   std::vector<double> num_time;
//   bool is_max = false;
//   // 起点有速度，终点速度为0
//   if (start_v != 0 && end_v == 0) {
//     int cur_index = 0;
//     Apath_trajectory_[end_index].speed = end_v;
//     Apath_trajectory_[start_index].speed = start_v;
//     Apath_trajectory_[start_index].relative_time = start_time;
//     double max_turn_v_for_angle = std::abs(max_steer_speed_ * min_radius_);
//     double max_v = max_v_turn_forward_;
//     if (v_sign > 0) {
//       max_v = std::min(std::abs(max_v_turn_forward_), max_turn_v_for_angle);
//     } else {
//       max_v = std::min(std::abs(max_v_turn_backward_), max_turn_v_for_angle);
//     }
//     for (size_t i = start_index + 1; i <= end_index; i++) {
//       double s = Apath_trajectory_[i].dis_accumulation - Apath_trajectory_[i -
//       1].dis_accumulation; double v0 = std::abs(Apath_trajectory_[i - 1].speed);
//       // std::cout<<"v0: " << v0 << std::endl;
//       // 弯道
//       // if(Apath_trajectory_[i].pose.kappa != 0){
//       // 需要减速
//       if (v0 > max_v) {
//         double t_tmp = (-v0 + std::sqrt(v0 * v0 + 2 * std::abs(max_dec_) * s)) /
//         std::abs(max_dec_);
//         // double t_tmp2 = (-v0 -  std::sqrt(v0*v0 + 2 * std::abs(max_dec_) *
//         // s)) /std::abs(max_dec_); double t_tmp = t_tmp1 > t_tmp2?
//         // t_tmp1:t_tmp2;
//         double v1 = v0 - std::abs(max_dec_) * t_tmp;
//         // std::cout<<"v1: " << v1 << std::endl;
//         // std::cout<<"v_sign: " << v_sign << std::endl;

//         if (v1 < max_v) {
//           Apath_trajectory_[i].speed = max_v;
//           // std::cout<<"v2: "  <<Apath_trajectory_[i].speed<< std::endl;
//           Apath_trajectory_[i].relative_time = Apath_trajectory_[i - 1].relative_time +
//           t_tmp; cur_index = i; break;
//         } else {
//           Apath_trajectory_[i].speed = v1;
//           // std::cout<<"v3: " << Apath_trajectory_[i].speed << std::endl;
//           //  std::cout<<"time3: " << time << std::endl;
//           Apath_trajectory_[i].relative_time = Apath_trajectory_[i - 1].relative_time +
//           t_tmp;
//         }
//       } else {
//         cur_index = i;
//         break;
//       }
//       // }
//     }
//     // std::cout<<"cur_index: " << cur_index<<std::endl;

//     // 从终点倒推速度
//     for (int i = end_index - 1; i > cur_index; i--) {
//       double v0 = Apath_trajectory_[i + 1].speed;
//       double s = Apath_trajectory_[i + 1].dis_accumulation -
//       Apath_trajectory_[i].dis_accumulation; double t_tmp = (-v0 + std::sqrt(v0 * v0 + 2 *
//       std::abs(max_dec_) * s)) / std::abs(max_dec_); double tmp_v = v0 + std::abs(max_dec_) *
//       t_tmp;
//       // std::cout<<"tmp_v: " << tmp_v<<std::endl;

//       // 如果达到了最大速度
//       if (is_max) {
//         if (v_sign > 0) {
//           Apath_trajectory_[i].speed = std::abs(max_v) * v_sign;
//           double t_tmp2 = s / std::abs(max_v);
//           num_time.emplace_back(t_tmp2);
//           continue;
//         } else {
//           Apath_trajectory_[i].speed = std::abs(max_v) * v_sign;
//           double t_tmp2 = s / std::abs(max_v);
//           num_time.emplace_back(t_tmp2);
//           continue;
//         }
//       }
//       if (v_sign > 0) {
//         if (tmp_v > max_v) {
//           Apath_trajectory_[i].speed = std::abs(max_v) * v_sign;
//           //  std::cout<<"----------v: " <<
//           //  Apath_trajectory_[i].speed<<std::endl;
//           num_time.emplace_back(t_tmp);
//           is_max = true;
//         } else {
//           Apath_trajectory_[i].speed = tmp_v;
//           //  std::cout<<"----------v: " <<
//           //  Apath_trajectory_[i].speed<<std::endl;
//           num_time.emplace_back(t_tmp);
//         }
//       } else {
//         if (tmp_v > std::abs(max_v_turn_backward_)) {
//           Apath_trajectory_[i].speed = std::abs(max_v) * v_sign;
//           num_time.emplace_back(t_tmp);
//           is_max = true;
//         } else {
//           Apath_trajectory_[i].speed = std::abs(tmp_v) * v_sign;
//           num_time.emplace_back(t_tmp);
//         }
//       }
//     }
//     // 添加时间
//     for (int i = cur_index + 1; i <= end_index; i++) {
//       int index_tmp = num_time.size() - 1 - (i - (cur_index + 1));
//       Apath_trajectory_[i].relative_time =
//           Apath_trajectory_[i - 1].relative_time + num_time[index_tmp];
//       // std::cout<<"time----： "<<Apath_trajectory_[i].relative_time
//       // <<std::endl;
//     }

//     // 第二种情况，起点和终点的速度均为0
//   } else if (start_v == 0 && end_v == 0) {
//     int mid_index = int((end_index + start_index) / 2);
//     Apath_trajectory_[start_index].speed = start_v;
//     Apath_trajectory_[start_index].relative_time = start_time;
//     Apath_trajectory_[end_index].speed = end_v;
//     // std::cout<< "start_v : "<< start_v<<std::endl;
//     // std::cout<< "start_t : "<<
//     // Apath_trajectory_[start_index].relative_time<<std::endl;
//     // std::cout<< "start_index : "<< start_index<<std::endl;
//     // std::cout<< "end_index : "<< end_index<<std::endl;

//     double max_v = max_v_turn_forward_;
//     double max_v_for_angle = max_steer_speed_ * min_radius_;
//     // 根据是前进还是倒车设置速度限制
//     if (v_sign > 0) {
//       max_v = std::min(std::abs(max_v_turn_forward_), max_v_for_angle);
//     } else {
//       max_v = std::min(std::abs(max_v_turn_backward_), max_v_for_angle);
//     }
//     double s_mid = Apath_trajectory_[mid_index].dis_accumulation -
//                    Apath_trajectory_[start_index].dis_accumulation;
//     double t_tmp =
//         (-start_v + std::sqrt(start_v * start_v + 2 * std::abs(max_a_) * s_mid)) /
//         std::abs(max_a_);
//     double v_mid = start_v + std::abs(max_a_) * t_tmp;
//     // std::cout<< "s_mid : "<< s_mid<<std::endl;
//     // std::cout<< "t_tmp : "<< t_tmp<<std::endl;
//     // std::cout<< "v_mid : "<< v_mid<<std::endl;

//     // 梯形
//     if (v_mid >= max_v) {
//       int change_index = mid_index;
//       // std::cout<<"------index1:  "<< change_index<<std::endl;

//       // 计算开始减速的位置下标。
//       for (int j = end_index - 1; j > mid_index; j--) {
//         double v0 = Apath_trajectory_[j + 1].speed;
//         double s =
//             Apath_trajectory_[j + 1].dis_accumulation -
//             Apath_trajectory_[j].dis_accumulation;
//         double t_tmp = (-v0 + std::sqrt(v0 * v0 + 2 * std::abs(max_dec_) * s)) /
//         std::abs(max_dec_); double tmp_v = v0 + std::abs(max_dec_) * t_tmp;
//         // std::cout << "V0: " << v0 << std::endl;
//         // std::cout<<"s0: "<< s<<std::endl;
//         // std::cout<<"t_tmp: "<< t_tmp<<std::endl;
//         // std::cout<<"max_v: "<< max_v<<std::endl;
//         // std::cout<<"tmp_v: "<< tmp_v<<std::endl;
//         Apath_trajectory_[j].speed = tmp_v;

//         if (tmp_v >= max_v) {
//           change_index = j + 1;
//           // std::cout<<"++++index:  "<< change_index<<std::endl;
//           break;
//         }
//       }
//       // 梯形速度规划
//       for (int i = start_index + 1; i <= end_index; i++) {
//         double v0 = std::abs(Apath_trajectory_[i - 1].speed);
//         double s =
//             Apath_trajectory_[i].dis_accumulation - Apath_trajectory_[i -
//             1].dis_accumulation;
//         double t_tmp = (-v0 + std::sqrt(v0 * v0 + 2 * std::abs(max_a_) * s)) /
//         std::abs(max_a_); double tmp_v = v0 + std::abs(max_a_) * t_tmp; if (is_max) {
//           if (i > change_index) {
//             double a = -1 * 2 * std::abs(max_dec_) * s;
//             if (std::abs(a) > v0 * v0) {
//               a = -1 * v0 * v0;
//             }
//             double t_tmp3 = (-v0 + std::sqrt(v0 * v0 + a)) / -1 * std::abs(max_dec_);
//             double tmp_v3 = v0 + (-1) * std::abs(max_dec_) * t_tmp3;
//             // std::cout << "v0-----" <<v0<< std::endl;
//             // std::cout << "s-----" <<s<< std::endl;
//             // std::cout << "t_tmp3-----" <<t_tmp3<< std::endl;
//             // std::cout << "tmp_v3-----" <<tmp_v3<< std::endl;

//             if (tmp_v3 < 0) {
//               tmp_v3 = 0;
//             }
//             Apath_trajectory_[i].speed = tmp_v3 * v_sign;
//             Apath_trajectory_[i].relative_time = Apath_trajectory_[i - 1].relative_time +
//             t_tmp3;
//           } else {
//             Apath_trajectory_[i].speed = max_v * v_sign;
//             double t_tmp2 = s / max_v;
//             Apath_trajectory_[i].relative_time = Apath_trajectory_[i - 1].relative_time +
//             t_tmp2;
//           }
//           continue;
//         }
//         if (tmp_v >= max_v) {
//           Apath_trajectory_[i].speed = max_v * v_sign;
//           Apath_trajectory_[i].relative_time = Apath_trajectory_[i - 1].relative_time +
//           t_tmp; is_max = true;
//         } else {
//           Apath_trajectory_[i].speed = tmp_v * v_sign;
//           Apath_trajectory_[i].relative_time = Apath_trajectory_[i - 1].relative_time +
//           t_tmp;
//         }
//       }
//       // 三角形
//     } else {
//       for (int i = start_index + 1; i <= end_index; i++) {
//         double v0 = std::abs(Apath_trajectory_[i - 1].speed);
//         double s =
//             Apath_trajectory_[i].dis_accumulation - Apath_trajectory_[i -
//             1].dis_accumulation;
//         double t_tmp = (-v0 + std::sqrt(v0 * v0 + 2 * std::abs(max_a_) * s)) /
//         std::abs(max_a_); double tmp_v = v0 + std::abs(max_a_) * t_tmp; if (i > mid_index) {
//           double t_tmp3 =
//               (-v0 + std::sqrt(v0 * v0 + 2 * -1 * std::abs(max_a_) * s)) / -1 *
//               std::abs(max_a_);
//           double tmp_v3 = v0 + -1 * std::abs(max_a_) * t_tmp3;
//           if (tmp_v < 0) tmp_v = 0;
//           Apath_trajectory_[i].speed = tmp_v3 * v_sign;
//           Apath_trajectory_[i].relative_time = Apath_trajectory_[i - 1].relative_time +
//           t_tmp3; continue;
//         }
//         if (is_max) {
//           Apath_trajectory_[i].speed = max_v * v_sign;
//           double t_tmp2 = s / max_v;
//           Apath_trajectory_[i].relative_time = Apath_trajectory_[i - 1].relative_time +
//           t_tmp2; continue;
//         }
//         if (tmp_v >= max_v) {
//           Apath_trajectory_[i].speed = max_v * v_sign;
//           Apath_trajectory_[i].relative_time = Apath_trajectory_[i - 1].relative_time +
//           t_tmp; is_max = true;
//         } else {
//           Apath_trajectory_[i].speed = tmp_v * v_sign;
//           Apath_trajectory_[i].relative_time = Apath_trajectory_[i - 1].relative_time +
//           t_tmp;
//         }
//       }
//     }
//     // 增加1.5s的停车时间
//     Apath_trajectory_[end_index].relative_time = Apath_trajectory_[end_index].relative_time;

//     // 第三种情况，起点为0，终点速度不为0
//   } else if (start_v == 0 && end_v != 0) {
//     Apath_trajectory_[start_index].speed = start_v;
//     Apath_trajectory_[start_index].relative_time = start_time;
//     Apath_trajectory_[end_index].speed = end_v;
//     double max_v = max_v_turn_forward_;
//     double max_v_for_angle = max_steer_speed_ * min_radius_;
//     if (v_sign > 0) {
//       max_v = std::min(std::abs(max_v_turn_forward_), max_v_for_angle);
//     } else {
//       max_v = std::min(std::abs(max_v_turn_backward_), max_v_for_angle);
//     }
//     for (int i = start_index + 1; i <= end_index; i++) {
//       double v0 = std::abs(Apath_trajectory_[i - 1].speed);
//       double s = Apath_trajectory_[i].dis_accumulation - Apath_trajectory_[i -
//       1].dis_accumulation; double t_tmp = (-v0 + std::sqrt(v0 * v0 + 2 * std::abs(max_dec_) *
//       s)) / std::abs(max_dec_); double tmp_v = v0 + std::abs(max_dec_) * t_tmp;

//       if (is_max) {
//         Apath_trajectory_[i].speed = max_v * v_sign;
//         double t_tmp2 = s / max_v;
//         Apath_trajectory_[i].relative_time = Apath_trajectory_[i - 1].relative_time + t_tmp2;
//         continue;
//       }
//       if (tmp_v >= max_v) {
//         Apath_trajectory_[i].speed = max_v * v_sign;
//         Apath_trajectory_[i].relative_time = Apath_trajectory_[i - 1].relative_time + t_tmp;
//         is_max = true;
//       } else {
//         Apath_trajectory_[i].speed = tmp_v * v_sign;
//         Apath_trajectory_[i].relative_time = Apath_trajectory_[i - 1].relative_time + t_tmp;
//       }
//     }
//   }
// }

// bool SteeringPathPlanner::calChangeIndex(const double limit_v, const double end_v,
//                                          const int mid_index, const int end_index,
//                                          const double max_dec, const bool is_upath,
//                                          int& change_index) {
//   const double epsilon = 0.01;
//   if (std::abs(end_v - limit_v) <= epsilon) {
//     return false;
//   }
//   change_index = 0;
//   if (is_upath) {
//     for (int j = end_index - 1; j > mid_index; j--) {
//       double v0 = Upath_trajectory_[j + 1].speed;
//       double s = Upath_trajectory_[j + 1].dis_accumulation -
//       Upath_trajectory_[j].dis_accumulation; double t_tmp = (-v0 + std::sqrt(v0 * v0 + 2 *
//       std::abs(max_dec) * s)) / std::abs(max_dec); double tmp_v = v0 + std::abs(max_dec) *
//       t_tmp; Upath_trajectory_[j].speed = tmp_v; if (tmp_v > limit_v) {
//         change_index = j - 1;
//         break;
//       }
//       change_index = j;
//     }
//   } else {
//     for (int j = end_index - 1; j > mid_index; j--) {
//       double v0 = Apath_trajectory_[j + 1].speed;
//       double s = Apath_trajectory_[j + 1].dis_accumulation -
//       Apath_trajectory_[j].dis_accumulation; double t_tmp = (-v0 + std::sqrt(v0 * v0 + 2 *
//       std::abs(max_dec) * s)) / std::abs(max_dec); double tmp_v = v0 + std::abs(max_dec) *
//       t_tmp; Apath_trajectory_[j].speed = tmp_v;

//       if (tmp_v > limit_v) {
//         change_index = j - 1;
//         break;
//       }
//       change_index = j;
//     }
//   }
//   if (change_index != 0) {
//     return true;
//   } else {
//     return false;
//   }
// }

std::vector<double> SteeringPathPlanner::speedGenerate(
    const std::vector<TrajectoryPoint> &ref_points, const double start_speed,
    const double end_speed, const double max_straight_v) {
  if (ref_points.empty()) return {};

  size_t N = ref_points.size();
  std::vector<double> v_max(N);
  std::vector<double> v_forward(N);
  std::vector<double> v_backward(N);
  std::vector<double> v_profile(N);

  // 假设 kappa[i] 对应 s[i]
  std::vector<double> kappa_prime(N, 0.0);
  for (int i = 1; i < N - 1; ++i) {
    double ds = ref_points[i + 1].dis - ref_points[i - 1].dis;
    if (std::abs(ds) > 1e-6) {
      kappa_prime[i] = (ref_points[i + 1].kappa - ref_points[i - 1].kappa) / ds;  // 中心差分
    }
  }
  // 边界点用前向/后向差分
  if (N > 1) {
    kappa_prime[0] =
        (ref_points[1].kappa - ref_points[0].kappa) / (ref_points[1].dis - ref_points[0].dis);
    kappa_prime[N - 1] = (ref_points[N - 1].kappa - ref_points[N - 2].kappa) /
                         (ref_points[N - 1].dis - ref_points[N - 2].dis);
  }

  // Step 1: 计算各点的物理+道路速度上限
  for (size_t i = 0; i < N; ++i) {
    double k = std::abs(ref_points[i].kappa);
    double dkappa = std::abs(kappa_prime[i]);

    double v1 = max_straight_v;
    // 1. 横摆角速度约束
    double v2 = std::numeric_limits<double>::max();
    if (k > 0.001) {
      v2 = std::abs(kinematic_limt_.max_centripetal_acc / k);
      v2 = std::min(v2, kinematic_limt_.speed_turning_backward_limit);
    }
    // 2. 转向角速度约束
    double v3 = std::numeric_limits<double>::max();

    if (std::abs(dkappa) > 0.001) {
      v3 = max_steer_speed_ / (wheelbase_ * std::abs(dkappa));
    }

    v_max[i] = std::min({v1, v2, v3});
    v_max[i] = std::max(0.01, v_max[i]);  // 避免除零
  }

  // Step 2: Forward pass — 从起点加速
  v_forward[0] = start_speed;
  for (size_t i = 1; i < N; ++i) {
    double ds = ref_points[i].dis - ref_points[i - 1].dis;
    if (ds <= 0) {
      v_forward[i] = v_forward[i - 1];
      continue;
    }
    // v^2 = v0^2 + 2*a*ds
    double v_from_acc = std::sqrt(v_forward[i - 1] * v_forward[i - 1] + 2.0 * max_a_ * ds);
    v_forward[i] = std::min(v_max[i], v_from_acc);
  }

  // Step 3: Backward pass — 从终点减速
  v_backward[N - 1] = end_speed;
  for (size_t i = N - 1; i > 0; --i) {
    double ds = ref_points[i].dis - ref_points[i - 1].dis;
    if (ds <= 0) {
      v_backward[i - 1] = v_backward[i];
      continue;
    }
    double v_from_dec = std::sqrt(v_backward[i] * v_backward[i] - 2.0 * (-max_dec_) * ds);
    // 注意：a_min 是负值，所以 -2*a_min*ds 是正的
    v_backward[i - 1] = std::min(v_max[i - 1], v_from_dec);
  }

  // Step 4: 取 forward 和 backward 的较小值（确保双向可行）
  for (size_t i = 0; i < N; ++i) {
    v_profile[i] = std::min(v_forward[i], v_backward[i]);
  }

  return v_profile;
}

std::vector<std::vector<State>> SteeringPathPlanner::addSwitchGearLength(
    const std::vector<std::vector<State>> &path_list, const double len,
    const double discretization) {
  std::vector<std::vector<State>> adjust_path_list;
  for (int i = 0; i < path_list.size(); ++i) {
    std::vector<State> tmp_path;
    auto last_point = path_list[i].front();
    for (int j = 0; j < path_list[i].size(); ++j) {
      if (last_point.d != path_list[i][j].d) {
        double dis = discretization;
        double sin_theta = sin(last_point.theta);
        double cos_theta = cos(last_point.theta);
        auto tmp_point = tmp_path.back();
        while (dis <= len) {
          if (tmp_point.d > 0) {
            tmp_point.x = last_point.x + dis * cos_theta;
            tmp_point.y = last_point.y + dis * sin_theta;
          } else {
            tmp_point.x = last_point.x - dis * cos_theta;
            tmp_point.y = last_point.y - dis * sin_theta;
          }
          tmp_point.kappa = 0.0;
          tmp_path.emplace_back(tmp_point);
          dis += discretization;
        }
        last_point = tmp_path.back();
        dis = discretization;
        while (dis <= len) {
          tmp_point.d = -last_point.d;
          tmp_point.kappa = 0.0;
          if (tmp_point.d > 0) {
            tmp_point.x = last_point.x + dis * cos_theta;
            tmp_point.y = last_point.y + dis * sin_theta;
          } else {
            tmp_point.x = last_point.x - dis * cos_theta;
            tmp_point.y = last_point.y - dis * sin_theta;
          }
          tmp_path.emplace_back(tmp_point);
          dis += discretization;
        }
      }
      tmp_path.emplace_back(path_list[i][j]);
      last_point = path_list[i][j];
    }
    adjust_path_list.emplace_back(tmp_path);
  }
  return adjust_path_list;
}
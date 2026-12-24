#include "steering_plan/planning_interface.h"

#include <cmath>

#include "iostream"
#include "steering_plan/planning_data_config.h"
#include "steering_plan/steering_planner.h"
using zoomlion_planning::TrajectoryPoint;

namespace zoomlion_planning {
// TurnAroundResultType UTurnPlanning(
//     const Pose2D& start_pose, const double start_speed, const Pose2D& end_pose,
//     const double end_speed, const bool is_consider_boundary, const Outline2D& boundary,
//     const VehicleParam& vehicle_param, const ImplementParam& implement_param,
//     const KinematicLimit& kinematic_limt, const bool is_change_kappa, std::string&
//     result_message, std::shared_ptr<std::list<TrajectoryPoint>> trajectory_ptr, const double
//     discretization) {
//   auto steering_plan = std::make_unique<SteeringPathPlanner>(is_consider_boundary, boundary,
//   false,
//                                                              vehicle_param, implement_param);
//   steering_plan->setUSpeedLimit(kinematic_limt);
//   steering_plan->setKappaFlag(is_change_kappa);

//   double max_steer_speed = vehicle_param.max_lateral_angular_speed * vehicle_param.min_radius;
//   double max_turn_v_limit = std::abs(kinematic_limt.speed_forward_limit);
//   double max_v = std::min(max_steer_speed, max_turn_v_limit);
//   double delta_r =
//       vehicle_param.wheelbase / tan(discretization / max_v *
//       vehicle_param.max_steer_angular_speed);
//   double sigma = (1 / delta_r) / discretization;

//   if (sigma < 0.15) {
//     sigma = 0.15;
//   }
//   if (sigma > 0.5) {
//     sigma = 0.5;
//   }
//   double last_kappa = -1;
//   // sigma = 0.5;
//   switch (steering_plan->UPlan(start_pose, start_speed, end_pose, end_speed, sigma,
//   discretization,
//                                true)) {
//     case TurnAroundResultType::SUCCESS:
//       for (const auto& tra_point : steering_plan->get_Utrajectory()) {
//         // if (tra_point.pose.kappa != last_kappa) {
//         //   trajectory_ptr->emplace_back(tra_point);
//         // }
//         // last_kappa = tra_point.pose.kappa;
//         trajectory_ptr->emplace_back(tra_point);
//       }
//       result_message = steering_plan->get_result_msg();
//       // std::cout << result_message << std::endl;
//       return TurnAroundResultType::SUCCESS;
//       break;
//     case TurnAroundResultType::FAIL_BOUNDARY_LIMIT:
//       result_message = steering_plan->get_result_msg();
//       // std::cout << result_message << std::endl;
//       return TurnAroundResultType::FAIL_BOUNDARY_LIMIT;
//       break;
//     case TurnAroundResultType::FAIL_INPUT_ERROR:
//       result_message = steering_plan->get_result_msg();
//       // std::cout << result_message << std::endl;
//       return TurnAroundResultType::FAIL_INPUT_ERROR;
//       break;
//     case TurnAroundResultType::FAIL_INTERNAL_ERROR:
//       result_message = steering_plan->get_result_msg();
//       // std::cout << result_message << std::endl;
//       return TurnAroundResultType::FAIL_INTERNAL_ERROR;
//       break;
//     case TurnAroundResultType::FAIL_KINEMATIC_LIMIT:
//       result_message = steering_plan->get_result_msg();
//       // std::cout << result_message << std::endl;
//       return TurnAroundResultType::FAIL_KINEMATIC_LIMIT;
//       break;
//     default:
//       result_message = "UNKNOW_ERROR";
//       // std::cout << result_message << std::endl;
//       return TurnAroundResultType::UNKNOW_ERROR;
//       break;
//   }
// }

// TurnAroundResultType ATurnPlanning(
//     const Pose2D& start_pose, const double start_speed, const Pose2D& end_pose,
//     const double end_speed, bool is_consider_boundary, const Outline2D& boundary,
//     const VehicleParam& vehicle_param, const ImplementParam& implement_param,
//     const KinematicLimitTwoWay& kinematic_limt_A, std::string& result_message,
//     std::shared_ptr<std::list<TrajectoryPoint>> trajectory_ptr, const double discretization) {
//   auto steering_plan = std::make_unique<SteeringPathPlanner>(
//       is_consider_boundary, boundary, kinematic_limt_A.can_switch_kappa_mutate, vehicle_param,
//       implement_param);
//   steering_plan->setASpeedLimit(kinematic_limt_A);

//   double delta_r =
//       vehicle_param.wheelbase / tan(discretization / kinematic_limt_A.speed_forward_limit *
//                                     vehicle_param.max_steer_angular_speed);
//   double sigma = (1 / delta_r) / discretization;
//   if (sigma < 0.15) {
//     sigma = 0.15;
//   }
//   if (sigma > 0.5) {
//     sigma = 0.5;
//   }
//   double last_kappa = -10;
//   TrajectoryPoint last_point;
//   TrajectoryPoint last_push_point;
//   switch (
//       steering_plan->APlan(start_pose, start_speed, end_pose, end_speed, sigma, discretization))
//       {
//     case TurnAroundResultType::SUCCESS:
//       for (const auto& tra_point : steering_plan->get_Atrajectory()) {
//         // if (tra_point.pose.kappa != last_kappa && last_point != last_push_point) {
//         //   if (last_kappa != -10) {
//         //     trajectory_ptr->emplace_back(last_point);
//         //   }
//         // }
//         // if (tra_point.pose.kappa != last_kappa) {
//         //   trajectory_ptr->emplace_back(tra_point);
//         //   last_push_point = tra_point;
//         // }
//         // last_kappa = tra_point.pose.kappa;
//         // last_point = tra_point;
//         trajectory_ptr->emplace_back(tra_point);
//       }

//       result_message = steering_plan->get_result_msg();
//       // std::cout << result_message << std::endl;
//       return TurnAroundResultType::SUCCESS;
//       break;
//     case TurnAroundResultType::FAIL_BOUNDARY_LIMIT:
//       result_message = steering_plan->get_result_msg();
//       std::cout << result_message << std::endl;
//       return TurnAroundResultType::FAIL_BOUNDARY_LIMIT;
//       break;
//     case TurnAroundResultType::FAIL_INPUT_ERROR:
//       result_message = steering_plan->get_result_msg();
//       std::cout << result_message << std::endl;
//       return TurnAroundResultType::FAIL_INPUT_ERROR;
//       break;
//     case TurnAroundResultType::FAIL_INTERNAL_ERROR:
//       result_message = steering_plan->get_result_msg();
//       std::cout << result_message << std::endl;
//       return TurnAroundResultType::FAIL_INTERNAL_ERROR;
//       break;
//     case TurnAroundResultType::FAIL_KINEMATIC_LIMIT:
//       result_message = steering_plan->get_result_msg();
//       std::cout << result_message << std::endl;
//       return TurnAroundResultType::FAIL_KINEMATIC_LIMIT;
//       break;
//     default:
//       result_message = "UNKNOW_ERROR";
//       std::cout << result_message << std::endl;
//       return TurnAroundResultType::UNKNOW_ERROR;
//       break;
//   }
// }

TurnPlanningResult TurnPlanning(const Pose2D &start_pose, const Pose2D &end_pose,
                                const bool is_consider_boundary, const Boundary &boundary,
                                const VehicleParam &vehicle_param,
                                const ImplementParam &implement_param,
                                const KinematicParam &kinematic_limt, const TurnType &type,
                                const double turn_switch_extend_dis, const double discretization) {
  TurnPlanningResult plan_result;
  auto steering_plan =
      std::make_unique<SteeringPathPlanner>(is_consider_boundary, boundary, kinematic_limt,
                                            vehicle_param, implement_param, turn_switch_extend_dis);
  double delta_r = vehicle_param.ackman.wheelbase /
                   tan(discretization / kinematic_limt.speed_turning_backward_limit *
                       vehicle_param.ackman.max_steer_angular_speed);
  double sigma = (1 / delta_r) / discretization;
  if (sigma < 0.15) {
    sigma = 0.15;
  }
  if (sigma > 0.5) {
    sigma = 0.5;
  }
  switch (type) {
    case TurnType::TURN_TYPE_AUTO:
      plan_result = steering_plan->APlan(start_pose, 0.0, end_pose, 0.0, sigma, discretization);
      std::cout << "TURN_TYPE_AUTO" << std::endl;
      break;
    case TurnType::TURN_TYPE_FORWARD:
      plan_result =
          steering_plan->UPlan(start_pose, 0.0, end_pose, 0.0, sigma, discretization, true);
      std::cout << "TURN_TYPE_FORWARD" << std::endl;
      break;
    case TurnType::TURN_TYPE_OMEGA:
      plan_result =
          steering_plan->UPlan(start_pose, 0.0, end_pose, 0.0, sigma, discretization, true);
      std::cout << "TURN_TYPE_OMEGA" << std::endl;
      break;
    case TurnType::TURN_TYPE_8:
      plan_result = steering_plan->SearchPlan(start_pose, 0.0, end_pose, 0.0, discretization);
      std::cout << "TURN_TYPE_8" << std::endl;
      break;
    case TurnType::TURN_TYPE_FISH:
      plan_result = steering_plan->APlan(start_pose, 0.0, end_pose, 0.0, sigma, discretization);
      std::cout << "TURN_TYPE_FISH" << std::endl;
      break;
    case TurnType::TURN_TYPE_Y:
      plan_result = steering_plan->APlan(start_pose, 0.0, end_pose, 0.0, sigma, discretization);
      std::cout << "TURN_TYPE_Y" << std::endl;
      break;
    case TurnType::TURN_TYPE_K:
      plan_result = steering_plan->APlan(start_pose, 0.0, end_pose, 0.0, sigma, discretization);
      std::cout << "TURN_TYPE_K" << std::endl;
      break;
    case TurnType::TURN_TYPE_SPECIAL_U:
      steering_plan->setKappaFlag(true);
      plan_result =
          steering_plan->UPlan(start_pose, 0.0, end_pose, 0.0, sigma, discretization, true);
      std::cout << "TURN_TYPE_SPECIAL_U" << std::endl;
      break;
    default:
      break;
  }
  return plan_result;
}

}  // namespace zoomlion_planning

#include "lattice_planner.h"

#include <cmath>
#include <iostream>

namespace
{

bool IsFinite(const PlanningTrajectoryPoint &point)
{
  return std::isfinite(point.x) && std::isfinite(point.y) &&
         std::isfinite(point.theta) && std::isfinite(point.kappa) &&
         std::isfinite(point.v) && std::isfinite(point.a) &&
         std::isfinite(point.relative_time) && std::isfinite(point.s) &&
         std::isfinite(point.d) && std::isfinite(point.d_d) &&
         std::isfinite(point.d_dd);
}

bool IsNumericTrajectoryValid(const DiscretizedTrajectory &trajectory)
{
  if (trajectory.empty())
  {
    return false;
  }

  for (const auto &point : trajectory)
  {
    if (!IsFinite(point))
    {
      std::cout << "[trajectory.reject] non-finite point: t="
                << point.relative_time << " x=" << point.x
                << " y=" << point.y << " v=" << point.v
                << " d=" << point.d << " d'=" << point.d_d
                << " d''=" << point.d_dd << std::endl;
      return false;
    }

    // d' 等横向状态一旦变成坏解，会在 Frenet->Cartesian 中放大成伪速度。
    if (std::abs(point.v) > Config_.FLAGS_speed_upper_bound + 1.0e-3)
    {
      std::cout << "[trajectory.reject] speed out of bound: t="
                << point.relative_time << " v=" << point.v
                << " limit=" << Config_.FLAGS_speed_upper_bound
                << " d'=" << point.d_d << " d''=" << point.d_dd
                << std::endl;
      return false;
    }
  }
  return true;
}

void MarkLateralTrajectoryInvalid()
{
  const int st = global_result.planner_status;
  if (st != PLANNER_START_TOO_FAR &&
      st != PLANNER_START_YAW_TOO_FAR &&
      st != PLANNER_OBSTACLE_STOP_NEED_DETOUR &&
      st != PLANNER_MQTT_OBSTACLE_STOP &&
      st != PLANNER_DETOUR_NOT_ENOUGH &&
      st != PLANNER_OVERTAKE_NOT_ENOUGH)
  {
    global_result.planner_status = PLANNER_LATERAL_NO_SOLUTION;
  }
}

} // namespace

// namespace
// {
std::vector<PathPoint> ComputeMethod::ToDiscretizedReferenceLine(const std::vector<ReferencePoint> &ref_points)
{
  double s = 0.0;
  std::vector<PathPoint> path_points;
  for (const auto &ref_point : ref_points)
  {
    PathPoint path_point;
    path_point.set_x(ref_point.x_);
    path_point.set_y(ref_point.y_);
    path_point.set_theta(ref_point.heading());
    path_point.set_kappa(ref_point.kappa());
    path_point.set_dkappa(ref_point.dkappa());

    if (!path_points.empty())
    {
      double dx = path_point.x - path_points.back().x;
      double dy = path_point.y - path_points.back().y;
      s += std::sqrt(dx * dx + dy * dy);
    }
    path_point.set_s(s);
    path_points.push_back(std::move(path_point));
  }
  return path_points;
}

void ComputeMethod::ComputeInitFrenetState(const ReferencePoint &matched_point,
                                           const InitialConditions &cartesian_state,
                                           std::array<double, 3> *ptr_s,
                                           std::array<double, 3> *ptr_d)
{
  CartesianFrenetConverter::cartesian_to_frenet(
      matched_point.accumulated_s_, matched_point.x_, matched_point.y_,
      matched_point.heading_, matched_point.kappa_, matched_point.dkappa_,
      cartesian_state.x_init, cartesian_state.y_init,
      cartesian_state.v_init, cartesian_state.a_init,
      cartesian_state.theta_init,
      cartesian_state.kappa_init, ptr_s, ptr_d);
}

// } // namespace

double LatticePlanner::get_stop_mode()
{
  return stop_mode;
}

double LatticePlanner::init_ego_s()
{
  return init_s0;
}

double LatticePlanner::get_stop_s()
{
  return init_s0;
}

LatticePlanner::LatticePlanner()
{
  ros::NodeHandle nh_;
  Obstacle_Prediction_ = nh_.advertise<geometry_msgs::PoseArray>("/xsj/obstacle/obstacle_prediction", 10); // 发布预测轨迹
  obs_mode = false;
  stop_mode = 0.0;
  init_s0 = 0.0;
}

double LatticePlanner::normalizeYawToRadian(double radian)
{
  while (radian > M_PI)
  {
    radian -= 2 * M_PI;
  }
  while (radian < -M_PI)
  {
    radian += 2 * M_PI;
  }
  return radian;
}

/*轨迹的生成规划*/
DiscretizedTrajectory LatticePlanner::LatticePlan(
    const InitialConditions &planning_init_point,
    PlanningTarget &planning_target,
    const std::vector<const Obstacle *> &obstacles,
    const std::vector<double> &accumulated_s,
    const std::vector<ReferencePoint> &reference_points, const bool &lateral_optimization,
    const double &init_relative_time, const double &lon_decision_horizon,
    std::shared_ptr<PathTimeGraph> &ptr_path_time_graph) // RIO
{
  // std::cout << "init_relative_time:++++++++++++++++++++++++++++++" << init_relative_time << std::endl;
  DiscretizedTrajectory Optim_trajectory;
  bool rejected_invalid_numeric_trajectory = false;

  // 1. compute the matched point of the init planning point on the reference line.
  ReferencePoint matched_point = PathMatcher::MatchToPath(reference_points, planning_init_point.x_init,
                                                          planning_init_point.y_init, true, planning_init_point.theta_init);

  // 2. according to the matched point, compute the init state in Frenet frame.
  std::array<double, 3> init_s;
  std::array<double, 3> init_d;
  ComputeMethod::ComputeInitFrenetState(matched_point, planning_init_point, &init_s, &init_d);
  // std::cout << "init_d0:" << init_d[0]  << "init_d1:" << init_d[1] << "init_d2:" << init_d[2] << std::endl;

  // double duration_millsecond_00 = std::chrono::duration<double, std::milli>(beforeTime_01 - beforeTime_0).count();

  // std::cout << "time_00:" << duration_millsecond_00 << "ms" << std::endl;
  // global_result.ego_lane_error = init_d[0];
  if (init_d[0] > 10.0)
  {
    std::cout << "PLANNER_START_TOO_FAR" << std::endl;
    global_result.planner_status = PLANNER_START_TOO_FAR;
  }
  // 起点落在参考线起点后方超过 2m（车未进线）：同样视为起点过远。
  // Gate 的 start_pose_ok 据此保持 102 等车摆正；该状态不跨周期延续，
  // s >= -2 后本周期不再产生，自动恢复跟踪。
  if (init_s[0] < -2.0)
  {
    std::cout << "PLANNER_START_TOO_FAR (behind start): init_s=" << init_s[0] << std::endl;
    global_result.planner_status = PLANNER_START_TOO_FAR;
  }

  // if (Config_.FLAGS_plan_mode == false)
  // // if (true)

  // {
  //   Config_.FLAGS_trajectory_time_length = 8.0;
  //   if ( Config_.FLAGS_enable_detour == true )
  //   {
  //   Config_.FLAGS_trajectory_time_length = 6.0;
  //   }
  //   if ((std::abs(normalizeYawToRadian(normalizeYawToRadian(matched_point.heading()) - normalizeYawToRadian(planning_init_point.theta_init))) > 0.15 
  //         && std::abs(normalizeYawToRadian(normalizeYawToRadian(matched_point.heading()) - normalizeYawToRadian(planning_init_point.theta_init))) < 0.5 && global_result.planner_status != PLANNER_START_TOO_FAR && init_s[1] <= 1.5))
  //   {
  //     // planning_target.set_cruise_speed(2.77);
  //     global_result.planner_status = PLANNER_START_YAW_TOO_FAR;
  //     if (Config_.FLAGS_enable_detour == false)
  //     {
  //       // Config_.FLAGS_weight_lateral_offset = 4000.0;
  //       Config_.FLAGS_lateral_third_order_derivative_max = 0.3;
  //     }
  //     else
  //     {
  //       Config_.FLAGS_lateral_third_order_derivative_max = 0.3;
  //     }
  //   }
  //   else
  //   {
  //     if (Config_.FLAGS_enable_detour == false)
  //     {
  //       Config_.FLAGS_lateral_third_order_derivative_max = 0.3;
  //     }
  //     else
  //     {
  //       Config_.FLAGS_lateral_third_order_derivative_max = 0.3;
  //     }
  //   }
  // }
  //   else
  //   {
  //     // std::cout << "shange" << std::endl;
  //     //Config_.FLAGS_trajectory_time_length = 5.0;
  // // if ( init_s[1] < 1.0)
  // // {
  // //   Config_.FLAGS_lateral_third_order_derivative_max = 0.4;

  // // }
  // // else
  // // {
  // //   Config_.FLAGS_lateral_third_order_derivative_max = 0.1;

  // // }
  //   Config_.FLAGS_lateral_third_order_derivative_max = 0.5;

  //             Config_.FLAGS_weight_lateral_offset = 20000.0;
  //             Config_.FLAGS_weight_lateral_second_order_derivative = 50.0;
  //             Config_.FLAGS_weight_lateral_second_order_derivative = 10.0;

  //   }

  // auto ptr_path_time_graph = std::make_shared<PathTimeGraph>(obstacles, reference_points, init_s[0] + Config_.obstacle_ignore_distance,
  //                                                            init_s[0] + 100.0, // 前瞻多少m lon_decision_horizon
  //                                                            0.0, Config_.FLAGS_trajectory_time_length, init_d);

  // if (ptr_path_time_graph->is_meeting())
  // {
  //   std::cout << "meet------" << std::endl;
  //   Config_.FLAGS_default_reference_line_offset = -0.5;
  //   if (init_d[0] < 0.1 && init_d[0] > -0.7) //
  //   {
  //     Config_.FLAGS_weight_lateral_offset = 0.5;
  //   }
  //   else if (init_d[0] >= 0.1)
  //   {
  //     Config_.FLAGS_weight_lateral_offset = 4000.0;
  //   }
  //   else if (init_d[0] <= -0.7)
  //   {
  //     Config_.FLAGS_weight_lateral_offset = 10.0;
  //   }
  // }
  // else
  // {
  //   // std::cout << "no meet------" << std::endl;

  //   Config_.FLAGS_default_reference_line_offset = 0.0;
  //   Config_.FLAGS_weight_lateral_offset = 4000.0;
  // }

  auto ptr_reference_line = std::make_shared<std::vector<PathPoint>>(ComputeMethod::ToDiscretizedReferenceLine(reference_points));
  //
  double s_min = init_s[0]; // 自主车的初始纵向距离
  // double s_max = s_min + 100.0;
  double s_max;

  if (Config_.FLAGS_plan_mode == true)
  {
    if ( Config_.FLAGS_cur_gear == true)
    {
    s_max = std::min(s_min + 100.0, (accumulated_s.back() + Config_.obstacle_ignore_distance + 1.5 * Config_.FLAGS_vehicle_length));
    }
    else
    {
    s_max = std::min(s_min + 100.0, (accumulated_s.back() + Config_.obstacle_ignore_distance + Config_.obstacle_collision_distance));
    }  
    //s_max = std::min(s_min + 100.0, (accumulated_s.back() + Config_.obstacle_ignore_distance + 2.0));
    // s_max = s_min + 100.0;

  }
  else
  {
    s_max = s_min + 100.0;
  }

  // auto stop_s = ptr_path_time_graph->Update_obs_stop_s(s_min, s_max);
  // stop_s 已在 PathTimeGraph::Update_obs_stop_s 内经 StabilizeStopS 滤波
  auto stop_s = ptr_path_time_graph->get_obs_stop_s();

// std::cout << "-------------------stop_s:" <<  stop_s  << "--------------------------s_max:"  << s_max  << std::endl;

  // const double enter_extra = Config_.FLAGS_obstacle_stop_obs_mode_enter_extra;
  // const double exit_extra = Config_.FLAGS_obstacle_stop_obs_mode_exit_extra;
  // // 停点有效性下界：停点必须位于规划起点前方（允许 behind_tolerance 的数值容差）。
  // // 停点落到车后说明目标已通过或判定退化 —— 此时既不进入停障模式，也不再用 s_min-0.2
  // // 硬造一个“假停点”：假停点会给出负的 stop_dis，并把 TrajectoryEvaluator 的纵向采样
  // // 全部过滤掉（空轨迹 → 102），这正是倒车时“被前向障碍影响而停住”的成因之一。
  // const double behind_tolerance = std::max(0.0, Config_.FLAGS_obstacle_stop_behind_tolerance);
  // const bool stop_ahead_of_start = stop_s >= s_min - behind_tolerance;
  // const bool can_enter_stop =
  //     (stop_s <= s_max + enter_extra) && stop_ahead_of_start ;
  // // const bool must_exit_stop =
  // //     (stop_s > s_max + exit_extra) || !stop_ahead_of_start ||
  // //     (Config_.FLAGS_enable_detour == true);

  // const bool must_exit_stop =
  //     ((stop_s > s_max + exit_extra) || !stop_ahead_of_start );

  // // 无效哨兵（1e5 量级）必然满足 stop_s >= s_min，因此本日志只在“真停点落到车后”时触发。
  // if (!stop_ahead_of_start)
  // {
  //   std::cout << "[obstacle_stop.skip] stop behind planning start: stop_s=" << stop_s
  //             << " s_min=" << s_min << " stop_dis=" << (stop_s - s_min)
  //             << " tolerance=" << behind_tolerance << std::endl;
  // }

  // if (can_enter_stop)
  // {
  //   // 下界夹在 s_min：停点不允许落到规划起点之后，保证 stop_dis >= 0
  //   stop_s = std::min(accumulated_s.back(), std::max(stop_s, s_min));
  //   // if ( stop_s - s_min < 0.9  )
  //   // {
    
  //   //   stop_s = s_min - 0.5;
  //   // }
  //   planning_target.set_stop_point(true, stop_s);
  //   // if (Config_.FLAGS_enable_detour == false)
  //   // {
  //   // stop_mode = std::abs();
  //   // }
  //   // else
  //   // {
  //   // stop_mode = 3;
  //   // }
  //   stop_mode = stop_s;
  //   global_result.stop_dis = stop_s - s_min;
  //   obs_mode = true;
  //   // Config_.FLAGS_lattice_stop_buffer = 0.45;
  //    std::cout << "obstacle stop stop --------------------------------------------------- :" << std::endl;
  // }
  // else if (obs_mode && !must_exit_stop)
  // {
  //   // 退出回差带内：尚未远到 exit_extra，继续沿用上一停点
  //   planning_target.set_stop_point(true, stop_mode);
  //   global_result.stop_dis = stop_mode - s_min;
  //   std::cout << "obstacle stop hold (exit hyst) stop_mode:" << stop_mode << std::endl;
  // }
  // else
  // {
  //   // 正式退出障碍停车（或绕障使能）：清空停障相关状态
  //   Config_.FLAGS_lattice_stop_buffer = 0.1;

  //   obs_mode = false;
  //   global_result.stop_dis = 7000.0;
  //   global_result.peception_obstacles_min_s = 7000.0; // 距离车最近障碍物的sl值（相对车）
  //   global_result.peception_obstacles_min_l = 7000.0; // 所有障碍物sl信息
  //   global_result.mqtt_obstacles_min_s = 7000.0;      // 距离车最近障碍物的sl值（相对车）
  //   global_result.mqtt_obstacles_min_l = 7000.0;      // 所有障碍物sl信息

  //   stop_mode = accumulated_s.back();
  //   // stop_mode = planning_target.stop_point();

  //   if (Config_.FLAGS_default_reference_line_offset != 0.0 && std::abs (planning_target.cruise_speed()) >= 1.0)
  //   {
  //     // planning_target.set_cruise_speed(std::max(2.8, std::min(planning_target.cruise_speed() - 1.0, init_s[1] - 1.0)));
  //     std::cout << "set_cruise_speed:" << planning_target.cruise_speed() << std::endl;
  //   }
  //   // planning_target.set_stop_point(true, accumulated_s.back());
  // }

  // 终点外障碍的停点已到/越过终点（stop_s 为后轮中心停点，与终点停车等价）：
  // 不进入障碍停车模式，避免泊车 obs 分支把轨迹截到 1 点退化为近停死循环
  // （s_static 终点外场景），由正常终点停车逻辑处理（goal_dis 达阈值后走
  // GoalReached 完成判定）。落在终点前的停点仍按障碍停车处理（保留 gap 间距）。
  const bool stop_near_goal = stop_s >= accumulated_s.back();
  if (stop_s <= s_max + 2.5 && !stop_near_goal)
  {
    // 下界放宽到 s_min-5m：跟车时停点可真实落到车后方（相对负值），
    // 供贴停点放宽判定（stop_cur_thr 负阈值）使用；原 0.2m 钳位会把
    // 负距离抹平，放松逻辑永远够不到。
    stop_s = std::min ( accumulated_s.back() , std::max(stop_s, s_min - 10.0) ) ;
    // if ( stop_s - s_min < 0.9  )
    // {
    //   stop_s = s_min - 0.5;
    // }
    planning_target.set_stop_point(true, stop_s);
    // if (Config_.FLAGS_enable_detour == false)
    // {
    // stop_mode = std::abs();
    // }
    // else
    // {
    // stop_mode = 3;
    // }
    stop_mode = stop_s;
    global_result.stop_dis = stop_s - s_min;
    obs_mode = true;
    // Config_.FLAGS_lattice_stop_buffer = 0.45;
     std::cout << "obstacle stop stop --------------------------------------------------- :" << std::endl;
  }
  else
  {
    Config_.FLAGS_lattice_stop_buffer = 0.1;
    obs_mode = false;
    global_result.stop_dis = 7000.0;
    global_result.peception_obstacles_min_s = 7000.0; // 距离车最近障碍物的sl值（相对车）
    global_result.peception_obstacles_min_l = 7000.0; // 所有障碍物sl信息
    global_result.mqtt_obstacles_min_s = 7000.0;      // 距离车最近障碍物的sl值（相对车）
    global_result.mqtt_obstacles_min_l = 7000.0;      // 所有障碍物sl信息
    stop_mode = accumulated_s.back();
    // stop_mode = planning_target.stop_point();

    if (Config_.FLAGS_default_reference_line_offset != 0.0 && std::abs (planning_target.cruise_speed()) >= 1.0)
    {
      // planning_target.set_cruise_speed(std::max(2.8, std::min(planning_target.cruise_speed() - 1.0, init_s[1] - 1.0)));
      std::cout << "obs_mode = false ---set_cruise_speed:" << planning_target.cruise_speed() << std::endl;
    }
    // planning_target.set_stop_point(true, accumulated_s.back());
      std::cout << "------------obs_mode = false -------------------------------------------------" << std::endl;
  }
  init_s0 = stop_mode - s_min;

  std::cout << "s0:" << init_s[0] << "s_stop:" << stop_mode << std::endl;

  // 开关：泊车发布模式（FLAGS_plan_mode=true）下，发布源是
  // FillParkingModeTrajectory，不使用 Lattice 的采样/评价结果 best_path；
  // 上面的停障前置计算（stop_mode/obs_mode/init_s0/global stop 信息）已经完成，
  // 这里只跳过后面的 PredictionQuerier / 轨迹束生成 / 评价 / 组合 / 约束检查，
  // 代码保留，后续需要时仍可完整执行（不是删除）。
  // 注意：绕障会把 FLAGS_plan_mode 强制置 false（ApplyDetourDecision），
  // 因此绕障场景不会走这个提前返回；需要 Lattice 轨迹的场景（加入线等）
  // 可把 FLAGS_parking_use_lattice 置 1，强制保留采样/评价。
  if (Config_.FLAGS_plan_mode && Config_.FLAGS_parking_use_lattice == 0)
  {
    // std::cout << "[lattice.skip] parking mode: skip sampling/evaluation"
    //           << " stop_mode=" << stop_mode
    //           << " obs_mode=" << obs_mode << std::endl;
    return Optim_trajectory;
  }

  auto ptr_prediction_querier = std::make_shared<PredictionQuerier>(obstacles, ptr_reference_line);
  //
  // visualization_obstacle_trajectory(ptr_path_time_graph, obstacles);

  // 3.
  Trajectory1dGenerator trajectory1d_generator(init_s, init_d, ptr_path_time_graph, ptr_prediction_querier);

  std::vector<std::shared_ptr<Curve1d>> lon_trajectory1d_bundle;
  std::vector<std::shared_ptr<Curve1d>> lat_trajectory1d_bundle;

  // double speed_limit =
  // ptr_reference_line->reference_line().GetSpeedLimitFromS(init_s[0]);
  // planning_target.set_cruise_speed(speed_limit);
  // std::cout << "config:" <<  Config_.FLAGS_weight_lateral_second_order_derivative << std::endl;

  trajectory1d_generator.GenerateTrajectoryBundles(planning_target, &lon_trajectory1d_bundle, &lat_trajectory1d_bundle);

  //  std::cout << "lon_trajectory1d_bundle:" << lon_trajectory1d_bundle.size() << "\n";
  // std::cout << "lon_trajectory1d_bundle:" << lon_trajectory1d_bundle.size()
  //           << " lat_trajectory1d_bundle:" << lat_trajectory1d_bundle.size() << "\n";

  // 空束先打求解类故障，供上层 path_n=0 时收敛；不覆盖起点过远/航向/绕障不足等更明确码。
  const auto can_tag_solver_fault = [](int st) {
    return st != PLANNER_START_TOO_FAR && st != PLANNER_START_YAW_TOO_FAR &&
           st != PLANNER_DETOUR_NOT_ENOUGH && st != PLANNER_OBSTACLE_STOP_NEED_DETOUR &&
           st != PLANNER_MQTT_OBSTACLE_STOP;
  };
  if (lat_trajectory1d_bundle.empty() && can_tag_solver_fault(global_result.planner_status))
  {
    global_result.planner_status = PLANNER_LATERAL_NO_SOLUTION;
  }
  else if (lon_trajectory1d_bundle.empty() && can_tag_solver_fault(global_result.planner_status))
  {
    // global_result.planner_status = PLANNER_LONGITUDINAL_NO_SOLUTION;
  }

  // std::cout << "bbbbbbbbbbbbbbbbbbbbbbbbb" << std::endl;

  TrajectoryEvaluator trajectory_evaluator(planning_target, lon_trajectory1d_bundle, lat_trajectory1d_bundle,
                                           init_s, ptr_path_time_graph, reference_points);

  while (trajectory_evaluator.has_more_trajectory_pairs())
  {
    //  std::cout << "-------------------------------ddddddddddddddddddddddddddddddddd" << std::endl;
    double trajectory_pair_cost = trajectory_evaluator.top_trajectory_pair_cost();
    auto trajectory_pair = trajectory_evaluator.next_top_trajectory_pair();
    // combine two 1d trajectories to one 2d trajectory
    auto combined_trajectory = trajectorycombiner.Combine(accumulated_s, *trajectory_pair.first, *trajectory_pair.second,
                                                          reference_points, init_relative_time);

    if (!IsNumericTrajectoryValid(combined_trajectory))
    {
      rejected_invalid_numeric_trajectory = true;
      continue;
    }

    // 采样时候才调用，二次规划不用 如果选择采样，记得把ValidTrajectory中检测曲率等有效性取消注释
    // lateral_optimization = !Config_.FLAGS_plan_mode;
    // if (Config_.FLAGS_plan_mode == true || !lateral_optimization)

    if (!lateral_optimization)
    {
      // std::cout << " check longitudinal and lateral acceleration" << std::endl;
      //  check longitudinal and lateral acceleration
      //  considering trajectory curvatures
      auto result = constraintchecker_.ValidTrajectory(combined_trajectory);

      if (result != ConstraintChecker::Result::VALID)
      {
        switch (result)
        {
        case ConstraintChecker::Result::LON_VELOCITY_OUT_OF_BOUND:
        std::cout << "LON_VELOCITY_OUT_OF_BOUND------" <<std::endl;
          break;
        case ConstraintChecker::Result::LON_ACCELERATION_OUT_OF_BOUND:
        std::cout << "LON_ACCELERATION_OUT_OF_BOUND------" <<std::endl;
          break;
        case ConstraintChecker::Result::LON_JERK_OUT_OF_BOUND:
        std::cout << "LON_JERK_OUT_OF_BOUND------" <<std::endl;
          break;
        case ConstraintChecker::Result::CURVATURE_OUT_OF_BOUND:
        std::cout << "CURVATURE_OUT_OF_BOUND------" <<std::endl;
          break;
        case ConstraintChecker::Result::LAT_ACCELERATION_OUT_OF_BOUND:
        std::cout << "LAT_ACCELERATION_OUT_OF_BOUND------" <<std::endl;
          break;
        case ConstraintChecker::Result::LAT_JERK_OUT_OF_BOUND:
        std::cout << "LAT_JERK_OUT_OF_BOUND------" <<std::endl;
          break;
        case ConstraintChecker::Result::VALID:
        default:
          // Intentional empty
          break;
        }
        continue;
      }
      // Get instance of collision checker and constraint checker

      // CollisionChecker collision_checker(obstacles, init_s[0], init_d[0], reference_points, ptr_path_time_graph);
      // //
      // if (collision_checker.InCollision(combined_trajectory))
      // {
      //   continue;
      // }
    }
    // else
    // {
    //       auto result = constraintchecker_.ValidTrajectory(combined_trajectory);
    //   if (result != ConstraintChecker::Result::VALID)
    //   {
    //     switch (result)
    //     {
    //     case ConstraintChecker::Result::LON_VELOCITY_OUT_OF_BOUND:
    //       break;
    //     case ConstraintChecker::Result::VALID:
    //     default:
    //       // Intentional empty
    //       break;
    //     }
    //     continue;
    //   }
    //   else
    //   {
      // std::cout << "valid------" <<std::endl;
    //   }
    // }
    Optim_trajectory = std::move(combined_trajectory);
    break;
  }

  if (Optim_trajectory.empty() && rejected_invalid_numeric_trajectory)
  {
    MarkLateralTrajectoryInvalid();
  }

  return Optim_trajectory;
}

//
void LatticePlanner::visualization_obstacle_trajectory(const std::shared_ptr<PathTimeGraph> &ptr_path_time_graph,
                                                       const std::vector<const Obstacle *> &Obstacles)
{
  geometry_msgs::PoseArray obstacle_trajectories_;
  obstacle_trajectories_.header.frame_id = Frame_id;
  obstacle_trajectories_.header.stamp = ros::Time::now();

  for (auto &obstacle : Obstacles)
  {
    if (!ptr_path_time_graph->IsObstacleInGraph(obstacle->obstacle_id))
    {
      continue;
    }
    std::vector<PlanningTrajectoryPoint> trajectory_points_ = obstacle->Trajectory().trajectory_point();
    // std::cout << trajectory_points_.size() << "\n";
    if (trajectory_points_.size() > 0)
    {
      for (size_t i = 0; i < trajectory_points_.size(); i++)
      {
        geometry_msgs::Pose obstacle_trajectory;
        Show_ob_prediction(obstacle_trajectory, trajectory_points_[i]);
        obstacle_trajectories_.poses.push_back(obstacle_trajectory);
      }
    }
  }
  Obstacle_Prediction_.publish(obstacle_trajectories_);
}

void LatticePlanner::Show_ob_prediction(geometry_msgs::Pose &obstacle_trajectory_, const PlanningTrajectoryPoint trajectory_point_)
{
  obstacle_trajectory_.orientation = tf::createQuaternionMsgFromYaw(trajectory_point_.theta);
  obstacle_trajectory_.position.x = trajectory_point_.x;
  obstacle_trajectory_.position.y = trajectory_point_.y;
  obstacle_trajectory_.position.z = 0;
}

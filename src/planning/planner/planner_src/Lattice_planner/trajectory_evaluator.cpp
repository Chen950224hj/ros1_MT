
#include "trajectory_evaluator.h"
extern PlannerResult global_result;

TrajectoryEvaluator::TrajectoryEvaluator(
    const PlanningTarget &planning_target,
    const std::vector<PtrTrajectory1d> &lon_trajectories,
    const std::vector<PtrTrajectory1d> &lat_trajectories,
    const std::array<double, 3> &init_s,
    const std::shared_ptr<PathTimeGraph> &ptr_path_time_graph,
    const std::vector<ReferencePoint> &reference_points)
    : path_time_graph_(ptr_path_time_graph), reference_points_(reference_points), init_s_(init_s)
{
  const double start_time = 0.0;
  const double end_time = Config_.FLAGS_trajectory_time_length;
  path_time_intervals_ = path_time_graph_->GetPathBlockingIntervals(start_time, end_time, Config_.FLAGS_trajectory_time_resolution);

  reference_s_dot_ = ComputeLongitudinalGuideVelocity(planning_target);

  if (!lon_trajectories.empty() && !lat_trajectories.empty())
  {
    double stop_point = std::numeric_limits<double>::max();
    if (planning_target.has_stop_point() )  //    if (planning_target.has_stop_point() && init_s_[1] > 1.0)
    {
      stop_point = planning_target.stop_point();
    }

  bool valid;
  valid = false;
    for (const auto &lon_trajectory : lon_trajectories)
    {
// std::cout << "ddddfdfsfaga"<< std::endl;

      // 
      double lon_end_s = lon_trajectory->Evaluate(0, end_time);
  //  std::cout << "init_s:" << init_s[0]  << ",stop_point:" << stop_point <<",lon_end_s:" << lon_end_s  << std::endl;
   // if (init_s[0] < stop_point && lon_end_s + Config_.FLAGS_lattice_stop_buffer > stop_point)
  //  if ( lon_end_s > stop_point - 3.0 && lon_end_s + Config_.FLAGS_lattice_stop_buffer < stop_point)
  //  {
  //   continue;
   
  //  }

  // if ( Config_.FLAGS_cur_gear == true )
  // {
    
  // }
  //  if ( std::abs(lon_end_s - init_s_[0]) <0.3 && lon_end_s + Config_.FLAGS_lattice_stop_buffer < stop_point )
  //  {
  //   continue;
   
  //  }

    if ( lon_end_s + Config_.FLAGS_lattice_stop_buffer > stop_point  )

          //  if (init_s[0] < stop_point && lon_end_s  > stop_point +1.0)

      {
        //std::cout << "ooooooooo-------------ooooooooooo"<< std::endl;

        continue;
      }
        // std::cout << "ddddfdfsfaga1111111"<< std::endl;

      if (!IsValidLongitudinalTrajectory(*lon_trajectory))
      {
                 //std::cout << "2222222222222222222222"<< std::endl;

        continue;
      }
      valid = true;

              //  std::cout << "33333333333333333333333333"<< std::endl;

      for (const auto &lat_trajectory : lat_trajectories)
      {
        // 
        double cost = Evaluate(planning_target, lon_trajectory, lat_trajectory);

        cost_queue_.emplace(Trajectory1dPair(lon_trajectory, lat_trajectory), cost);
      }
    }
    if (valid == false &&
        (global_result.planner_status != PLANNER_START_TOO_FAR &&
         global_result.planner_status != PLANNER_START_YAW_TOO_FAR &&
         global_result.planner_status != PLANNER_OBSTACLE_STOP_NEED_DETOUR &&
         global_result.planner_status != PLANNER_DETOUR_NOT_ENOUGH &&
         global_result.planner_status != PLANNER_LATERAL_NO_SOLUTION &&
         global_result.planner_status != PLANNER_MQTT_OBSTACLE_STOP))
    {
      // global_result.planner_status = PLANNER_LONGITUDINAL_NO_SOLUTION;
      // std::cout << "PLANNER_LONGITUDINAL_NO_SOLUTION" << std::endl;
    }



    // std::cout << "size:" << lat_trajectories.size() << std::endl;
    // 调试，打印队列
    // std::cout << "size:" << cost_queue_.size() << std::endl;
    // while (!cost_queue_.empty())
    // {
    //     auto top = cost_queue_.top();
    //     std::cout << "cost:" << top.second << std::endl;
    //     cost_queue_.pop();
    // }
  }
}

// top.first：fist::
// top.second:cost
std::pair<PtrTrajectory1d, PtrTrajectory1d> TrajectoryEvaluator::next_top_trajectory_pair()
{
  if (!cost_queue_.empty())
  {
    auto top = cost_queue_.top();
    cost_queue_.pop();
    return top.first;
  }
  return {};
}
// 
bool TrajectoryEvaluator::has_more_trajectory_pairs() const
{
  return !cost_queue_.empty();
}
// 
size_t TrajectoryEvaluator::num_of_trajectory_pairs() const
{
  return cost_queue_.size();
}
// 
double TrajectoryEvaluator::top_trajectory_pair_cost() const
{
  return cost_queue_.top().second;
}

// 
double TrajectoryEvaluator::Evaluate(const PlanningTarget &planning_target,
                                     const PtrTrajectory1d &lon_trajectory,
                                     const PtrTrajectory1d &lat_trajectory) const
{
  // Costs:
  // 1. Cost of missing the objective, e.g., cruise, stop, etc.
  // 2. Cost of longitudinal jerk
  // 3. Cost of longitudinal collision
  // Longitudinal costs
  double lon_objective_cost = LonObjectiveCost(lon_trajectory, reference_s_dot_);
  double lon_jerk_cost = LonComfortCost(lon_trajectory);
  // 速度低。先不开
   double lon_collision_cost = LonCollisionCost(lon_trajectory); //
  //double lon_collision_cost = 0;

  double centripetal_acc_cost = CentripetalAccelerationCost(lon_trajectory);

  // decides the longitudinal evaluation horizon for lateral trajectories.
  double evaluation_horizon = std::min(Config_.FLAGS_speed_lon_decision_horizon, lon_trajectory->Evaluate(0, lon_trajectory->ParamLength()));
  std::vector<double> s_values;
  for (double s = 0.0; s < evaluation_horizon; s += Config_.FLAGS_trajectory_space_resolution)
  {
    s_values.emplace_back(s);
  }

  // Costs:
  // 1. Cost of lateral offsets
  // 2. Cost of lateral comfort
  // Lateral costs
  double lat_offset_cost = LatOffsetCost(lat_trajectory, s_values);

  double lat_comfort_cost = LatComfortCost(lon_trajectory, lat_trajectory);

  // std::cout << "lon_objective_cost:" << lon_objective_cost << std::endl;
  // std::cout << "lon_jerk_cost:" << lon_jerk_cost << std::endl;
  // std::cout << "lat_offset_cost:" << lat_offset_cost << std::endl;
  // std::cout << "lat_comfort_cost:" << lat_comfort_cost << std::endl;

  return lon_objective_cost * Config_.FLAGS_weight_lon_objective +
         lon_jerk_cost * Config_.FLAGS_weight_lon_jerk +
         lon_collision_cost * Config_.FLAGS_weight_lon_collision +
         centripetal_acc_cost * Config_.FLAGS_weight_centripetal_acceleration +
         lat_offset_cost * Config_.FLAGS_weight_lat_offset +
         lat_comfort_cost * Config_.FLAGS_weight_lat_comfort;
}

// 1.LonObjectiveCost
double TrajectoryEvaluator::LonObjectiveCost(const std::shared_ptr<Curve1d> &lon_trajectory,
                                             const std::vector<double> ref_s_dots) const
{
  // 
  double t_max = lon_trajectory->ParamLength();
  //  s 
  double dist_s =
      lon_trajectory->Evaluate(0, t_max) - lon_trajectory->Evaluate(0, 0.0);

  double speed_cost_sqr_sum = 0.0;
  double speed_cost_weight_sum = 0.0;
  for (size_t i = 0; i < ref_s_dots.size(); ++i)
  {
    // 
    double t = static_cast<double>(i) * Config_.FLAGS_trajectory_time_resolution;
    // V_ref_t - V_evaluate_t
    double cost = ref_s_dots[i] - lon_trajectory->Evaluate(1, t);
    // sum_0_to_length(t^2*|V_ref_t - V_evaluate_t|)
    speed_cost_sqr_sum += t * t * std::fabs(cost);
    // sum_0_to_length(t^2)
    speed_cost_weight_sum += t * t;
  }
  // Cost_speed
  double speed_cost =
      speed_cost_sqr_sum / (speed_cost_weight_sum + Config_.FLAGS_numerical_epsilon);
  // Cost_dist
  double dist_travelled_cost = 1.0 / (1.0 + dist_s);
  // Cost_Object
  return (speed_cost * Config_.FLAGS_weight_target_speed +                          // 1.0
          dist_travelled_cost * Config_.FLAGS_weight_dist_travelled) /              // 10.0
         (Config_.FLAGS_weight_target_speed + Config_.FLAGS_weight_dist_travelled); // 1.0 + 10.0
}

// 2.LonComfortCost
double TrajectoryEvaluator::LonComfortCost(
    const PtrTrajectory1d &lon_trajectory) const
{
  double cost_sqr_sum = 0.0;
  double cost_abs_sum = 0.0;
  for (double t = 0.0; t < Config_.FLAGS_trajectory_time_length;
       t += Config_.FLAGS_trajectory_time_resolution)
  {
    // 每个时刻的jerk
    double jerk = lon_trajectory->Evaluate(3, t);
    // jerk_t/2
    double cost = jerk / Config_.FLAGS_longitudinal_jerk_upper_bound; // 2.0
    // sum_0_to_length(jerk_t/2)^2
    cost_sqr_sum += cost * cost;
    // sum_0_to_length(|jerk_t/2|)
    cost_abs_sum += std::fabs(cost);
  }
  // Cost_jerk
  return cost_sqr_sum / (cost_abs_sum + Config_.FLAGS_numerical_epsilon);
}

// 3.LonCollisionCost
// TODO(all): consider putting pointer of reference_line_info and frame
// while constructing trajectory evaluator
double TrajectoryEvaluator::LonCollisionCost(
    const PtrTrajectory1d &lon_trajectory) const
{
  double cost_sqr_sum = 0.0;
  double cost_abs_sum = 0.0;
  for (size_t i = 0; i < path_time_intervals_.size(); ++i)
  {
    //  
    const auto &pt_interval = path_time_intervals_[i];
    // 
    if (pt_interval.empty())
    {
      continue;
    }
    double t = static_cast<double>(i) * Config_.FLAGS_trajectory_time_resolution;
    // 
    double traj_s = lon_trajectory->Evaluate(0, t);
    double sigma = Config_.FLAGS_lon_collision_cost_std; // 0.5
    // 
    for (const auto &m : pt_interval)
    {
      double dist = 0.0;
      //    
      if (traj_s < m.first - Config_.FLAGS_lon_collision_yield_buffer)
      { // 1.0
        //   
       // dist = 0.0;
        dist = m.first - Config_.FLAGS_lon_collision_yield_buffer - traj_s;
        //    
      }
      else if (traj_s > m.second + Config_.FLAGS_lon_collision_overtake_buffer)
      { // 5.0
        //   
      //  dist = 1.0;
        dist = traj_s - m.second - Config_.FLAGS_lon_collision_overtake_buffer;
      }
      // cost = e^(-d^2/2*sigma^2)
      double cost = std::exp(-dist * dist / (2.0 * sigma * sigma));

      // sum_0_to_length(cost^2)
      cost_sqr_sum += cost * cost;
      // sum_0_to_length(cost)
      cost_abs_sum += cost;
    }
  }
  // Cost_collision
  return cost_sqr_sum / (cost_abs_sum + Config_.FLAGS_numerical_epsilon);
}

// 4.CentripetalAccelerationCost:
double TrajectoryEvaluator::CentripetalAccelerationCost(
    const PtrTrajectory1d &lon_trajectory) const
{
  // Assumes the vehicle is not obviously deviate from the reference line.
  double centripetal_acc_sum = 0.0;
  double centripetal_acc_sqr_sum = 0.0;
  for (double t = 0.0; t < Config_.FLAGS_trajectory_time_length;
       t += Config_.FLAGS_trajectory_time_resolution)
  {
    double s = lon_trajectory->Evaluate(0, t);
    double v = lon_trajectory->Evaluate(1, t);
    ReferencePoint ref_point = PathMatcher::MatchToPath(s, reference_points_); // 

    //
    double centripetal_acc;
    if (std::abs(ref_point.kappa()) >= 0.01 && v > 1.3 )
    {
   centripetal_acc = v * v * ref_point.kappa() * std::max((v/1.6)*2.3 ,1.0 );
    //centripetal_acc = v * v * ref_point.kappa() ;
    }
    else if  ( v > 1.3 )
    {
    centripetal_acc = v * v * ref_point.kappa() * std::max((v/2.3)*1.8 ,1.0 );
   //centripetal_acc = v * v * ref_point.kappa() ;
    }
    else
    {
   centripetal_acc = v * v * ref_point.kappa() ;
     
    }  
     //centripetal_acc = v * v * ref_point.kappa() * std::max((v/1.7)*2.2 ,1.0 );

    // sum_0_to_length(|a_centr_t|)
    centripetal_acc_sum += std::fabs(centripetal_acc);
    // sum_0_to_length(a_centr_t^2)
    centripetal_acc_sqr_sum += centripetal_acc * centripetal_acc;
  }

  // Cost_CentriAcc
  return centripetal_acc_sqr_sum / (centripetal_acc_sum + Config_.FLAGS_numerical_epsilon);
}

// 1.LatOffsetCost
double TrajectoryEvaluator::LatOffsetCost(
    const PtrTrajectory1d &lat_trajectory,
    const std::vector<double> &s_values) const
{
  // 当前位置(s = 0)对应的 l 值
  double lat_offset_start = lat_trajectory->Evaluate(0, 0.0);
  double cost_sqr_sum = 0.0;
  double cost_abs_sum = 0.0;
  for (const auto &s : s_values)
  {
    // 估计当前 s 对应的 l 值
    double lat_offset = lat_trajectory->Evaluate(0, s);
    // l_s/3
    double cost = lat_offset / Config_.FLAGS_lat_offset_bound; // 3.0
    //  
    if (lat_offset * lat_offset_start < 0.0)
    {
      // sum_s_to_s_values((l_s/3)^2*w_s)
      cost_sqr_sum += cost * cost * Config_.FLAGS_weight_opposite_side_offset; // 10.0
      // sum_s_to_s_values(|l_s/3|*w_s)
      cost_abs_sum += std::fabs(cost) * Config_.FLAGS_weight_opposite_side_offset; // 10.0
    }
    else
    {
      // sum_s_to_s_values((l_s/3)^2*w_s)
      cost_sqr_sum += cost * cost * Config_.FLAGS_weight_same_side_offset; // 1.0
      // sum_s_to_s_values(|l_s/3|*w_s)
      cost_abs_sum += std::fabs(cost) * Config_.FLAGS_weight_same_side_offset; // 1,0
    }
  }
  // Cost_LatOffsetCost
  return cost_sqr_sum / (cost_abs_sum + Config_.FLAGS_numerical_epsilon);
}

// 2.LatComfortCost
double TrajectoryEvaluator::LatComfortCost(const std::shared_ptr<Curve1d> &lon_trajectory,
                                           const std::shared_ptr<Curve1d> &lat_trajectory) const
{
  double max_cost = 0.0;
  for (double t = 0.0; t < Config_.FLAGS_trajectory_time_length; // 8.0
       t += Config_.FLAGS_trajectory_time_resolution)
  { // 0.1
    // 估计当前时间点对应的 s
    double s = lon_trajectory->Evaluate(0, t);
    // 估计当前时间点对应的 纵向v
    double s_dot = lon_trajectory->Evaluate(1, t);
    // 估计当前时间点对应的 纵向a
    double s_dotdot = lon_trajectory->Evaluate(2, t);

    // 
    double relative_s = s - init_s_[0];
    // 
    //
    // 
    double l_prime = lat_trajectory->Evaluate(1, relative_s);
    double l_primeprime = lat_trajectory->Evaluate(2, relative_s);
    double cost = l_primeprime * s_dot * s_dot + l_prime * s_dotdot;
    max_cost = std::max(max_cost, std::fabs(cost));
  }
  return max_cost;
}

bool TrajectoryEvaluator::fuzzy_within(const double v, const double lower, const double upper) const
{
  const double e = 1.0e-4;
  return v > lower - e && v < upper + e;
}

bool TrajectoryEvaluator::IsValidLongitudinalTrajectory(const Curve1d &lon_trajectory) const
{
  double t = 0.0;
  while (t < lon_trajectory.ParamLength())
  {
            //        std::cout << "t:"  << t << std::endl;

    double v = lon_trajectory.Evaluate(1, t); // evaluate_v
            //    std::cout << "vv_within:"  << v << std::endl;

    if (!fuzzy_within(v, Config_.FLAGS_speed_lower_bound, Config_.FLAGS_speed_upper_bound))
    {
          //  std::cout << "vv_without" << std::endl;

      return false;
    }
    double a = lon_trajectory.Evaluate(2, t); // evaluate_a
   //       std::cout << "aa_within:"  << a<< std::endl;

    if (!fuzzy_within(a, Config_.FLAGS_longitudinal_acceleration_lower_bound, Config_.FLAGS_longitudinal_acceleration_upper_bound))
    {
      return false;
  //    std::cout << "aa_without:"  << a<< std::endl;
    }
    double j = lon_trajectory.Evaluate(3, t); // evaluate_j
            //    std::cout << "jerk_within:" << j << std::endl;

    if (!fuzzy_within(j, Config_.FLAGS_longitudinal_jerk_lower_bound, Config_.FLAGS_longitudinal_jerk_upper_bound))
    {
           // std::cout << "jerk_without:" << j << std::endl;

      return false;
    }
    t += Config_.FLAGS_trajectory_time_resolution;
  }
  return true;
}

std::vector<double> TrajectoryEvaluator::ComputeLongitudinalGuideVelocity(const PlanningTarget &planning_target) const
{
  std::vector<double> reference_s_dot;
  double cruise_v = planning_target.cruise_speed();
//  if (!planning_target.has_stop_point() || init_s_[1] < 1.0)

  if (!planning_target.has_stop_point())
  {
    PiecewiseAccelerationTrajectory1d lon_traj(init_s_[0], cruise_v);

    lon_traj.AppendSegment(0.0, Config_.FLAGS_trajectory_time_length + Config_.FLAGS_numerical_epsilon);

    for (double t = 0.0; t < Config_.FLAGS_trajectory_time_length; t += Config_.FLAGS_trajectory_time_resolution)
    {
      reference_s_dot.emplace_back(lon_traj.Evaluate(1, t));
    }
  }
  else
  {
    double dist_s = planning_target.stop_point() - init_s_[0];
    if (dist_s < Config_.FLAGS_numerical_epsilon)
    {
      PiecewiseAccelerationTrajectory1d lon_traj(init_s_[0], 0.0);

      lon_traj.AppendSegment(0.0, Config_.FLAGS_trajectory_time_length + Config_.FLAGS_numerical_epsilon);

      for (double t = 0.0; t < Config_.FLAGS_trajectory_time_length; t += Config_.FLAGS_trajectory_time_resolution)
      {
        reference_s_dot.emplace_back(lon_traj.Evaluate(1, t));
      }
      return reference_s_dot;
    }

    double a_comfort = Config_.FLAGS_longitudinal_acceleration_upper_bound * Config_.FLAGS_comfort_acceleration_factor;
    double d_comfort = -Config_.FLAGS_longitudinal_acceleration_lower_bound * Config_.FLAGS_comfort_acceleration_factor;

    std::shared_ptr<Trajectory1d> lon_ref_trajectory = PiecewiseBrakingTrajectoryGenerator::Generate(
        planning_target.stop_point(), init_s_[0], planning_target.cruise_speed(), init_s_[1],
        a_comfort, d_comfort, Config_.FLAGS_trajectory_time_length + Config_.FLAGS_numerical_epsilon);

    for (double t = 0.0; t < Config_.FLAGS_trajectory_time_length; t += Config_.FLAGS_trajectory_time_resolution)
    {
      reference_s_dot.emplace_back(lon_ref_trajectory->Evaluate(1, t));
    }
  }
  return reference_s_dot;
}

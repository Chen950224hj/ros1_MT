

#include "trajectory1d_generator.h"

typedef std::array<double, 3> State;
typedef std::pair<State, double> Condition;
typedef std::vector<std::shared_ptr<Curve1d>> Trajectory1DBundle;

Trajectory1dGenerator::Trajectory1dGenerator(const State &lon_init_state, const State &lat_init_state,
                                             std::shared_ptr<PathTimeGraph> ptr_path_time_graph,
                                             std::shared_ptr<PredictionQuerier> ptr_prediction_querier)
    : init_lon_state_(lon_init_state),
      init_lat_state_(lat_init_state),
      end_condition_sampler_(lon_init_state, lat_init_state, ptr_path_time_graph, ptr_prediction_querier),
      ptr_path_time_graph_(ptr_path_time_graph)
{
  ros::NodeHandle n;
  ros::param::get("use_lateral_optimization", this->FLAGS_lateral_optimization);
  this->FLAGS_lateral_optimization = true;

}
// 产生轨迹
void Trajectory1dGenerator::GenerateTrajectoryBundles(const PlanningTarget &planning_target,
                                                      Trajectory1DBundle *ptr_lon_trajectory_bundle,
                                                      Trajectory1DBundle *ptr_lat_trajectory_bundle)
{

  GenerateLongitudinalTrajectoryBundle(planning_target, ptr_lon_trajectory_bundle);

  GenerateLateralTrajectoryBundle(ptr_lat_trajectory_bundle);
}

// 产生纵向轨迹，即速度规划
void Trajectory1dGenerator::GenerateLongitudinalTrajectoryBundle(const PlanningTarget &planning_target,
                                                                 Trajectory1DBundle *ptr_lon_trajectory_bundle) const
{

  if (planning_target.has_stop_point())
  {
    GenerateSpeedProfilesForStopping(planning_target.stop_point(), ptr_lon_trajectory_bundle);   // 停车
    GenerateSpeedProfilesForCruising(planning_target.cruise_speed(), ptr_lon_trajectory_bundle); // 巡航
    //GenerateSpeedProfilesForPathTimeObstacles(ptr_lon_trajectory_bundle);                        // 超车或者跟随前车

    // std::cout << "6767676767676" <<std::endl;
  }
  else
  {
    // 巡航轨迹是无规则规划的,不考虑障碍物
    GenerateSpeedProfilesForCruising(planning_target.cruise_speed(), ptr_lon_trajectory_bundle); // 巡航
    // if ( init_lon_state_[1] >2.5 )
    // {
    //   // std::cout << "dddddddd" << init_lon_state_[1] << std::endl;
    //     GenerateSpeedProfilesForCruising(init_lon_state_[1]-2.0 , ptr_lon_trajectory_bundle); // 巡航

    // }
    //GenerateSpeedProfilesForPathTimeObstacles(ptr_lon_trajectory_bundle); // 超车或者跟随前车
  }
}

// 产生横向轨迹，即路径规划
void Trajectory1dGenerator::GenerateLateralTrajectoryBundle(Trajectory1DBundle *ptr_lat_trajectory_bundle) const
{
  //if (Config_.FLAGS_plan_mode || !FLAGS_lateral_optimization) // 采样规划
  if (!FLAGS_lateral_optimization) // 采样规划

  {
    auto end_conditions = end_condition_sampler_.SampleLatEndConditions();
    // Use the common function to generate trajectory bundles.
    // std::cout << "ciayang-----" << std::endl;
    GenerateTrajectory1DBundle<5>(init_lat_state_, end_conditions, ptr_lat_trajectory_bundle);
  }
  else // 二次规划
  {
    double s_min = init_lon_state_[0]; // 自主车的初始纵向距离
    double s_max = s_min + Config_.FLAGS_max_s_lateral_optimization;

    double delta_s = Config_.FLAGS_default_delta_s_lateral_optimization;

    // auto lateral_bounds = ptr_path_time_graph_->GetLateralBounds(s_min, s_max, delta_s);
    // 包含借道/窄路等调整
    auto lateral_bounds = ptr_path_time_graph_->getBounds();
    // for(int i = 0; i < lateral_bounds.size(); i++){
    //   std::cout << "lateral_bounds[i].first is " << lateral_bounds[i].first << std::endl;
    //   std::cout << "lateral_bounds[i].second is " << lateral_bounds[i].second << std::endl;

    // }
    std::cout << "-----------lateral_bounds:------------" << lateral_bounds.size() << "-----------" << std::endl;
    
    std::unique_ptr<LateralQPOptimizer> lateral_optimizer(new LateralOSQPOptimizer());

    bool sucess_qp = lateral_optimizer->optimize(init_lat_state_, delta_s, lateral_bounds);
    if (sucess_qp == true)
    {
      auto lateral_trajectory = lateral_optimizer->GetOptimalTrajectory();
      ptr_lat_trajectory_bundle->push_back(std::make_shared<PiecewiseJerkTrajectory1d>(lateral_trajectory));
    }
    else
    {
      // 调用停止模
      std::cout << "-----------osqp error------------" << std::endl;
    }
  }
}

void Trajectory1dGenerator::GenerateSpeedProfilesForCruising(const double target_speed,
                                                             Trajectory1DBundle *ptr_lon_trajectory_bundle) const
{
  auto end_conditions = end_condition_sampler_.SampleLonEndConditionsForCruising(target_speed);
  if (end_conditions.empty())
  {
    return;
  }
  GenerateTrajectory1DBundle<4>(init_lon_state_, end_conditions, ptr_lon_trajectory_bundle);
}

void Trajectory1dGenerator::GenerateSpeedProfilesForStopping(const double stop_point, Trajectory1DBundle *ptr_lon_trajectory_bundle) const
{
  //  std::cout << "stop point is " << stop_point << std::endl;
  auto end_conditions = end_condition_sampler_.SampleLonEndConditionsForStopping(stop_point);
  if (end_conditions.empty())
  {
    return;
  }
  GenerateTrajectory1DBundle<5>(init_lon_state_, end_conditions, ptr_lon_trajectory_bundle);
}

void Trajectory1dGenerator::GenerateSpeedProfilesForPathTimeObstacles(Trajectory1DBundle *ptr_lon_trajectory_bundle) const
{
  auto end_conditions = end_condition_sampler_.SampleLonEndConditionsForPathTimePoints();
  if (end_conditions.empty())
  {
    return;
  }
  GenerateTrajectory1DBundle<5>(init_lon_state_, end_conditions, ptr_lon_trajectory_bundle);
}
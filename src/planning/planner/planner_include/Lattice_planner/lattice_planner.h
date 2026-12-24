#ifndef LATTICE_PLANNER_H
#define LATTICE_PLANNER_H

#include "lattice_trajectory1d.h"
#include "trajectory_evaluator.h"
#include "trajectory1d_generator.h"
#include "PlanningTarget.h"
#include "path_time_graph.h"
#include "collision_checker.h"
#include "constraint_checker.h"
#include "trajectory_combiner.h"
#include "planner_result.h"

class ComputeMethod
{

  ComputeMethod() = delete;

public:
  static std::vector<PathPoint> ToDiscretizedReferenceLine(const std::vector<ReferencePoint> &ref_points);

  static void ComputeInitFrenetState(const ReferencePoint &matched_point,
                                     const InitialConditions &cartesian_state,
                                     std::array<double, 3> *ptr_s,
                                     std::array<double, 3> *ptr_d);
};

class LatticePlanner
{
public:
  LatticePlanner();
  ~LatticePlanner() = default;
  DiscretizedTrajectory LatticePlan(
      const InitialConditions &planning_init_point,
      PlanningTarget &planning_target,
      const std::vector<const Obstacle *> &obstacles,
      const std::vector<double> &accumulated_s,
      const std::vector<ReferencePoint> &reference_points, const bool &lateral_optimization,
      const double &init_relative_time, const double &lon_decision_horizon,
      std::shared_ptr<PathTimeGraph> &ptr_path_time_graph);

  void visualization_obstacle_trajectory(const std::shared_ptr<PathTimeGraph> &ptr_path_time_graph,
                                         const std::vector<const Obstacle *> &Obstacles);
  void Show_ob_prediction(geometry_msgs::Pose &obstacle_trajectory_, const PlanningTrajectoryPoint trajectory_point_);

  double get_stop_mode( );
  double init_ego_s( );
  double normalizeYawToRadian(double radian);

double get_stop_s( );
  bool get_obs_mode() const
  {
    return obs_mode;
  }
private:
  TrajectoryCombiner trajectorycombiner;
  double stop_mode;
  double init_s0;
  bool obs_mode;
  ConstraintChecker constraintchecker_;
  ros::Publisher Obstacle_Prediction_;
};
extern PlannerResult global_result;

#endif
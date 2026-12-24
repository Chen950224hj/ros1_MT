#ifndef LATTICE_DYNAMIC_ROUTING_H
#define LATTICE_DYNAMIC_ROUTING_H

#include "CubicSpline2D.h"
#include "lattice_planner.h"
#include "PlanningTarget.h"
#include "std_msgs/Float64.h"
#include "std_msgs/String.h"
#include <string>
#include <vector>
// #include "FrenetOptimalTrajectory.h"
#include "reference_line.h"
#include "Obstacle_test.h"
#include <nav_msgs/OccupancyGrid.h>
#include <geometry_msgs/PoseStamped.h>
// #include "dynamicvoronoi.h"
// #include "hybrid_a_star.h"
// #include "op_trajectory_generator.h"
#include "multilane.h"
// #include <waypoint_msgs/Waypoint.h>
// #include <waypoint_msgs/WaypointArray.h>

#include "gpscom/Gpscom.h"
#include "cansensor/chassis_state.h"
#include "vehicle_plan/Plan_2_ctrl.h"
// #include "hybrid_a_star_main.h"
#include <boost/smart_ptr.hpp>
#include "planner_result.h"
#include <mutex>

#include "ReferenceLine_Split.h"
#include "global_path_struct.h"
// #include "hybrid_a_star.h"

using std::string;
using namespace std;
class Dynamic_routing
{
public:
  Dynamic_routing(void);
  ~Dynamic_routing(void);
  void thread_routing(void);
  void path_pose_call_backs(const nav_msgs::Path &path_point_);
  bool readCoordinatesFromFile(const std::string &filename);
  double steeringAngleToCurvature(double steering_angle);
  void trigger_gps_callback(const gpscom::Gpscom &gps);
  void trigger_can_callback(const cansensor::chassis_state &can);
  void RearCenteredKinematicBicycleModel(const double predicted_time_horizon, const PlanningTrajectoryPoint &cur_vehicle_state);
  void ComputeTrajectoryPointFromVehicleState(const double planning_cycle_time, const PlanningTrajectoryPoint &vehicle_state);
  void ComputeReinitStitchingTrajectory(const double planning_cycle_time, const PlanningTrajectoryPoint &vehicle_state);
  std::pair<double, double> ComputePositionProjection(const double x, const double y, const PlanningTrajectoryPoint &p);
  void ComputeStitchingTrajectory(
      const PlanningTrajectoryPoint &vehicle_state, const double current_timestamp_gap, const double planning_cycle_time, const size_t preserved_points_num, const bool replan_by_offset, const DiscretizedTrajectory prev_trajectory);
  void set_stop_point(const geometry_msgs::Pose &stop_point);
  void set_online_cruise_speed(const double online_cruise_speed , const double online_reverse_cruise_speed);
  double normalizeYawToRadian(double yaw);
  void set_lattice_target(const geometry_msgs::Pose &goal, const double cruise_speed, const bool mode1, const bool mode2);
  void setObstacles(const object_msgs::DynamicObjectArray &msgs);
  void online_enable(const bool mode1);
  void history_line_clear(const bool mode1);
  void detour_enable(const bool mode1);
  bool calNarrowRoadSRange(const std::vector<ReferencePoint> &cur_reference_points);

  void plan(
      int ego_type,
      const geometry_msgs::Pose &stop_pose,
      bool enable_stop_pose,
      double cruise_speed,
      double line_width,
      double line_offset,
      bool enable_planner,
      bool enable_detour,
      const nav_msgs::Path &reference_path,
      const std::vector<std::tuple<geometry_msgs::Point, geometry_msgs::Point, double>> &speed_limit_zones,
      const std::vector<std::pair<geometry_msgs::Point, geometry_msgs::Point>> &narrow_zones);

  void multi_plan(
      int ego_type,
      const geometry_msgs::Pose &stop_pose,
      bool enable_stop_pose,
      double cruise_speed,
      double reverse_cruise_speed,
      double line_width,
      double line_offset,
      bool enable_planner,
      bool enable_detour,
      const std::vector<multi_line> &reference_paths,
      const std::vector<std::tuple<geometry_msgs::Point, geometry_msgs::Point, double>> &speed_limit_zones,
      const std::vector<std::pair<geometry_msgs::Point, geometry_msgs::Point>> &narrow_zones);

  PlannerResult getPlanningUpdate();

  //  void readPath(const std::string& file_path, const std::vector<std::pair<double, double>>& points,const std::vector<std::string>& output_file_names);
  //  void ReadReferencePointsFromFile(const std::string& filename, std::vector<ReferencePoint>& reference_points) ;
  // bool is_update_dynamic(nav_msgs::Path &trj_point_array, nav_msgs::Odometry &odom, int size);
  // bool is_collision(FrenetPath *fts, double COLLISION_CHECK);
  // void publish_vehical_start_pose(const geometry_msgs::Pose &start_pose);
  // void odom_call_back(const nav_msgs::Odometry &odom);
  // void start_pose_call_backs(const geometry_msgs::PoseWithCovarianceStamped::ConstPtr &msg);
  // void goal_pose_call_backs(const geometry_msgs::PoseStamped::ConstPtr &msg);
  // void setHybridMap(const nav_msgs::OccupancyGrid::Ptr map);

private:
  ros::NodeHandle n;
  size_t position_matched_index;
  int use_what_planner; // 选择规划方案
  int what_ego_type;

  bool change_lane;                // 变道决策
  bool has_stop = false;           // 是否需要停车,先默认不需要
  bool FLAGS_lateral_optimization; // 选择二次规划
  bool set_reference;              // 判断参考线已经回调
  bool ego_is_running;
  bool plan_is_trigger;
  int gps_status;
  std::vector<multi_line> target_lines;
  multi_line cur_target_line;
  bool reference_mode;
  std::mutex data_mutex;
  vehicle_plan::Plan_2_ctrl plan_2ctrl_msg;
  std::string filename_1_0 = "../work/Mining_truck_ws/traj_files/860_to_z.txt";
  std::string filename_0_1 = "../work/mix_truck_ws/traj_files/z_to_860.txt";
  PlannerResult local_result;
  ros::Time obs_park_time_;
  int mpc_mode;
  size_t cur_index;

  // bool is_open_scense;  //判别是否是开放空间的规划算法

  // ROS
  // ros::Publisher waypoints_pub_;
  ros::Publisher waypoints_vis_pub_;
  ros::Publisher local_paths_s;
  ros::Publisher local_paths_a;
  ros::Publisher local_paths_t;
  ros::Publisher local_paths_k;
  ros::Subscriber path_pose_subscriber_;
  ros::Publisher referenceline_pub;
  ros::Publisher ctrl_pub;

  visualization_msgs::Marker marker;

  // nav_msgs::Path reference_lines;

  ros::Subscriber subcriber_can;
  ros::Subscriber subcriber_gps;
  // ros::Publisher Start_Dynamic;
  // ros::Publisher other_reference_lines;

  // visual sub
  // ros::Subscriber odom_sub_;
  // ros::Subscriber start_pose_subscriber_;
  // ros::Subscriber goal_pose_subscriber_;
  // ros::Subscriber location_pose_subscriber_;
  // ros::Subscriber subMap;

  // visualmsgs
  // visualization_msgs::MarkerArray ObstacleArray;

  // 变量
  double default_cruise_speed;
  double default_reverse_cruise_speed;

  nav_msgs::Path traj_points_; // 局部规划的轨迹,nav_msgs类型
  double d0;                   // 初始的横向偏移值 [m]
  double dd0;                  // 初始的横向速度 [m/s]
  double ddd0;                 // 初始的横向加速度 [m/s^2]
  double init_lon_state;       // 初始的纵向值[m]
  double ds0;                  // 初始的纵向速度[m/s]
  double dds0;                 // 初始的纵向加速度[m/ss]
  double init_relative_time;   // 规划起始点的时间
  double x_init;
  double y_init;
  double z_init;
  double v_init;
  double w_init;
  double a_init;
  double theta_init;
  double theta_end;
  double kappa_init;
  double dkappa_init;
  int gear;
  int current_gear;
  double cur_acc_;
  int next_gear;
  int gear_trigger;
  bool lattice_trigger;
  bool task_enable_planner;
  nav_msgs::Path task_line;

  // std::unique_ptr<CubicSpline2D> csp ;
  // std_msgs::String start_dynamic;  // 判断局部规划是否开始
  DiscretizedTrajectory best_path; // 最佳路径
  PlanningTrajectoryPoint vehicle_state;   // 最佳路径
  ros::Time cur_time;
  double last_velocity = 0.0; // 上一次的速度
  ros::Time last_timestamp;   // 上一次的时间戳

  // visual sub
  ros::Subscriber path_pose_subscriber;
  // thread
  boost::thread *routing_thread_;
  // 对象
  LatticePlanner LP;
  MultilanePlanner MP;
  // HybridAStar hybrid_test;

  std::pair<vector<double>, vector<double>> reference_path; // 参考路径点位置（x,y）
  geometry_msgs::Pose start_pose_;                          // 起点
  geometry_msgs::Pose goal_pose_;                           // 终点
  bool messege2;                                            // 控制发布一次的变量
  std::vector<double> accumulated_s;                        // 本参考线纵向距离
  std::vector<ReferencePoint> reference_points;             // 本参考线参考路径点参数
  // std::vector<double> accumulated_s_other;                  // 另外一条参考线纵向距离
  // std::vector<ReferencePoint> reference_points_other;       // 另外一条参考线路径点参数
  bool change_lane_sucessfully; // 是否变道成功
  ReferenceLine reference_line_1_0;
  ReferenceLine reference_line_0_1;
  ReferenceLine narrow_road_;

  ros::Time init_time_;

  std::vector<PlanningTrajectoryPoint> stitching_trajectory;

  std::shared_ptr<PathTimeGraph> ptr_path_time_graph_;
};

#endif

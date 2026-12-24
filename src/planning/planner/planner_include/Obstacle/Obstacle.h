#ifndef OBSTACLE_H
#define OBSTACLE_H
#include "ros/ros.h"
#include "object_msgs/DynamicObjectArray.h"
#include "object_msgs/Semantic.h"
#include "object_msgs/Shape.h"
#include "object_msgs/State.h"
// #include "derived_object_msgs/ObjectArray.h"
// #include <uuid_msgs/UniqueID.h>
#include "Obstacle_avoid.h"
#include "math_utils.h"
#include "ObjectDecision.h"
#include "boundarys.h"
#include "geometry_msgs/PoseArray.h"
// #include "Obstacle_handle.h"
#include <ros/timer.h>
#include <mutex>
#include "decision/msg_UI2Decision.h"


#include "Obstacle/obs_math.h"

#include <tf/tf.h>
#include "common/Configs.h"
#include "common/Mqtt2Planning.h"
#include "object_msgs/DynamicObject.h"

#include <visualization_msgs/MarkerArray.h>
#include <visualization_msgs/Marker.h>
#include "planner_result.h"
// 3.0
#include <cstddef>
#include <limits>
#include <unordered_map>
#include <unordered_set>

using namespace Eigen;

// 兼容旧命名：Obstacle.cpp 旧版实现仍使用 TrajectoryPoint；
// 该类型在 trajectoryPoint.h 中已重命名为 PlanningTrajectoryPoint，
// 用别名保持旧代码可编译，新代码（PlanningTrajectoryPoint）不受影响。
using TrajectoryPoint = PlanningTrajectoryPoint;

// 障碍物的类，无非就是id、长宽高(可不用，换成4个顶点位置)、中心位置以及朝向
class Obstacle
{
public:
  Obstacle() = default;
  Obstacle(bool is_use_carla, std::string role_name);
  ~Obstacle() = default;

  void SetSLBoundary(SL_Boundary &sl_boundary);
  void SetSTBoundary(ST_Boundary &st_boundary);
  const SL_Boundary &PerceptionSLBoundary() const;
  const ST_Boundary &path_st_boundary() const;
  bool IsStatic() const;
  bool IsVirtual() const;

  bool HasTrajectory() const;

  void SetLongitudinalDecision(ObjectNudge::Type type);
  void SetLateralDecision();

  const ObjectDecisionType &LongitudinalDecision() const;
  const ObjectDecisionType &LateralDecision() const;
  bool HasLateralDecision() const;
  bool HasLongitudinalDecision() const;

  Box2d PerceptionBoundingBox() const;
  Box2d GetBoundingBox(const TrajectoryPoint &point) const;
  const common::math::Polygon2d &PerceptionPolygon() const;

  TrajectoryPoint GetPointAtTime(const double relative_time) const;

  const prediction::Ob_Trajectory &Trajectory() const
  {
    return trajectory_prediction;
  }

private:
  SL_Boundary sl_boundary_;
  ST_Boundary path_st_boundary_;
  ObjectDecisionType lateral_decision_;
  ObjectDecisionType longitudinal_decision_;
  common::math::Polygon2d perception_polygon_;
  Box2d perception_bounding_box_;

  std::vector<std::pair<double, double>> pinnacles;

public:
  // 障碍物的id
  std::string obstacle_id;
  // 障碍物的类型（以 object_msgs/Semantic.msg 为准）
  /*
    uint8 CAR=1
    uint8 TRUCK=2
    uint8 BUS=3
  */
  int obstacle_type;
  // 障碍物的形状
  /*
    uint8 BOUNDING_BOX=0
    uint8 CYLINDER=1
    uint8 POLYGON=2
  */
  int obstacle_shape;
  // 障碍物4个顶点位置, 两种表达方式
  geometry_msgs::PoseArray pinnacle;
  std::vector<Vec2d> polygon_points;

  // 中心点位置
  geometry_msgs::Pose centerpoint;
  // 障碍物的速度
  double obstacle_velocity;
  // 障碍物的加速度
  double obstacle_acc;

  double  obstacle_pose_x;
  double  obstacle_pose_y;
  // 障碍物朝向
  double obstacle_theta;

  // 扣一圈的半径大小，适用于frenet下的圆形和方形
  double obstacle_radius;

  // 障碍物的长宽高
  double obstacle_length;
  double obstacle_width;
  double obstacle_height;

  double obstacle_rear_to_back;
  double obstacle_rear_to_front;

  // 障碍物标签
  ObjectDecisionType decision_;

  // 时间戳
  ros::Time timestamp_;

  // 动态障碍物的预测轨迹
  prediction::Ob_Trajectory trajectory_prediction;

  // 新增（MQTT数据）------
  ros::Time offline_time; // 记录离线时间

  bool is_moving; // 是否移动？

  std::vector<Vec2d> end_polygon_points; // 路径终点的框
  std::vector<Vec2d> start_polygon_points; // 路径终点的框


  std::vector<common::TrajectoryPoint> unreached_trajectory; // 待走路径
};

class ObstacleHandle
{
public:
  //     explicit ObstacleHandle(const mqtt::GPSData& obs_gps, const std::string obs_id);

  //  explicit ObstacleHandle(const object_msgs::DynamicObject &msgs, ros::Time timestamp);

  ObstacleHandle() = default;
  ~ObstacleHandle() = default;

  void updataObs(const object_msgs::DynamicObject &msgs, ros::Time timestamp);

  // void updataTruck(const mqtt::GPSData &obs_gps, const std::string obs_id);

  // 3.0
  void updataMqtt(const common::VehicleType &vehicle_obs, const bool is_moving, const bool is_online);

      bool init(const double extend_len = 0);

  // void visualization(const Obstacle& obs) const;

  Obstacle get_obsdata() const
  {
    return obs_;
  }

private:
  bool calObsData();
  // bool calTruckData();

  // 3.0
  bool calMqttData(const double extend_len = 0);

private:
  //mqtt::GPSData obs_gps_;                // mqtt其他车辆数据
  object_msgs::DynamicObject other_obs_; // 感知障碍物
  std::string obs_id_;                   // 车辆id
  Obstacle obs_;                         // 转换成的障碍物信息。
  // bool is_truck_;

  // 3.0
  bool is_mqtt_;

  Obstacle_avoid oba_; // 预测轨迹
  ros::Time timestamp_;
  // 3.0
  bool is_online_;                 // 是否离线？
  bool is_moving_;                 // 是否移动？
  common::VehicleType vehicle_obs_; // mqtt其他车辆数据 3.0

  Param_Configs Config_; // 参数
};

class GetObstacle
{
public:
  GetObstacle() = default;


  GetObstacle(bool is_use_carla, std::string role_name);
  // void Init();
  void Initialize(ros::NodeHandle& nh);
  ~GetObstacle() = default;

  void setObstacles(const object_msgs::DynamicObjectArray &msgs);

  // void saveData_truck1(const mqtt::GPSData::ConstPtr &msgs);
  // void saveData_truck2(const mqtt::GPSData::ConstPtr &msgs);
  // void saveData_truck3(const mqtt::GPSData::ConstPtr &msgs);

  // bool truckToObs(const mqtt::GPSData &truck_data, const std::string &name_id);

  bool setAllObstacles(const double extend_len = 0);

  void pub_stop_obs_msg(const object_msgs::DynamicObject obs);

  void visualization(object_msgs::DynamicObjectArray Obstacles, const std::string obs_id);

  void set_obs_id(std::string obs_id)
  {
    obs_id_ = obs_id;
  }

  void set_obs_start_s(double start_s)
  {
    obs_start_s_ = start_s;
  }

  void set_obs_end_s(double end_s)
  {
    obs_end_s_ = end_s;
  }

  void set_obs_start_l(double start_l)
  {
    obs_start_l_ = start_l;
  }

  void set_obs_end_l(double end_l)
  {
    obs_end_l_ = end_l;
  }

  void visualization_obs();

  // 排土线过滤框（倒车挡墙临时方案）可视化：由规划器每周期同步，空=不显示
  void set_sand_area_rect(const std::vector<Vec2d> &rect)
  {
    sand_area_rect_ = rect;
  }

  // 仅用于可视化：本周期停距计算实际考虑到的障碍物 id
  // （紫=考虑范围，红=最近挡路；不影响 obs_id/停点/话题等原有逻辑）
  void set_considered_obs_ids(const std::unordered_set<std::string> &ids)
  {
    considered_obs_ids_ = ids;
  }

  // 仅用于可视化：停距最小（获胜）切片在 obs_arr_ 中的下标；
  // 传 max() 表示无有效切片，回退为按 obstacle_id 标红。
  void set_nearest_viz_index(const std::size_t idx)
  {
    nearest_viz_index_ = idx;
  }

  // std::vector<Obstacle> get_truckObs() const
  // {
  //   // return all_obs_;
  // }

  std::vector<std::vector<Vec2d>> get_trucks_end_corner() const
  {
    return trucks_end_corner_;
  }

    std::vector<std::vector<Vec2d>> get_trucks_current_corner() const
  {
    return trucks_current_corner_;
  }

  // void setObstacles_truck1(const mqtt::GPSData::ConstPtr &msgs);
  // void setObstacles_truck2(const mqtt::GPSData::ConstPtr &msgs);
  // void setObstacles_truck3(const mqtt::GPSData::ConstPtr &msgs);

  // 3.0
  double calculatePathLength(const std::vector<common::TrajectoryPoint> &trajectory);

  int obs_num_;
  // 3.0
private:
  bool obsArrayToObs(const object_msgs::DynamicObjectArray &msgs, ros::Time timestamp);
  void saveData_obs(const object_msgs::DynamicObjectArray::ConstPtr &msgs);
  void getUiSwitch(const decision::msg_UI2Decision::ConstPtr &msgs);

  // 3.0
  void saveData_mqtt(const common::Mqtt2Planning::ConstPtr &msgs);
  // void saveData_mqtt_detour_obs(const object_msgs::DynamicObjectArray::ConstPtr &msgs); // 旧版 Obstacle.cpp 无此实现，暂注释
  void vehicleDataMaintenance(const common::Mqtt2Planning &mqtt_data);
  bool checkMoving(const common::VehicleType &last_data, const common::VehicleType &cur_data);
  bool mqttToObs(const common::Mqtt2Planning &mqtt_data, const double extend_len = 0);
  // bool mqttDetourObsToObs(const object_msgs::DynamicObjectArray &msgs); // 旧版 Obstacle.cpp 无此实现，暂注释

private:
 ros::NodeHandle nh_;  
 bool is_use_carla_;
  std::string role_name_;
  bool is_initialized_ = false;
  std::mutex data_mutex; // 添加锁计算障碍物信息
  ros::Subscriber obstacle;
  // ros::Subscriber other_truck1;
  // ros::Subscriber other_truck2;
  // ros::Subscriber other_truck3;
  ros::Subscriber perception_SW;
  // 3.0
  ros::Subscriber mqtt_obs;
  ros::Subscriber mqtt_detour_obs_;  // /planning_mqtt_detour_obstacles

  // bool get_truck1_;
  // bool get_truck2_;
  // bool get_truck3_;
  bool get_obs_;

  // 3.0
  bool get_mqtt_;
  bool get_mqtt_detour_obs_ = false;
 ros::Time mqtt_time_;
  ros::Time mqtt_detour_obs_time_;

  bool perception_switch_;
  // mqtt::GPSData truck1_data_;
  // mqtt::GPSData truck2_data_;
  // mqtt::GPSData truck3_data_;
  common::Mqtt2Planning mqtt_data_;
  object_msgs::DynamicObjectArray obs_data_;
  object_msgs::DynamicObjectArray mqtt_detour_obs_data_;
  // ros::Time truck1_time_;
  // ros::Time truck2_time_;
  // ros::Time truck3_time_;
  ros::Time obs_time_;
  ros::Time obs_pub_time_;

  Obstacle_avoid oba;
  // object_msgs::DynamicObjectArray obs_arr_;

  double eff_length;
  double eff_width;
  double eff_dis;

  std::unique_ptr<ObstacleHandle> obs_handle_;
  std::string obs_id_;
  double obs_start_s_;
  double obs_end_s_;
  double obs_start_l_;
  double obs_end_l_;
  ros::Publisher Stop_obs_pub;
  ros::Publisher Obstacle_Visualization;
  std::vector<Vec2d> sand_area_rect_;  // 排土线过滤框可视化（空=不显示）
  // 仅用于可视化：本周期停距计算实际考虑到的障碍物 id
  std::unordered_set<std::string> considered_obs_ids_;
  // 仅用于可视化：停距最小（获胜）切片在 obs_arr_ 中的下标
  std::size_t nearest_viz_index_ = std::numeric_limits<std::size_t>::max();

  std::vector<std::vector<Vec2d>> trucks_current_corner_;
  std::vector<std::vector<Vec2d>> trucks_end_corner_;
  // 3.0
  std::unordered_map<std::string, common::VehicleType> vehicle_data_map_;
  std::unordered_map<std::string, common::VehicleType> last_path_map_;
};
extern std::vector<Obstacle> all_obs_;
extern object_msgs::DynamicObjectArray obs_arr_;

extern std::vector<Obstacle> AllObstacle;
extern object_msgs::DynamicObjectArray all_obs_array;
extern PlannerResult global_result;

#endif // OBSTACLE_H
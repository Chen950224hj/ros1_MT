#include "Obstacle.h"
#include "path_struct.h"
#include <cmath>
#include <limits>
#include <string>
#include "geometry_msgs/PoseArray.h"
// #include "Obstacle_handle.h"
#include "object_msgs/DynamicObjectArray.h"
#include "object_msgs/Semantic.h"
#include "object_msgs/Shape.h"
#include "object_msgs/State.h"
#include "object_msgs/DynamicObject.h"
#include "vehicle_plan/stop_obs.h"
#include "vehicle_plan/Point.h"

ros::Publisher Obstacle_Visualization;
// ros::Publisher Stop_obs_pub;

// 在有效范围内的所有障碍物
PPoint front_left;
PPoint back_left;
PPoint back_right;
PPoint front_right;
// 求障碍物顶点
PPoint ob_left_front;
PPoint ob_left_buttom;
PPoint ob_right_front;
PPoint ob_right_buttom;
int color_num_;

Obstacle addVirtualObs()
{
  Obstacle virtual_obs;
  // 填充ID
  virtual_obs.start_polygon_points.clear();
  virtual_obs.end_polygon_points.clear();
  virtual_obs.obstacle_id = "5558";
  // 填充障碍物类型
  virtual_obs.obstacle_type = 1;
  // 填充障碍物形状
  virtual_obs.obstacle_shape = 2;
  // 填充几何中心点
  virtual_obs.centerpoint.position.x = 395944.976;
  virtual_obs.centerpoint.position.y = 3093335.5;
  virtual_obs.centerpoint.position.z = 0;
  // 填充障碍物朝向
  // obs_.obstacle_theta = tf::getYaw(other_obs_.state.pose_covariance.pose.orientation);

  // 填充几何信息
  virtual_obs.obstacle_radius = 0;
  virtual_obs.obstacle_length = 1;
  virtual_obs.obstacle_width = 1;
  virtual_obs.obstacle_height = 0.5;
  // TrajectoryPoint p_center;
  // p_center.x = obs_.centerpoint.position.x;
  // p_center.y = obs_.centerpoint.position.y;
  // p_center.theta = obs_.obstacle_theta;
  // Box2d box = obs_.GetBoundingBox(p_center);
  // obs_.polygon_points = box.get_corners();

  // 多边形-------------------------
  virtual_obs.polygon_points.clear();

  virtual_obs.polygon_points.push_back(Vec2d(395944.976 - 0.5, 3093335.5 - 0.5));
  virtual_obs.polygon_points.push_back(Vec2d(395944.976 - 0.5, 3093335.5 + 0.5));
  virtual_obs.polygon_points.push_back(Vec2d(395944.976 + 0.5, 3093335.5 + 0.5));
  virtual_obs.polygon_points.push_back(Vec2d(395944.976 + 0.5, 3093335.5 - 0.5));
  // virtual_obs.polygon_points.push_back(Vec2d(395944.976 - 0.5, 3093335.5 - 0.5;));

  // 填充速度
  // obs_.obstacle_velocity = other_obs_.state.twist_covariance.twist.linear.x;
  virtual_obs.obstacle_velocity = 0;

  // 填充加速度
  virtual_obs.obstacle_acc = 0;
  // obs_.obstacle_acc = 0;

  // 填充预测轨迹
  // if (obs_.obstacle_velocity > 0.2)
  // {
  //     oba_.Generater_Trajectory(obs_.trajectory_prediction, obs_.centerpoint,
  //                               Config_.dynamic_obs_predict_time, obs_.obstacle_theta, obs_.obstacle_velocity, obs_.obstacle_acc);
  // }
  // 填充时间(默认时间为感知发送这一帧障碍物时的时间)
  // obs_.timestamp_ = ros::Time::now();
  virtual_obs.timestamp_ = ros::Time::now();
  return virtual_obs;
}

void Turn_obstacles_into_squares(visualization_msgs::Marker &marker,
                                 const object_msgs::DynamicObject Primitive_obstacle, const int id,
                                 const bool is_nearest, const bool is_considered)
{
  double Length = Primitive_obstacle.shape.dimensions.x;
  double width = Primitive_obstacle.shape.dimensions.y;

  //   double d1 = sqrt(pow(Primitive_obstacle.shape.footprint.points[0].x - Primitive_obstacle.shape.footprint.points[1].x, 2) + pow(Primitive_obstacle.shape.footprint.points[0].y - Primitive_obstacle.shape.footprint.points[1].y, 2) );
  //   double d2 = sqrt(pow(Primitive_obstacle.shape.footprint.points[1].x - Primitive_obstacle.shape.footprint.points[2].x, 2) + pow(Primitive_obstacle.shape.footprint.points[1].y - Primitive_obstacle.shape.footprint.points[2].y, 2) );
  //   double obs_yaw;
  // if (d1 > d2 )
  // {
  // obs_yaw = atan2(Primitive_obstacle.shape.footprint.points[0].y - Primitive_obstacle.shape.footprint.points[1].y, Primitive_obstacle.shape.footprint.points[0].x - Primitive_obstacle.shape.footprint.points[1].x);
  // }
  // else
  // {
  // obs_yaw = atan2(Primitive_obstacle.shape.footprint.points[1].y - Primitive_obstacle.shape.footprint.points[2].y, Primitive_obstacle.shape.footprint.points[1].x - Primitive_obstacle.shape.footprint.points[2].x);
  // }
  //     tf::Quaternion q;
  //     q.setRPY(0.0, 0.0, obs_yaw);  // 设置 roll = 0, pitch = 0, yaw = obs_yaw

  //     // 将四元数赋值给 marker_pose.orientation
  //     marker.pose.orientation.x = q.x();
  //     marker.pose.orientation.y = q.y();
  //     marker.pose.orientation.z = q.z();
  //     marker.pose.orientation.w = q.w();

  // marker.header.frame_id = Frame_id;
  // marker.header.stamp = ros::Time::now();
  // marker.ns = "basic_shapes";
  // marker.id = id; // 注意了
  // marker.type = visualization_msgs::Marker::CUBE;
  // marker.action = visualization_msgs::Marker::ADD;
  // marker.pose.position.x = Primitive_obstacle.state.pose_covariance.pose.position.x;
  // marker.pose.position.y = Primitive_obstacle.state.pose_covariance.pose.position.y;
  // marker.pose.position.z = 0;
  // marker.pose.orientation = Primitive_obstacle.state.pose_covariance.pose.orientation;
  // marker.scale.x = Length;
  // marker.scale.y = width;
  // marker.scale.z = Primitive_obstacle.shape.dimensions.z;
  // marker.color.r = 0.0f;
  // marker.color.g = 1.0f;
  // marker.color.b = 1.0f;
  // marker.color.a = 1.0;

  // 多边形
  marker.header.frame_id = Frame_id;
  marker.header.stamp = ros::Time::now();
  marker.ns = "basic_shapes";
  marker.id = id; // 注意了
  marker.type = visualization_msgs::Marker::LINE_STRIP;
  marker.action = visualization_msgs::Marker::ADD;
  // 停止刷新后半秒自动消失，避免障碍消失后旧 Marker 残留在 RViz 上
  marker.lifetime = ros::Duration(0.5);
  marker.pose.position.x = 0.0;
  marker.pose.position.y = 0.0;
  marker.pose.position.z = 0.0;
  // marker.pose.orientation.x = 0.0;
  // marker.pose.orientation.y = 0.0;
  // marker.pose.orientation.z = 0.0;
  // marker.pose.orientation.w = 1.0;
  // marker.pose.orientation = Primitive_obstacle.state.pose_covariance.pose.orientation;

  marker.scale.x = 0.5;
  marker.scale.y = 0.5;
  marker.scale.z = 0.0;
  marker.color.r = 0.0f;
  marker.color.g = 1.0f;
  marker.color.b = 1.0f;
  marker.color.a = 1.0;
  // 动态障碍物约定：id 以 'd' 开头（仅用于显示配色）
  const bool is_dynamic_obs =
      !Primitive_obstacle.id.empty() && Primitive_obstacle.id.front() == 'd';
  if (is_nearest)
  {
    // 停距最小（获胜）的那一片：静态红 / 动态黄
    if (is_dynamic_obs)
    {
      marker.color.r = 1.0f;
      marker.color.g = 1.0f;
      marker.color.b = 0.0f;
    }
    else
    {
      marker.color.r = 1.0f;
      marker.color.g = 0.0f;
      marker.color.b = 0.0f;
    }
    marker.color.a = 1.0;
  }
  else if (is_considered)
  {
    // 考虑范围内但非最近：静态紫 / 动态绿
    if (is_dynamic_obs)
    {
      marker.color.r = 0.0f;
      marker.color.g = 1.0f;
      marker.color.b = 0.0f;
    }
    else
    {
      marker.color.r = 0.6f;
      marker.color.g = 0.0f;
      marker.color.b = 1.0f;
    }
    marker.color.a = 1.0;
  }

  //   if ("5558" == obs_id)
  //   {

  //       marker.color.r = 1.0f;
  //       marker.color.g = 0.0f;
  //       marker.color.b = 0.0f;
  //       marker.color.a = 1.0;
  //  object_msgs::DynamicObject Object;
  //  Object.id = "5558";
  //   // 类型
  //   Object.semantic.type = 1; // CAR=1
  //   // 形状
  //   Object.shape.type = 2;
  //   // 顶点
  //   Object.shape.footprint.points.resize(4);
  //   // 左下角

  //   Object.shape.footprint.points[0].x =  395944.976 - 3;
  //   Object.shape.footprint.points[0].y = 3093335.5 - 3;
  //   // 左上角
  //   Object.shape.footprint.points[1].x = 395944.976- 3;
  //   Object.shape.footprint.points[1].y = 3093335.5+ 3;
  //   // 右上9
  //   Object.shape.footprint.points[2].x = 395944.976+ 3;
  //   Object.shape.footprint.points[2].y = 3093335.5+ 3;
  //   // 右下角
  //   Object.shape.footprint.points[3].x = 395944.976+ 3;
  //   Object.shape.footprint.points[3].y = 3093335.5 - 3;

  //   /*---------------长宽高----------------*/
  //   Object.shape.dimensions.x = 6;
  //   Object.shape.dimensions.y = 6;
  //   Object.shape.dimensions.z = 0.5;
  //   // 中心点  我在静态障碍物中穿插一个动态的障碍物
  //   Object.state.pose_covariance.pose.position.x = 395944.976; //
  //   Object.state.pose_covariance.pose.position.y = 3093335.5; //
  //   // 线速度
  //   Object.state.twist_covariance.twist.linear.x = 0;
  //   // 朝向
  //   Object.state.pose_covariance.pose.orientation = tf::createQuaternionMsgFromRollPitchYaw(0, 0, 1.57); // head

  //     std::vector<geometry_msgs::Point> points;
  //   for (size_t i = 0; i < Object.shape.footprint.points.size(); i++)
  //   {
  //     geometry_msgs::Point point;
  //     point.x = Object.shape.footprint.points[i].x;
  //     point.y = Object.shape.footprint.points[i].y;
  //     point.z = 0.0;
  //     points.emplace_back(point);
  //   }
  //   // 首尾连接，形成封闭形状
  //   points.emplace_back(points.front());

  //   marker.points = points;

  //   marker.lifetime = ros::Duration();

  //   }
  //   else
  //   {
  //   std::vector<geometry_msgs::Point> points;
  //   for (size_t i = 0; i < Primitive_obstacle.shape.footprint.points.size(); i++)
  //   {
  //     geometry_msgs::Point point;
  //     point.x = Primitive_obstacle.shape.footprint.points[i].x;
  //     point.y = Primitive_obstacle.shape.footprint.points[i].y;
  //     point.z = 0.0;
  //     points.emplace_back(point);
  //   }
  //   // 首尾连接，形成封闭形状
  //   points.emplace_back(points.front());

  //   marker.points = points;

  //   marker.lifetime = ros::Duration();
  //   }

  std::vector<geometry_msgs::Point> points;
  for (size_t i = 0; i < Primitive_obstacle.shape.footprint.points.size(); i++)
  {
    geometry_msgs::Point point;
    point.x = Primitive_obstacle.shape.footprint.points[i].x;
    point.y = Primitive_obstacle.shape.footprint.points[i].y;
    point.z = 0.0;
    points.emplace_back(point);
  }
  // 首尾连接，形成封闭形状
  points.emplace_back(points.front());

  marker.points = points;

  // 不再覆盖为永久：沿用前面设置的 0.5s 生命周期，
  // 避免切片停止/障碍物减少后旧 Marker 永久残留在 RViz。
}

// void visualization_stop_obs(visualization_msgs::Marker &marker2,
//                             const object_msgs::DynamicObject Primitive_obstacle, const int id)
// {

//   marker2.header.frame_id = Frame_id;
//   marker2.header.stamp = ros::Time::now();
//   marker2.ns = "basic_shapes";
//   marker2.id = id; // 注意了
//   marker2.type = visualization_msgs::Marker::LINE_STRIP;
//   marker2.action = visualization_msgs::Marker::ADD;
//   marker2.pose.position.x = 0.0;
//   marker2.pose.position.y = 0.0;
//   marker2.pose.position.z = 0.0;

//   marker2.scale.x = 0.5;
//   marker2.scale.y = 0.5;
//   marker2.scale.z = 0.0;
//   marker2.color.r = 1.0f;
//   marker2.color.g = 0.0f;
//   marker2.color.b = 0.0f;
//   marker2.color.a = 1.0;

//   std::vector<geometry_msgs::Point> points;
//   for (size_t i = 0; i < Primitive_obstacle.shape.footprint.points.size(); i++)
//   {
//     geometry_msgs::Point point;
//     point.x = Primitive_obstacle.shape.footprint.points[i].x;
//     point.y = Primitive_obstacle.shape.footprint.points[i].y;
//     point.z = 0.0;
//     points.emplace_back(point);
//   }
//   // 首尾连接，形成封闭形状
//   points.emplace_back(points.front());

//   marker2.points = points;

//   marker2.lifetime = ros::Duration();

//   Stop_obs_pub.publish(marker2);
// }

// 显示障碍物
void GetObstacle::visualization(object_msgs::DynamicObjectArray Obstacles, const std::string obs_id)
{
  visualization_msgs::MarkerArray obstacle_MarkerArray;

  // 每次发布前先清空 basic_shapes 命名空间的旧 Marker：
  // 切片/障碍物数量减少后，未覆盖到的旧 id 不会自动消失（Marker 是持久对象），
  // 先 DELETEALL 可立即清掉上一周期的残留；不影响 dump_line_filter 排土线框。
  {
    visualization_msgs::Marker clear_marker;
    clear_marker.header.frame_id = Frame_id;
    clear_marker.header.stamp = ros::Time::now();
    clear_marker.ns = "basic_shapes";
    clear_marker.action = visualization_msgs::Marker::DELETEALL;
    obstacle_MarkerArray.markers.push_back(clear_marker);
  }

  // 排土线过滤框可视化（倒车挡墙临时方案）：与障碍物同 MarkerArray 话题，
  // LINE_STRIP 闭合矩形；由规划器每周期通过 set_sand_area_rect 同步。
  if (!sand_area_rect_.empty())
  {
    visualization_msgs::Marker box;
    box.header.frame_id = Frame_id;
    box.header.stamp = ros::Time::now();
    box.ns = "dump_line_filter";
    box.id = 9000;
    box.type = visualization_msgs::Marker::LINE_STRIP;
    box.action = visualization_msgs::Marker::ADD;
    // 停止刷新后半秒自动消失，避免任务切换/关闭开关后框残留在 RViz 上
    box.lifetime = ros::Duration(0.5);
    box.pose.position.x = 0.0;
    box.pose.position.y = 0.0;
    box.pose.position.z = 0.0;
    box.scale.x = 0.3;
    box.color.r = 1.0f;
    box.color.g = 1.0f;
    box.color.b = 0.0f;
    box.color.a = 1.0f;
    const size_t corner_n = sand_area_rect_.size();
    for (size_t i = 0; i <= corner_n; ++i)
    {
      const Vec2d &corner = sand_area_rect_[i % corner_n];
      geometry_msgs::Point p;
      p.x = corner.x();
      p.y = corner.y();
      p.z = 0.0;
      box.points.emplace_back(p);
    }
    obstacle_MarkerArray.markers.push_back(box);
  }

  if (Obstacles.objects.size() > 0)
  {
    for (size_t i = 0; i < Obstacles.objects.size(); i++)
    {
      visualization_msgs::Marker marker;
      // Turn_obstacles_into_squares(marker, Obstacles.objects[i], i, obs_id);
      if (Obstacles.objects[i].id == obs_id && ((ros::Time::now() - obs_pub_time_).toSec() >= 0.5)) //    if ((ros::Time::now() - truck1_time_).toSec() > 30.0)
      {
        // visualization_msgs::Marker marker2;
        // visualization_stop_obs(marker2, Obstacles.objects[i], i);
        pub_stop_obs_msg(Obstacles.objects[i]);
      }
      if (obs_id == "5558" && ((ros::Time::now() - obs_pub_time_).toSec() >= 0.5)) //    if ((ros::Time::now() - truck1_time_).toSec() > 30.0)
      {
        // visualization_msgs::Marker marker2;
        // visualization_stop_obs(marker2, Obstacles.objects[i], i);
        object_msgs::DynamicObject Object;
        Object.id = "5558";
        // 类型
        Object.semantic.type = 1; // CAR=1
        // 形状
        Object.shape.type = 2;
        // 顶点
        Object.shape.footprint.points.resize(4);
        // 左下角

        Object.shape.footprint.points[0].x = 395944.976 - 3;
        Object.shape.footprint.points[0].y = 3093335.5 - 3;
        // 左上角
        Object.shape.footprint.points[1].x = 395944.976 - 3;
        Object.shape.footprint.points[1].y = 3093335.5 + 3;
        // 右上9
        Object.shape.footprint.points[2].x = 395944.976 + 3;
        Object.shape.footprint.points[2].y = 3093335.5 + 3;
        // 右下角
        Object.shape.footprint.points[3].x = 395944.976 + 3;
        Object.shape.footprint.points[3].y = 3093335.5 - 3;

        /*---------------长宽高----------------*/
        Object.shape.dimensions.x = 6;
        Object.shape.dimensions.y = 6;
        Object.shape.dimensions.z = 0.5;
        // 中心点  我在静态障碍物中穿插一个动态的障碍物
        Object.state.pose_covariance.pose.position.x = 395944.976; //
        Object.state.pose_covariance.pose.position.y = 3093335.5;  //
        // 线速度
        Object.state.twist_covariance.twist.linear.x = 0;
        // 朝向
        Object.state.pose_covariance.pose.orientation = tf::createQuaternionMsgFromRollPitchYaw(0, 0, 1.57); // head
        pub_stop_obs_msg(Object);
      }

      const bool has_nearest_viz =
          nearest_viz_index_ != std::numeric_limits<std::size_t>::max();
      // 有获胜切片下标时只标这一片；没有（未切片/无高亮）时回退按 obstacle_id 标红
      const bool is_nearest =
          (!obs_id.empty() && obs_id != "NAN") &&
          (has_nearest_viz ? (i == nearest_viz_index_)
                           : (Obstacles.objects[i].id == obs_id));
      const bool is_considered =
          considered_obs_ids_.find(Obstacles.objects[i].id) != considered_obs_ids_.end();
      Turn_obstacles_into_squares(marker, Obstacles.objects[i], i, is_nearest, is_considered);
      // if ( i >= Obstacles.objects.size() - 2 )
      // {
      //   std::string obs_idd = Obstacles.objects[i].id;
      //   Turn_obstacles_into_squares(marker, Obstacles.objects[i], i, obs_idd);

      // }
      obstacle_MarkerArray.markers.push_back(marker);
    }
  }

  // 统一发布一次：障碍物 Marker +（激活时）过滤框 Marker
  if (!obstacle_MarkerArray.markers.empty())
  {
    Obstacle_Visualization.publish(obstacle_MarkerArray);
  }
}

// GetObstacle::GetObstacle(bool is_use_carla, std::string role_name)
// {
//   ros::NodeHandle nh_;
//   AllObstacle.clear();
//   all_obs_.clear();
//   // get_truck1_ = false;
//   // get_truck2_ = false;
//   // get_truck3_ = false;
//   get_obs_ = false;
//   perception_switch_ = false;
//   obs_arr_.objects.clear();
//   obs_id_ = "no_obs_id";
//   trucks_end_corner_.clear();
//   trucks_current_corner_.clear();

//   // 3.0
//   vehicle_data_map_.clear();
//   last_path_map_.clear();

//   ros::param::get("Eff_length", eff_length);
//   ros::param::get("Eff_width", eff_width);
//   ros::param::get("Eff_dis", eff_dis);
//   obs_pub_time_ = ros::Time::now();
//   obs_handle_ = std::make_unique<ObstacleHandle>();

//   // 订阅感知的障碍物
//   if (is_use_carla == false)
//   {
//     // obstacle = nh_.subscribe<object_msgs::DynamicObjectArray>("/global_obstacles", 10, &GetObstacle::setObstacles, this);
//     // if(!perception_switch_){
//     obstacle = nh_.subscribe<object_msgs::DynamicObjectArray>("/global_obstacles", 10, &GetObstacle::saveData_obs, this);
//     //}
//     perception_SW = nh_.subscribe<decision::msg_UI2Decision>("/msg_UI2decision", 10, &GetObstacle::getUiSwitch, this);

//     Obstacle_Visualization = nh_.advertise<visualization_msgs::MarkerArray>("/xsj/obstacle/vehicle_obstacles", 10);
//     Stop_obs_pub = nh_.advertise<vehicle_plan::stop_obs>("/stop_obs", 10);
//     // other_truck1 = nh_.subscribe<mqtt::GPSData>("/truck1_pos", 10, &GetObstacle::saveData_truck1, this);
//     // other_truck2 = nh_.subscribe<mqtt::GPSData>("/truck2_pos", 10, &GetObstacle::saveData_truck2, this);
//     // other_truck3 = nh_.subscribe<mqtt::GPSData>("/truck3_pos", 10, &GetObstacle::saveData_truck3, this);

//     // 3.0mqtt消息   Mqtt2Planning:消息类型
//     mqtt_obs = nh_.subscribe<common::Mqtt2Planning>("/planning_mqtt_info", 10, &GetObstacle::saveData_mqtt, this);
//   }

//   // else
//   // {
//   //   obstacle = nh_.subscribe<derived_object_msgs::ObjectArray>("/carla/" + role_name + "/objects", 10, &GetObstacle::setObstaclesFromCarla, this);
//   // }

//     std::cout<<"succuess========"<<std::endl;
// }

// void GetObstacle::Init()
// {
//   ros::NodeHandle nh_;
//   AllObstacle.clear();
//   all_obs_.clear();
//   // get_truck1_ = false;
//   // get_truck2_ = false;
//   // get_truck3_ = false;
//   get_obs_ = false;
//   perception_switch_ = false;
//   obs_arr_.objects.clear();
//   obs_id_ = "no_obs_id";
//   trucks_end_corner_.clear();
//   trucks_current_corner_.clear();

//   // 3.0
//   vehicle_data_map_.clear();
//   last_path_map_.clear();

//   ros::param::get("Eff_length", eff_length);
//   ros::param::get("Eff_width", eff_width);
//   ros::param::get("Eff_dis", eff_dis);
//   obs_pub_time_ = ros::Time::now();
//   obs_handle_ = std::make_unique<ObstacleHandle>();

//   // 订阅感知的障碍物
//   if (true)
//   {
//     // obstacle = nh_.subscribe<object_msgs::DynamicObjectArray>("/global_obstacles", 10, &GetObstacle::setObstacles, this);
//     // if(!perception_switch_){
//     obstacle = nh_.subscribe<object_msgs::DynamicObjectArray>("/global_obstacles", 10, &GetObstacle::saveData_obs, this);
//     //}
//     perception_SW = nh_.subscribe<decision::msg_UI2Decision>("/msg_UI2decision", 10, &GetObstacle::getUiSwitch, this);

//     Obstacle_Visualization = nh_.advertise<visualization_msgs::MarkerArray>("/xsj/obstacle/vehicle_obstacles", 10);
//     Stop_obs_pub = nh_.advertise<vehicle_plan::stop_obs>("/stop_obs", 10);
//     // other_truck1 = nh_.subscribe<mqtt::GPSData>("/truck1_pos", 10, &GetObstacle::saveData_truck1, this);
//     // other_truck2 = nh_.subscribe<mqtt::GPSData>("/truck2_pos", 10, &GetObstacle::saveData_truck2, this);
//     // other_truck3 = nh_.subscribe<mqtt::GPSData>("/truck3_pos", 10, &GetObstacle::saveData_truck3, this);

//     // 3.0mqtt消息   Mqtt2Planning:消息类型
//     mqtt_obs = nh_.subscribe<common::Mqtt2Planning>("/planning_mqtt_info", 10, &GetObstacle::saveData_mqtt, this);
//   }
//     std::cout<<"init========"<<std::endl;

//   // else
//   // {
//   //   obstacle = nh_.subscribe<derived_object_msgs::ObjectArray>("/carla/" + role_name + "/objects", 10, &GetObstacle::setObstaclesFromCarla, this);
//   // }
// }

GetObstacle::GetObstacle(bool is_use_carla, std::string role_name)
    : is_use_carla_(is_use_carla), role_name_(role_name)
{
  // 只初始化基本成员
  get_obs_ = false;
  perception_switch_ = false;
  obs_id_ = "no_obs_id";
  eff_length = 0;
  eff_width = 0;
  eff_dis = 0;
  // std::cout << "22[GetObstacle] constructed at " << this << std::endl;

  // 不初始化 ROS 句柄
}

void GetObstacle::Initialize(ros::NodeHandle &nh)
{
  nh_ = nh;
  AllObstacle.clear();
  all_obs_.clear();
  // ... 其他容器 clear()

  ros::param::get("Eff_length", eff_length);
  ros::param::get("Eff_width", eff_width);
  ros::param::get("Eff_dis", eff_dis);
  obs_pub_time_ = ros::Time::now();
  obs_handle_ = std::make_unique<ObstacleHandle>();

  if (!is_use_carla_)
  {
    obstacle = nh_.subscribe("/global_obstacles", 10, &GetObstacle::saveData_obs, this);
    perception_SW = nh_.subscribe("/msg_UI2decision", 10, &GetObstacle::getUiSwitch, this);
    Obstacle_Visualization = nh_.advertise<visualization_msgs::MarkerArray>("/xsj/obstacle/vehicle_obstacles", 10);
    Stop_obs_pub = nh_.advertise<vehicle_plan::stop_obs>("/stop_obs", 10);
    mqtt_obs = nh_.subscribe("/planning_mqtt_info", 10, &GetObstacle::saveData_mqtt, this);
  }

  is_initialized_ = true;
  // ROS_INFO_STREAM("GetObstacle initialized at: " << this);
}

void GetObstacle::pub_stop_obs_msg(const object_msgs::DynamicObject obs)
{
  vehicle_plan::stop_obs stop_obs_msg;
  stop_obs_msg.per_start_s = global_result.peception_obstacles_min_s;
  stop_obs_msg.per_end_s = global_result.peception_obstacles_max_s;
  stop_obs_msg.per_start_l = global_result.peception_obstacles_min_l;
  stop_obs_msg.per_end_l = global_result.peception_obstacles_max_l;
  stop_obs_msg.mqtt_start_s = global_result.mqtt_obstacles_min_s;
  stop_obs_msg.mqtt_end_s = global_result.mqtt_obstacles_max_s;
  stop_obs_msg.mqtt_start_l = global_result.mqtt_obstacles_min_l;
  stop_obs_msg.mqtt_end_l = global_result.mqtt_obstacles_max_l;
  stop_obs_msg.control_lat_error = global_result.lateral_mpc_error;
  stop_obs_msg.plan_lat_error = global_result.lateral_lane_error;
  stop_obs_msg.meeting_flag = global_result.meeting_flag;

  for (size_t i = 0; i < obs.shape.footprint.points.size(); i++)
  {
    // geometry_msgs::Point point;
    vehicle_plan::Point point;

    point.x = obs.shape.footprint.points[i].x;
    point.y = obs.shape.footprint.points[i].y;
    point.speed = 0.0;
    point.yaw = 0.0;
    point.angle = 0.0;
    point.type = 0;
    stop_obs_msg.obs_points.emplace_back(point);
  }
  Stop_obs_pub.publish(stop_obs_msg);
  obs_pub_time_ = ros::Time::now();
}

void GetObstacle::getUiSwitch(const decision::msg_UI2Decision::ConstPtr &msgs)
{
  perception_switch_ = msgs->percept_switch;
}

// void GetObstacle::saveData_truck1(const mqtt::GPSData::ConstPtr &msgs)
// {
//   truck1_data_ = *msgs;
//   get_truck1_ = true;
//   truck1_time_ = ros::Time::now();
// }

// void GetObstacle::saveData_truck2(const mqtt::GPSData::ConstPtr &msgs)
// {
//   truck2_data_ = *msgs;
//   get_truck2_ = true;
//   truck2_time_ = ros::Time::now();
// }

// void GetObstacle::saveData_truck3(const mqtt::GPSData::ConstPtr &msgs)
// {
//   truck3_data_ = *msgs;
//   get_truck3_ = true;
//   truck3_time_ = ros::Time::now();
//   // std::cout<<"mqtt_x: " << truck3_data_.position[0] << "mqtt_y: " << truck3_data_.position[1] << std::endl;
// }

// 3.0
void GetObstacle::saveData_mqtt(const common::Mqtt2Planning::ConstPtr &msgs)
{
  mqtt_data_ = *msgs;
  get_mqtt_ = true;
  mqtt_time_ = ros::Time::now();
  // std::cout<<"--------------------get_mqtt_: " << get_mqtt_ << std::endl;
}

void GetObstacle::saveData_obs(const object_msgs::DynamicObjectArray::ConstPtr &msgs)
{
  std::lock_guard<std::mutex> lock(data_mutex);

  if (!perception_switch_)
  {
    obs_data_ = *msgs;
    obs_num_ = msgs->objects.size();
    get_obs_ = true;
    obs_time_ = ros::Time::now();
  }
}

// bool GetObstacle::truckToObs(const mqtt::GPSData &truck_data, const std::string &name_id)
// {
//   // auto truck_data_ptr = std::make_shared<mqtt::GPSData>(truck_data);
//   // auto obs_handle = std::make_shared<ObstacleHandle>(truck_data_ptr, name_id);
//   obs_handle_->updataTruck(truck_data, name_id);
//   if (obs_handle_->init())
//   {
//     // 填充至类数组
//     auto obs_data = obs_handle_->get_obsdata();
//     // Obstacle obs_data ;

//     all_obs_.emplace_back(obs_data);
//     std::vector<Vec2d> corner = obs_data.polygon_points;
//     corner.emplace_back(obs_data.polygon_points[0]);
//     trucks_corner_.emplace_back(corner);

//     // 填充普通数组，用于可视化
//     object_msgs::DynamicObject object;
//     object.shape.footprint.points.resize(obs_data.polygon_points.size());
//     object.id = obs_data.obstacle_id;
//     object.semantic.type = obs_data.obstacle_type;
//     object.shape.type = obs_data.obstacle_shape;
//     object.state.pose_covariance.pose.position.x = obs_data.centerpoint.position.x;
//     object.state.pose_covariance.pose.position.y = obs_data.centerpoint.position.y;
//     object.state.pose_covariance.pose.position.z = obs_data.centerpoint.position.z;
//     object.state.pose_covariance.pose.orientation = tf::createQuaternionMsgFromRollPitchYaw(0, 0, obs_data.obstacle_theta);
//     // 多边形
//     for (size_t i = 0; i < obs_data.polygon_points.size(); i++)
//     {
//       object.shape.footprint.points[i].x = obs_data.polygon_points[i].x();
//       object.shape.footprint.points[i].y = obs_data.polygon_points[i].y();
//     }

//     object.shape.dimensions.x = obs_data.obstacle_length;
//     object.shape.dimensions.y = obs_data.obstacle_width;
//     obs_arr_.objects.emplace_back(object);
//     return true;
//   }
//   else
//   {
//     return false;
//   }
// }

// 3.0
void GetObstacle::vehicleDataMaintenance(const common::Mqtt2Planning &mqtt_data)
{
  for (int i = 0; i < mqtt_data.sub_vehicle.size(); i++)
  {
    // auto time = ros::Time::now();
    vehicle_data_map_[mqtt_data.sub_vehicle[i].frame_id] = mqtt_data.sub_vehicle[i];
  }
}

// 3.0
//  计算路径总长度
double GetObstacle::calculatePathLength(const std::vector<common::TrajectoryPoint> &trajectory)
{
  double length = 0.0;
  if (trajectory.size() < 2)
    return 0.0;

  for (size_t i = 1; i < trajectory.size(); i++)
  {
    PPose cur_point(trajectory[i].x, trajectory[i].y, 0.0);
    PPose last_point(trajectory[i - 1].x, trajectory[i - 1].y, 0.0);

    length += Math::GeometricMethod::distanceBetweenPoints(cur_point, last_point);
  }
  return length;
}

// 3.0
bool GetObstacle::checkMoving(const common::VehicleType &last_data,
                              const common::VehicleType &cur_data)
{
  const double DISTANCE_THRESHOLD = 0.5;    // 移动距离阈值 (米)
  const double PATH_CHANGE_THRESHOLD = 1.0; // 路径长度变化阈值 (米)
  const double SPEED_THRESHOLD = 0.2;       // 速度阈值 (米/秒)

  // 方法1: 检查速度是否超过阈值
  if (std::abs(cur_data.vel) > SPEED_THRESHOLD)
  {
    return true;
  }

  // 方法2: 检查路径变化
  if (!cur_data.unreached_trajectory.empty() && !last_data.unreached_trajectory.empty())
  {
    // 检查第一个点是否移动

    PPose cur_point(cur_data.unreached_trajectory[0].x, cur_data.unreached_trajectory[0].y, 0.0);
    PPose last_point(last_data.unreached_trajectory[0].x, last_data.unreached_trajectory[0].y, 0.0);

    double first_point_dist = Math::GeometricMethod::distanceBetweenPoints(cur_point, last_point);

    if (first_point_dist > DISTANCE_THRESHOLD)
    {
      return true;
    }

    // 检查路径长度变化
    double current_path_length = calculatePathLength(cur_data.unreached_trajectory);
    double last_path_length = calculatePathLength(last_data.unreached_trajectory);
    double path_length_diff = std::abs(current_path_length - last_path_length);

    if (path_length_diff > PATH_CHANGE_THRESHOLD)
    {
      return true;
    }
  }

  // // 方法3: 检查路径点序列是否变化
  // if (cur_data.unreached_trajectory.size() != last_data.unreached_trajectory.size())
  // {
  //   return true;
  // }
  // for (size_t i = 0; i < cur_data.unreached_trajectory.size() && i < last_data.unreached_trajectory.size(); i++)
  // {
  //   double dist = distanceBetweenPoints(
  //       current_status.unreached_trajectory[i].position,
  //       record.last_unreached_trajectory[i]);
  //   if (dist > DISTANCE_THRESHOLD)
  //   {
  //     return true;
  //   }
  // }

  return false;
}

// 3.0
bool GetObstacle::mqttToObs(const common::Mqtt2Planning &mqtt_data, const double extend_len)
{
  bool result = false;
  // 更新其他车辆状态（时间）
  vehicleDataMaintenance(mqtt_data);

  // std::cout << "mqtt_data.size(): " << vehicle_data_map_.size() << std::endl;

  auto cur_time = ros::Time::now();
  std::vector<std::string> offline_vehcle;
  for (const auto &vehicle : vehicle_data_map_)
  {
    if ((cur_time - vehicle.second.header.stamp).toSec() > 60.0) // test_delete
    {
      // 认为已经离线太久，不转为障碍物
      offline_vehcle.emplace_back(vehicle.first);
      continue;
    }

    // std::cout << "=====++++++vehicle.id():  " << vehicle.first << std::endl;

    // 是否卡住判断
    bool is_moving = vehicle.second.vel > 0.2 ? true : false;
    // std::cout << "is_moving: " << is_moving << std::endl;
    if (last_path_map_.find(vehicle.first) == last_path_map_.end())
    {
      last_path_map_[vehicle.first] = vehicle.second;
    }
    else
    {
      // if ((vehicle.second.header.stamp - last_path_map_[vehicle.first].header.stamp).toSec() > 1.0)
      // {
      is_moving = checkMoving(last_path_map_[vehicle.first], vehicle.second);
      // }
      if (is_moving)
      {
        last_path_map_[vehicle.first] = vehicle.second;
      }
    }

    if ((cur_time - vehicle.second.header.stamp).toSec() > 30.0) // test_delete
    {
      // 认为已经离线
      obs_handle_->updataMqtt(vehicle.second, is_moving, false);
    }
    else
    {
      obs_handle_->updataMqtt(vehicle.second, is_moving, true);
    }
    if (obs_handle_->init(extend_len))
    {
      // 填充至类数组
      auto obs_data = obs_handle_->get_obsdata();
      // Obstacle obs_data ;

      all_obs_.emplace_back(obs_data);
      // std::vector<Vec2d> corner = obs_data.polygon_points;
      // corner.emplace_back(obs_data.polygon_points[0]);
      // trucks_current_corner_.emplace_back(corner);

      // // 若障碍物在移动，且有路径，则将终点的轮廓添加至搜索障碍物
      // if (!obs_data.end_polygon_points.empty() && obs_data.is_moving)
      // {
      //   std::vector<Vec2d> end_corner = obs_data.end_polygon_points;
      //   end_corner.emplace_back(obs_data.end_polygon_points[0]);
      //   trucks_end_corner_.emplace_back(end_corner);
      // }

      auto obs_polygon = obs_data.polygon_points;
      if (extend_len > 0.1)
      {
        obs_polygon = obs_data.start_polygon_points;
      }
      // 填充普通数组，用于可视化
      object_msgs::DynamicObject object;
      // object.shape.footprint.points.resize(obs_data.polygon_points.size());
      object.shape.footprint.points.resize(obs_polygon.size());
      object.id = obs_data.obstacle_id;
      object.semantic.type = obs_data.obstacle_type;
      object.shape.type = obs_data.obstacle_shape;
      object.state.pose_covariance.pose.position.x = obs_data.centerpoint.position.x;
      object.state.pose_covariance.pose.position.y = obs_data.centerpoint.position.y;
      object.state.pose_covariance.pose.position.z = obs_data.centerpoint.position.z;
      object.state.pose_covariance.pose.orientation = tf::createQuaternionMsgFromRollPitchYaw(0, 0, obs_data.obstacle_theta);
      // 多边形
      for (size_t i = 0; i < obs_polygon.size(); i++)
      {
        object.shape.footprint.points[i].x = obs_polygon[i].x();
        object.shape.footprint.points[i].y = obs_polygon[i].y();
      }

      object.shape.dimensions.x = obs_data.obstacle_length;
      object.shape.dimensions.y = obs_data.obstacle_width;
      obs_arr_.objects.emplace_back(object);
      result = true;
    }
  }

  // 删除已经离线太久的车辆数据
  for (const auto &vehicle : offline_vehcle)
  {
    vehicle_data_map_.erase(vehicle);
  }

  // std::cout << "all_obs_.size(): " << all_obs_.size() << std::endl;

  return result;
}

bool GetObstacle::obsArrayToObs(const object_msgs::DynamicObjectArray &msgs, ros::Time timestamp)
{

  for (const auto obs : msgs.objects)
  {

    // auto obs_handle = std::make_shared<ObstacleHandle>(obs, msgs.header.stamp);
    obs_handle_->updataObs(obs, msgs.header.stamp);
    if (obs_handle_->init())
    {

      // 填充至类数组
      auto obs_data = obs_handle_->get_obsdata();
      // Obstacle obs_data ;

      all_obs_.emplace_back(obs_data);

      // 填充普通数组，用于可视化：与 MQTT 路径一致，放转换后的多边形
      // （含车辆类障碍的 6 顶点速度扫掠延长），RViz 所见即搜索所用
      object_msgs::DynamicObject object;
      object.shape.footprint.points.resize(obs_data.polygon_points.size());
      object.id = obs_data.obstacle_id;
      object.semantic.type = obs_data.obstacle_type;
      object.shape.type = obs_data.obstacle_shape;
      object.state.pose_covariance.pose.position.x = obs_data.centerpoint.position.x;
      object.state.pose_covariance.pose.position.y = obs_data.centerpoint.position.y;
      object.state.pose_covariance.pose.position.z = 0;
      object.state.pose_covariance.pose.orientation =
          tf::createQuaternionMsgFromRollPitchYaw(0, 0, obs_data.obstacle_theta);
      for (size_t i = 0; i < obs_data.polygon_points.size(); ++i)
      {
        object.shape.footprint.points[i].x = obs_data.polygon_points[i].x();
        object.shape.footprint.points[i].y = obs_data.polygon_points[i].y();
      }
      object.shape.dimensions.x = obs_data.obstacle_length;
      object.shape.dimensions.y = obs_data.obstacle_width;
      obs_arr_.objects.emplace_back(object);
    }
  }

  return true;
}

// bool GetObstacle::setAllObstacles()
// {
//   bool result = false;
//   all_obs_.clear();
//   trucks_corner_.clear();
//   obs_arr_.objects.clear();
//   obs_id_ = "no_obs_id";
//   obs_start_s_ = 0.0;
//   obs_end_s_ = 0.0;
//   obs_start_l_ = 0.0;
//   obs_end_l_ = 0.0;

//   // obs_handle_ = std::make_unique<ObstacleHandle>();

//   // truck1转换
//   if (get_truck1_)
//   {
//     // 避免读取truck_data时，与数据写入发生冲突
//     // std::lock_guard<std::mutex> lock(data_mutex);
//     if (truckToObs(truck1_data_, "mqtt_truck_1"))
//     {
//       result = true;
//     }
//     // else
//     // {
//     //   result = false;
//     // }
//     if ((ros::Time::now() - truck1_time_).toSec() > 30.0)
//       get_truck1_ = false;
//     // get_truck1_ = false;
//   }

//   // truck2转换
//   if (get_truck2_)
//   {
//     // std::lock_guard<std::mutex> lock(data_mutex);
//     if (truckToObs(truck2_data_, "mqtt_truck_2"))
//     {
//       result = true;
//     }
//     // else
//     // {
//     //   result = false;
//     // }
//     // get_truck2_ = false;
//     if ((ros::Time::now() - truck2_time_).toSec() > 30.0)
//       get_truck2_ = false;
//   }

//   // truck3转换
//   if (get_truck3_)
//   {
//     // std::lock_guard<std::mutex> lock(data_mutex);
//     if (truckToObs(truck3_data_, "mqtt_truck_3"))
//     {
//       result = true;
//     }
//     // else
//     // {
//     //   result = false;
//     // }
//     // get_truck3_ = false;
//     if ((ros::Time::now() - truck3_time_).toSec() > 30.0)
//       get_truck3_ = false;
//   }
//   // 感知障碍物

//   if (get_obs_)
//   {
//     std::lock_guard<std::mutex> lock(data_mutex);

//     if (obsArrayToObs(obs_data_, obs_data_.header.stamp))
//     {
//       result = true;
//     }

//     // else
//     // {
//     //   result = false;
//     // }
//     // std::cout << "dddddddddddd" << std::endl;
//     if ((ros::Time::now() - obs_time_).toSec() > 10.0)
//       get_obs_ = false;
//   }

//   // 可视化
//   // if (result)
//   // {
//   //   visualization(obs_arr_);
//   // }
//   return result;
// }

// 3.0版本
bool GetObstacle::setAllObstacles(const double extend_len)
{
  bool result = false;
  all_obs_.clear();
  trucks_current_corner_.clear();
  trucks_end_corner_.clear();
  obs_arr_.objects.clear();
  obs_id_ = "no_obs_id";
  obs_start_s_ = 0.0;
  obs_end_s_ = 0.0;
  obs_start_l_ = 0.0;
  obs_end_l_ = 0.0;

  // 虚拟障碍物暂时关闭：不再注入固定 id=5558 的测试障碍。
  // 需要恢复时取消下面两行注释即可。
  // auto virtual_obs = addVirtualObs();
  // all_obs_.emplace_back(virtual_obs);
  if (!all_obs_.empty())
  {
    result = true;
  }

  // mqtt转换
  if (get_mqtt_)
  {
    // std::lock_guard<std::mutex> lock(data_mutex);
    if (mqttToObs(mqtt_data_, extend_len))
    {
      result = true;
      // std::cout << "result: " << result << std::endl;
    }
    if ((ros::Time::now() - mqtt_time_).toSec() > 15.0)
      get_mqtt_ = false;
    // get_truck1_ = false;
  }

  // 感知障碍物

  if (get_obs_)
  {
    std::lock_guard<std::mutex> lock(data_mutex);

    if (obsArrayToObs(obs_data_, obs_data_.header.stamp))
    {
      result = true;
    }
    if ((ros::Time::now() - obs_time_).toSec() > 30.0)
      get_obs_ = false;
  }

  //   // 可视化
  // if (result)
  // {
  //   visualization(obs_arr_);
  // }

  return result;
}

void GetObstacle::visualization_obs()
{
  color_num_ = 0;
  visualization(obs_arr_, obs_id_);
}

// 回调，获得障碍物信息
/*
说明：这里的障碍物信息暂时和感知模块传过来的不一样
*/
void GetObstacle::setObstacles(const object_msgs::DynamicObjectArray &msgs)
{
  all_obs_array = msgs;
  /*---------------------------------------获取障碍物信息----------------------------------------*/
  //   if (msgs->objects.size() > 0) // 如果感知有识别到障碍物
  //   {
  //     AllObstacle.clear(); // 每次接受障碍物的时候，清空，更新
  //     //AllObstacle = history_obs;
  //     //history_obs.clear();
  //       //       for (size_t i = 0; i < history_obs.size(); i++)
  //       //   {
  //       //     AllObstacle.push_back(history_obs[i]);
  //       //   }
  //       // history_obs.clear();

  //     // 存到AllObstacle
  //     int id = 0;

  //     for (size_t i = 0; i < msgs->objects.size(); i++)
  //     {
  //       id ++;
  //       Obstacle obs;
  //       /*-------------------------------------每种形状都有的基本信息----------------------------------------*/
  //       // 中心点
  //       obs.centerpoint.position.x = msgs->objects[i].state.pose_covariance.pose.position.x ;
  //       obs.centerpoint.position.y = msgs->objects[i].state.pose_covariance.pose.position.y ;
  //       obs.centerpoint.position.z = 0; // 压缩二维
  //       // std::cout << "position:" << obs.centerpoint.position.x << "," << obs.centerpoint.position.y<< "\n";
  //       obs.obstacle_id =  msgs->objects[i].id;              // id

  //       obs.obstacle_type = msgs->objects[i].semantic.type; // 类型

  //       obs.obstacle_type = 1; // 类型

  //       obs.obstacle_shape = msgs->objects[i].shape.type;   // 形状

  //       obs.obstacle_shape = 0;   // 形状

  //       // 朝向(要根感知确认一下)

  //   double d1 = sqrt(pow(msgs->objects[i].shape.footprint.points[0].x - msgs->objects[i].shape.footprint.points[1].x, 2) + pow(msgs->objects[i].shape.footprint.points[0].y - msgs->objects[i].shape.footprint.points[1].y, 2) );
  //   double d2 = sqrt(pow(msgs->objects[i].shape.footprint.points[1].x - msgs->objects[i].shape.footprint.points[2].x, 2) + pow(msgs->objects[i].shape.footprint.points[1].y - msgs->objects[i].shape.footprint.points[2].y, 2) );
  //   double obs_yaw;
  // if (d1 > d2 )
  // {
  // obs_yaw = atan2(msgs->objects[i].shape.footprint.points[0].y - msgs->objects[i].shape.footprint.points[1].y, msgs->objects[i].shape.footprint.points[0].x - msgs->objects[i].shape.footprint.points[1].x);
  // }
  // else
  // {
  // obs_yaw = atan2(msgs->objects[i].shape.footprint.points[1].y - msgs->objects[i].shape.footprint.points[2].y, msgs->objects[i].shape.footprint.points[1].x - msgs->objects[i].shape.footprint.points[2].x);
  // }

  //       obs.obstacle_theta = obs_yaw;
  //       //std::cout << 'theta:' << obs_yaw << ',' <<  tf::getYaw(msgs->objects[i].state.pose_covariance.pose.orientation) << std::endl;

  //      //obs.obstacle_theta = tf::getYaw(msgs->objects[i].state.pose_covariance.pose.orientation);

  //       // 时间戳
  //       //obs.timestamp_ = msgs->header.stamp;
  //        obs.timestamp_ = ros::Time::now();
  //       // 线速度
  //      // obs.obstacle_velocity = msgs->objects[i].state.twist_covariance.twist.linear.x;
  //           obs.obstacle_velocity = 0;

  //       // 加速度
  //       obs.obstacle_acc = 0;
  //       // 动态障碍物预测轨迹
  //       // if (obs.obstacle_velocity > 0.2) // 动态障碍物
  //       // {
  //       //   oba.Generater_Trajectory(obs.trajectory_prediction, obs.centerpoint,
  //       //                            Config_.dynamic_obs_predict_time, obs.obstacle_theta, obs.obstacle_velocity, obs.obstacle_acc);
  //       // }
  //       /*--------------------------------------不同形状有差别的信息-----------------------------------------*/
  //       if (true) // 方形
  //       {
  //         obs.pinnacle.poses.clear(); // 顶点暂时为空
  //         // obs.obstacle_radius =
  //         //     sqrt(pow(msgs->objects[i].shape.dimensions.x, 2) + pow(msgs->objects[i].shape.dimensions.y, 2)) / 2;
  //         // // 长和宽
  //         // obs.obstacle_length = msgs->objects[i].shape.dimensions.x;
  //         // obs.obstacle_width = msgs->objects[i].shape.dimensions.y;
  //         // obs.obstacle_height = msgs->objects[i].shape.dimensions.z;

  //         for (size_t j = 0; j < msgs->objects[i].shape.footprint.points.size(); j++)
  //         {
  //           geometry_msgs::Pose sds;
  //           sds.position.x = msgs->objects[i].shape.footprint.points[j].x;
  //           sds.position.y = msgs->objects[i].shape.footprint.points[j].y;
  //           sds.position.z = 0; // 压缩二维
  //           obs.pinnacle.poses.push_back(sds);
  //           obs.polygon_points.push_back(Vec2d(msgs->objects[i].shape.footprint.points[j].x, msgs->objects[i].shape.footprint.points[j].y));
  //         }
  //         // 半径为0
  //         obs.obstacle_radius = 0;
  //         // 长和宽（假设）
  //         obs.obstacle_length = msgs->objects[i].shape.dimensions.x;
  //         obs.obstacle_width = msgs->objects[i].shape.dimensions.y;
  //         obs.obstacle_height = msgs->objects[i].shape.dimensions.z;

  //       }

  //       // if (msgs->objects[i].shape.type == 0) // 方形
  //       // {
  //       //   obs.pinnacle.poses.clear(); // 顶点暂时为空
  //       //   obs.obstacle_radius =
  //       //       sqrt(pow(msgs->objects[i].shape.dimensions.x, 2) + pow(msgs->objects[i].shape.dimensions.y, 2)) / 2;
  //       //   // 长和宽
  //       //   obs.obstacle_length = msgs->objects[i].shape.dimensions.y;
  //       //   obs.obstacle_width = msgs->objects[i].shape.dimensions.x;
  //       //   obs.obstacle_height = msgs->objects[i].shape.dimensions.z;
  //       // }
  //       // else if (msgs->objects[i].shape.type == 1) // 圆柱体
  //       // {
  //       //   obs.obstacle_radius = msgs->objects[i].shape.dimensions.x; // 半径
  //       //   // 顶点
  //       //   obs.pinnacle.poses.clear();
  //       //   PPoint ob_center(obs.centerpoint.position.x, obs.centerpoint.position.y);
  //       //   oba.CalculateCarBoundaryPoint(1, 1, ob_center, obs.obstacle_theta, ob_left_front, ob_left_buttom,
  //       //                                 ob_right_buttom, ob_right_front);
  //       //   // oba.visualization_points(ob_left_front, ob_left_buttom, ob_right_buttom, ob_right_front);//显示障碍物顶点

  //       //   std::vector<PPoint> ob_vector;
  //       //   ob_vector.emplace_back(ob_right_front);  // 右下角
  //       //   ob_vector.emplace_back(ob_left_buttom);  // 右上角
  //       //   ob_vector.emplace_back(ob_left_front);   // 左上角
  //       //   ob_vector.emplace_back(ob_right_buttom); // 左下角
  //       //   for (size_t j = 0; j < ob_vector.size(); j++)
  //       //   {
  //       //     geometry_msgs::Pose sds;
  //       //     sds.position.x = ob_vector[j].x;
  //       //     sds.position.y = ob_vector[j].y;
  //       //     sds.position.z = 0; // 压缩二维
  //       //     obs.pinnacle.poses.push_back(sds);
  //       //     obs.polygon_points.push_back(Vec2d(ob_vector[j].x, ob_vector[j].y));
  //       //   }
  //       //   // 长和宽（假设）
  //       //   obs.obstacle_length = msgs->objects[i].shape.dimensions.x;
  //       //   obs.obstacle_width = msgs->objects[i].shape.dimensions.y;
  //       //   obs.obstacle_height = msgs->objects[i].shape.dimensions.z;
  //       // }
  //       // else if (msgs->objects[i].shape.type == 2) // 多边形:未知
  //       // {
  //       //   // 顶点
  //       //   obs.pinnacle.poses.clear();
  //       //   for (size_t j = 0; j < msgs->objects[i].shape.footprint.points.size(); j++)
  //       //   {
  //       //     geometry_msgs::Pose sds;
  //       //     sds.position.x = msgs->objects[i].shape.footprint.points[j].x;
  //       //     sds.position.y = msgs->objects[i].shape.footprint.points[j].y;
  //       //     sds.position.z = 0; // 压缩二维
  //       //     obs.pinnacle.poses.push_back(sds);
  //       //     obs.polygon_points.push_back(Vec2d(msgs->objects[i].shape.footprint.points[j].x, msgs->objects[i].shape.footprint.points[j].y));
  //       //   }
  //       //   // 半径为0
  //       //   obs.obstacle_radius = 0;
  //       //   // 长和宽（假设）
  //       //   obs.obstacle_length = msgs->objects[i].shape.dimensions.x;
  //       //   obs.obstacle_width = msgs->objects[i].shape.dimensions.y;
  //       //   obs.obstacle_height = msgs->objects[i].shape.dimensions.z;
  //       // }
  //       AllObstacle.push_back(obs);

  // visualization(msgs);
  //   }
  // }
}

// void GetObstacle::setObstaclesFromCarla(const derived_object_msgs::ObjectArray::ConstPtr &msgs)
// {
//   if (msgs->objects.size() > 0) // 如果感知有识别到障碍物
//   {
//     // std::cout << msgs->objects.size() << "\n";
//     AllObstacle.clear(); // 每次接受障碍物的时候，清空，更新
//     // 存到AllObstacle
//     for (size_t i = 0; i < msgs->objects.size(); i++)
//     {
//       Obstacle obs;
//       /*-------------------------------------每种形状都有的基本信息----------------------------------------*/
//       // 中心点
//       obs.centerpoint.position.x = msgs->objects[i].pose.position.x;
//       obs.centerpoint.position.y = msgs->objects[i].pose.position.y;
//       obs.centerpoint.position.z = msgs->objects[i].pose.position.z;
//       obs.obstacle_id = std::to_string(msgs->objects[i].id);
//       obs.obstacle_type = msgs->objects[i].CLASSIFICATION_CAR; // 类型
//       obs.obstacle_shape = msgs->objects[i].shape.BOX;         // 形状
//       // 朝向(要根感知确认一下)
//       obs.obstacle_theta = tf::getYaw(msgs->objects[i].pose.orientation);
//       // 时间戳
//       obs.timestamp_ = msgs->header.stamp;
//       // 线速度,只考虑车的正前方方向的速度
//       obs.obstacle_velocity = msgs->objects[i].twist.linear.x;
//       // 加速度,只考虑车的正前方方向的加速度
//       obs.obstacle_acc = msgs->objects[i].accel.linear.x;
//       // std::cout << "x:" << msgs->objects[i].twist.linear.x << "\n";

//       // /*--------------------------------------有效区域的构建--------------------------------------*/
//       // //在有效范围内的所有障碍物
//       // PPoint center(ego_pos.first + eff_dis * cos(ego_head), ego_pos.second + eff_dis * sin(ego_head));
//       // oba.CalculateCarBoundaryPoint(eff_length, eff_width, center, ego_head, front_left, back_left, back_right,
//       //                               front_right);
//       // oba.visualization(center, ego_head, eff_length, eff_width); //显示有效区域
//       // /*---------------------------------------过滤不在有效区域的障碍物-------------------------------------------*/
//       // PPoint centerpoint(obs.centerpoint.position.x, obs.centerpoint.position.y);
//       // if (oba.Inside_rectangle(front_left, back_left, back_right, front_right, centerpoint) == false)
//       // {
//       //   continue; //跳过这个障碍物，进入下一个
//       // }

//       // 动态障碍物预测轨迹
//       if (obs.obstacle_velocity > 0.2) // 动态障碍物
//       {
//         oba.Generater_Trajectory(obs.trajectory_prediction, obs.centerpoint,
//                                  Config_.dynamic_obs_predict_time, obs.obstacle_theta, obs.obstacle_velocity, obs.obstacle_acc);
//       }
//       /*-------------------------------------只考虑BOX的车----------------------------------------*/
//       // 半径为0
//       obs.obstacle_radius = 0;
//       // 长,宽,高
//       if (msgs->objects[i].shape.dimensions.size() == 3)
//       {
//         obs.obstacle_length = msgs->objects[i].shape.dimensions[0];
//         obs.obstacle_width = msgs->objects[i].shape.dimensions[1];
//         obs.obstacle_height = msgs->objects[i].shape.dimensions[2];
//       }
//       else
//       {
//         obs.obstacle_length = 0.1;
//         obs.obstacle_width = 0.1;
//         obs.obstacle_height = 0;
//       }
//       // 顶点
//       obs.pinnacle.poses.clear();

//       PPoint ob_center(obs.centerpoint.position.x, obs.centerpoint.position.y);
//       oba.CalculateCarBoundaryPoint(obs.obstacle_length, obs.obstacle_width, ob_center, obs.obstacle_theta,
//                                     ob_left_front, ob_left_buttom, ob_right_buttom, ob_right_front);
//       // oba.visualization_points(ob_left_front, ob_left_buttom, ob_right_buttom, ob_right_front);

//       std::vector<PPoint> ob_vector;
//       ob_vector.emplace_back(ob_right_front);  // 右下角
//       ob_vector.emplace_back(ob_left_front);   // 左上角
//       ob_vector.emplace_back(ob_left_buttom);  // 右上角
//       ob_vector.emplace_back(ob_right_buttom); // 左下角

//       for (size_t j = 0; j < ob_vector.size(); j++)
//       {
//         geometry_msgs::Pose sds;
//         sds.position.x = ob_vector[j].x;
//         sds.position.y = ob_vector[j].y;
//         sds.position.z = 0; // 压缩二维
//         obs.pinnacle.poses.push_back(sds);
//         obs.polygon_points.push_back(Vec2d(ob_vector[j].x, ob_vector[j].y));
//       }

//       AllObstacle.push_back(obs);
//     }
//   }
// }

void Obstacle::SetSLBoundary(SL_Boundary &sl_boundary) // Lattice专用
{
  sl_boundary_ = std::move(sl_boundary);
}
void Obstacle::SetSTBoundary(ST_Boundary &st_boundary) // Lattice专用
{
  path_st_boundary_ = std::move(st_boundary);
}
const SL_Boundary &Obstacle::PerceptionSLBoundary() const
{
  return sl_boundary_;
}
const ST_Boundary &Obstacle::path_st_boundary() const
{
  return path_st_boundary_;
}

bool Obstacle::IsStatic() const
{
  return obstacle_velocity < 0.2;
}
bool Obstacle::IsVirtual() const
{
  return false; // 假设都不是虚拟的
}

bool Obstacle::HasTrajectory() const
{
  return !(trajectory_prediction.trajectory_point_size() == 0); // 没有预测轨迹就是静态障碍物
}

const ObjectDecisionType &Obstacle::LongitudinalDecision() const
{
  return longitudinal_decision_;
}

void Obstacle::SetLongitudinalDecision(ObjectNudge::Type type)
{
  longitudinal_decision_.nudge_.type = type;
}

void Obstacle::SetLateralDecision()
{
  if (sl_boundary_.start_l_ > 0) // 障碍物在左边，EM专用
  {
    lateral_decision_.nudge_.type = ObjectNudge::Type::RIGHT_NUDGE;
  }
  if (sl_boundary_.end_l_ < 0) // 障碍物在右边，EM专用
  {
    lateral_decision_.nudge_.type = ObjectNudge::Type::LEFT_NUDGE;
  }
  if (sl_boundary_.end_l_ > -Config_.FLAGS_numerical_epsilon && sl_boundary_.start_l_ < Config_.FLAGS_numerical_epsilon)
  {
    lateral_decision_.nudge_.type = ObjectNudge::Type::NO_NUDGE;
  }
}

const ObjectDecisionType &Obstacle::LateralDecision() const
{
  return lateral_decision_;
}
bool Obstacle::HasLateralDecision() const
{
  return lateral_decision_.object_tag_case() != ObjectDecisionType::Type::OBJECT_TAG_NOT_SET;
}

bool Obstacle::HasLongitudinalDecision() const
{
  return longitudinal_decision_.object_tag_case() != ObjectDecisionType::Type::OBJECT_TAG_NOT_SET;
}

Box2d Obstacle::PerceptionBoundingBox() const
{
  // 必须在订阅之后调用
  return Box2d({centerpoint.position.x, centerpoint.position.y}, obstacle_theta, obstacle_length, obstacle_width);
}

Box2d Obstacle::GetBoundingBox(const TrajectoryPoint &point) const
{
  return Box2d({point.x, point.y}, point.theta, obstacle_length,
               obstacle_width);
}

// 获得障碍物在当前时刻的TrajectoryPoint,为了求GetBoundingBox
TrajectoryPoint Obstacle::GetPointAtTime(const double relative_time) const
{
  const auto &points = trajectory_prediction.trajectory_point();
  // std::cout<<"points.size():"<<points.size()<<"\n";
  if (points.size() < 2) // 认为是静态障碍物
  {
    TrajectoryPoint point;
    point.set_x(centerpoint.position.x);
    point.set_y(centerpoint.position.y);
    point.set_z(0);
    point.set_theta(obstacle_theta);
    point.set_s(0.0);
    point.set_kappa(0.0);
    point.set_dkappa(0.0);
    point.set_v(0.0);
    point.set_a(0.0);
    point.set_relative_time(0.0);
    return point;
  }
  else // 认为是一个运动的障碍物
  {
    for (size_t i = 0; i < points.size(); i++)
    {
      if (points[i].has_path_point() == false)
      {
        // std::cout << "has_path_point_:" << i << ","
        //           << "x:" << points[i].x << ","
        //           << "y:" << points[i].y << "\n";
      }
    }
    if (relative_time >= points.back().relative_time)
    {
      return points.back();
    }

    auto comp = [](const TrajectoryPoint p, const double time)
    {
      return p.relative_time < time;
    };

    auto it_lower = std::lower_bound(points.begin(), points.end(), relative_time, comp);
    if (it_lower == points.begin())
    {
      return points.front();
    }
    else if (it_lower == points.end())
    {
      return points.back();
    }
    return common::math::InterpolateUsingLinearApproximation(*(it_lower - 1), *it_lower, relative_time);
  }
}

const common::math::Polygon2d &Obstacle::PerceptionPolygon() const
{
  return perception_polygon_;
}

// 障碍物处理类的函数实现------------------------------------------

// void ObstacleHandle::updataTruck(const mqtt::GPSData &obs_gps, const std::string obs_id)
// {
//   obs_gps_ = obs_gps;
//   obs_id_ = obs_id;
//   is_truck_ = true;
// }

// 3.0
void ObstacleHandle::updataMqtt(const common::VehicleType &vehicle_obs, const bool is_moving,
                                const bool is_online)
{
  vehicle_obs_ = vehicle_obs;
  is_mqtt_ = true;
  is_online_ = is_online;
  is_moving_ = is_moving;
}

void ObstacleHandle::updataObs(const object_msgs::DynamicObject &msgs, ros::Time timestamp)
{
  other_obs_ = msgs;
  timestamp_ = timestamp;
  is_mqtt_ = false;
  // is_truck_ = false;
}

// bool ObstacleHandle::init()
// {
//   if (is_truck_)
//   {
//     return calTruckData();
//   }
//   else
//   {
//     return calObsData();
//   }
//   return true;
// }

// 3.0
bool ObstacleHandle::init(const double extend_len)
{
  if (is_mqtt_)
  {
    return calMqttData(extend_len);
  }
  else
  {
    return calObsData();
  }
  return true;
}

// // 计算MQTT其他矿卡
// bool ObstacleHandle::calTruckData()
// {
//   // 填充ID

//   obs_.obstacle_id = obs_id_;
//   // 填充障碍物类型
//   obs_.obstacle_type = 2;
//   // 填充障碍物形状
//   obs_.obstacle_shape = 0;
//   // 填充几何中心点
//   PPose center = Math::GeometricMethod::calCenterPoint(obs_gps_.position[0], obs_gps_.position[1],
//                                                       obs_gps_.position[3] / 57.3, 9.65, 2.835);

//   obs_.centerpoint.position.x = center.x;
//   obs_.centerpoint.position.y = center.y;
//   obs_.centerpoint.position.z = 0;
//   // obs_.centerpoint.rotation = tf::createQuaternionMsgFromRollPitchYaw(0, 0, center.heading);

//   // 填充顶点信息
//   // PPose front_left, back_left, back_right, front_right;
//   // Math::GeometricMethod::CalculateCarBoundaryPoint(9.65, 4.36, center, front_left,
//   //                                                 back_left, back_right, front_right);
//   //                         std::cout << front_left.x << "," << front_left.y << std::endl;

//   // geometry_msgs::Pose pose_tmp1, pose_tmp2, pose_tmp3, pose_tmp4;
//   // // 左下角（车辆右后角）
//   // pose_tmp1.position.x = back_right.x;
//   // pose_tmp1.position.y = back_right.y;
//   // pose_tmp1.position.z = 0; // 压缩二维
//   // obs_.pinnacle.poses.push_back(pose_tmp1);
//   // obs_.polygon_points.push_back(Vec2d(back_right.x, back_right.y));

//   // // 左上角（车辆左后角）
//   // pose_tmp2.position.x = back_left.x;
//   // pose_tmp2.position.y = back_left.y;
//   // pose_tmp2.position.z = 0; // 压缩二维
//   // obs_.pinnacle.poses.push_back(pose_tmp2);
//   // obs_.polygon_points.push_back(Vec2d(back_left.x, back_left.y));

//   // // 右上角（车辆左前角）
//   // pose_tmp3.position.x = front_left.x;
//   // pose_tmp3.position.y = front_left.y;
//   // pose_tmp3.position.z = 0; // 压缩二维
//   // obs_.pinnacle.poses.push_back(pose_tmp3);
//   // obs_.polygon_points.push_back(Vec2d(front_left.x, front_left.y));

//   // // 右上角（车辆右前角）
//   // pose_tmp4.position.x = front_right.x;
//   // pose_tmp4.position.y = front_right.y;
//   // pose_tmp4.position.z = 0; // 压缩二维
//   // obs_.pinnacle.poses.push_back(pose_tmp4);
//   // obs_.polygon_points.push_back(Vec2d(front_right.x, front_right.y));
//   // 填充几何信息 (后续读取配置文件)
//   obs_.obstacle_radius = 0;
//   obs_.obstacle_length = 9.65;
//   obs_.obstacle_width = 4.36;
//   obs_.obstacle_height = 3;
//   TrajectoryPoint p_center;
//   p_center.x = center.x;
//   p_center.y = center.y;
//   p_center.theta = obs_gps_.position[3] / 57.3;
//   Box2d box = obs_.GetBoundingBox(p_center);
//   obs_.polygon_points = box.get_corners();
//   // 填充速度
//   // obs_.obstacle_velocity = obs_gps_.velocity;
//   obs_.obstacle_velocity = 0;

//   // 填充加速度
//   obs_.obstacle_acc = obs_gps_.acceleration[1];
//   // obs_.obstacle_acc = 0;

//   // 填充障碍物朝向
//   obs_.obstacle_theta = obs_gps_.position[3] / 57.3;

//   // 填充预测轨迹
//   // if (obs_.obstacle_velocity > 0.2)
//   // {
//   // oba_.Generater_Trajectory(obs_.trajectory_prediction, obs_.centerpoint,
//   //                           Config_.dynamic_obs_predict_time, obs_.obstacle_theta, obs_.obstacle_velocity, obs_.obstacle_acc);
//   // }

//   // 填充时间
//   obs_.timestamp_ = ros::Time::now();
//   return true;
// }

// 3.0
bool ObstacleHandle::calMqttData(const double extend_len)
{
  // 填充时间戳
  obs_.timestamp_ = vehicle_obs_.header.stamp;

  // 离线时间（若离线则赋值为最后一次收到消息的时间）
  obs_.offline_time = is_online_ ? ros::TIME_MIN : vehicle_obs_.header.stamp;

  // 移动状态
  obs_.is_moving = is_moving_;

  // 填充ID
  obs_.obstacle_id = vehicle_obs_.frame_id;

  // 填充速度
  obs_.obstacle_velocity = vehicle_obs_.vel;
  // obs_.obstacle_velocity = 0;

  // 填充加速度
  obs_.obstacle_acc = vehicle_obs_.acc;
  // obs_.obstacle_acc = 0;

  double obs_v = vehicle_obs_.vel;
  // 速度扫掠延长秒数参数化（参数表 obstacle_extend_time_mqtt_sec）
  double extend_length =
      std::abs(obs_v * Config_.obstacle_extend_time_mqtt_sec);

  obs_.obstacle_pose_x = vehicle_obs_.vehicle_pose.position_x;
  obs_.obstacle_pose_y = vehicle_obs_.vehicle_pose.position_y;
  // 填充障碍物朝向
  obs_.obstacle_theta = vehicle_obs_.vehicle_pose.heading / 57.3;

  // 填充障碍物类型
  // 填充障碍物形状
  obs_.obstacle_length = 0.0; // 通过配置文件读取
  obs_.obstacle_width = 0.0;
  obs_.obstacle_radius = 0.0;
  obs_.obstacle_height = 0.0;
  obs_.obstacle_rear_to_back = 0.0;
  obs_.obstacle_rear_to_front = 0.0;

  if (vehicle_obs_.frame_id.find("truck") != std::string::npos)
  {
    obs_.obstacle_type = 1;
    obs_.obstacle_shape = 0;
    obs_.obstacle_length = Config_.FLAGS_vehicle_length + extend_length + extend_len;
    obs_.obstacle_width = Config_.FLAGS_vehicle_width + extend_len;
    obs_.obstacle_height = Config_.truck_height;
    obs_.obstacle_rear_to_back = Config_.back_edge_to_center;
    obs_.obstacle_rear_to_front = Config_.front_edge_to_center;
  }
  else if (vehicle_obs_.frame_id.find("pickup") != std::string::npos)
  {
    obs_.obstacle_type = 2;
    obs_.obstacle_shape = 0;
    obs_.obstacle_length = Config_.pickup_length + extend_length + extend_len;
    obs_.obstacle_width = Config_.pickup_width + extend_len;
    obs_.obstacle_height = Config_.pickup_height;
    obs_.obstacle_rear_to_back = Config_.pickup_rear_to_back;
    obs_.obstacle_rear_to_front = Config_.pickup_rear_to_front;
  }
  else if (vehicle_obs_.frame_id.find("excavator") != std::string::npos)
  {
    obs_.obstacle_type = 3;
    obs_.obstacle_shape = 1;
    obs_.obstacle_radius = Config_.excavator_radius;
  }
  else
  {
    // 未知障碍物暂时不处理（算异常情况）
    //  obs_.obstacle_type = 0;
    //  obs_.obstacle_shape = 2;
    return false;
  }
  double back_rate = obs_.obstacle_rear_to_back / (obs_.obstacle_length);

  // 先清空在填充
  obs_.polygon_points.clear();
  obs_.end_polygon_points.clear();

  // 填充几何中心点
  if (obs_.obstacle_shape == 0)
  {
    PPose center(0, 0, 0);
    PPose center_raw(0, 0, 0);
    PPose end_center(0, 0, 0);
    center_raw = Math::GeometricMethod::calCenterPoint(vehicle_obs_.vehicle_pose.position_x, vehicle_obs_.vehicle_pose.position_y,
                                                       vehicle_obs_.vehicle_pose.heading / 57.3, obs_.obstacle_length - extend_length - extend_len, obs_.obstacle_rear_to_back);

    if (obs_v >= 0)
    {
      center = Math::GeometricMethod::calCenterPoint(vehicle_obs_.vehicle_pose.position_x, vehicle_obs_.vehicle_pose.position_y,
                                                     vehicle_obs_.vehicle_pose.heading / 57.3, obs_.obstacle_length - extend_len, obs_.obstacle_rear_to_back);
    }
    else
    {
      center = Math::GeometricMethod::calCenterPoint(vehicle_obs_.vehicle_pose.position_x, vehicle_obs_.vehicle_pose.position_y,
                                                     vehicle_obs_.vehicle_pose.heading / 57.3, obs_.obstacle_length - extend_len, obs_.obstacle_rear_to_front, false);
    }

    obs_.centerpoint.position.x = center.x;
    obs_.centerpoint.position.y = center.y;
    obs_.centerpoint.position.z = 0;

    TrajectoryPoint p_center;
    p_center.x = center.x;
    p_center.y = center.y;
    p_center.theta = obs_.obstacle_theta;
    Box2d box = obs_.GetBoundingBox(p_center);
    obs_.polygon_points = box.get_corners();

    TrajectoryPoint p_center_raw;
    p_center_raw.x = center_raw.x;
    p_center_raw.y = center_raw.y;
    p_center_raw.theta = obs_.obstacle_theta;
    double last_len = obs_.obstacle_length;
    obs_.obstacle_length = obs_.obstacle_length - extend_length;
    Box2d box_raw = obs_.GetBoundingBox(p_center_raw);
    obs_.start_polygon_points = box_raw.get_corners();

    obs_.obstacle_length = last_len;
    // 目前只对框形障碍物计算终点的
    if (obs_.is_moving && !vehicle_obs_.unreached_trajectory.empty())
    {
      //
      if (obs_v >= 0)
      {
        end_center = Math::GeometricMethod::calCenterPoint(vehicle_obs_.unreached_trajectory.back().x,
                                                           vehicle_obs_.unreached_trajectory.back().y,
                                                           vehicle_obs_.unreached_trajectory.back().yaw,
                                                           obs_.obstacle_length - extend_length - extend_len, obs_.obstacle_rear_to_back);
      }
      else
      {
        end_center = Math::GeometricMethod::calCenterPoint(vehicle_obs_.unreached_trajectory.back().x,
                                                           vehicle_obs_.unreached_trajectory.back().y,
                                                           vehicle_obs_.unreached_trajectory.back().yaw,
                                                           obs_.obstacle_length - extend_length - extend_len, obs_.obstacle_rear_to_front, false);
      }

      TrajectoryPoint end_center_point;
      end_center_point.x = end_center.x;
      end_center_point.y = end_center.y;
      end_center_point.theta = vehicle_obs_.unreached_trajectory.back().yaw;
      obs_.obstacle_length = obs_.obstacle_length - extend_length;
      Box2d end_box = obs_.GetBoundingBox(end_center_point);
      obs_.end_polygon_points = end_box.get_corners();
    }
  }
  else
  {
    // 对于圆形或者多边形，直接认为当前位姿点即为几何中心
    obs_.centerpoint.position.x = vehicle_obs_.vehicle_pose.position_x;
    obs_.centerpoint.position.y = vehicle_obs_.vehicle_pose.position_y;
    obs_.centerpoint.position.z = 0;
  }

  obs_.unreached_trajectory.clear();
  obs_.unreached_trajectory = vehicle_obs_.unreached_trajectory;
  // 填充预测轨迹
  // if (obs_.obstacle_velocity > 0.2)
  // {
  // oba_.Generater_Trajectory(obs_.trajectory_prediction, obs_.centerpoint,
  //                           Config_.dynamic_obs_predict_time, obs_.obstacle_theta, obs_.obstacle_velocity, obs_.obstacle_acc);
  // }

  return true;
}

// 计算感知障碍物转换至障碍物类
bool ObstacleHandle::calObsData()
{
  // 填充ID
  obs_.start_polygon_points.clear();
  obs_.end_polygon_points.clear();
  obs_.obstacle_id = other_obs_.id;
  // 填充障碍物类型
  obs_.obstacle_type = other_obs_.semantic.type;
  // 填充障碍物形状
  obs_.obstacle_shape = other_obs_.shape.type;
  // 填充几何中心点
  obs_.centerpoint.position.x = other_obs_.state.pose_covariance.pose.position.x;
  obs_.centerpoint.position.y = other_obs_.state.pose_covariance.pose.position.y;
  obs_.centerpoint.position.z = 0;
  // 填充障碍物朝向
  // 感知输出的是全局坐标系航向；tf::getYaw 解四元数得弧度，
  // 与全链路单位一致（planner_base 编四元数、可视化 createQuaternionMsg、Box2d 均按弧度）。
  //
  // 防御：感知四元数可能未赋值（0,0,0,0）或上游算出 NaN/Inf。
  // - 未赋值时 getYaw 返回 0，不是 NaN；
  // - NaN 来自四元数本身含 NaN/Inf，会一路传到 outline_obs 和日志（obs_heading=-nan）。
  // 这里先检查模长并归一化；无效/零模长回退 0 弧度，避免污染后续链路。
  {
    const auto &q = other_obs_.state.pose_covariance.pose.orientation;
    const double norm2 = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
    if (std::isfinite(norm2) && norm2 > 1e-12)
    {
      const double inv_norm = 1.0 / std::sqrt(norm2);
      geometry_msgs::Quaternion q_normalized;
      q_normalized.x = q.x * inv_norm;
      q_normalized.y = q.y * inv_norm;
      q_normalized.z = q.z * inv_norm;
      q_normalized.w = q.w * inv_norm;
      obs_.obstacle_theta = tf::getYaw(q_normalized);
    }
    else
    {
      obs_.obstacle_theta = 0.0;
    }
  }

  // 填充几何信息
  obs_.obstacle_radius = 0;
  obs_.obstacle_length = other_obs_.shape.dimensions.x;
  obs_.obstacle_width = other_obs_.shape.dimensions.y;
  obs_.obstacle_height = other_obs_.shape.dimensions.z;
  // TrajectoryPoint p_center;
  // p_center.x = obs_.centerpoint.position.x;
  // p_center.y = obs_.centerpoint.position.y;
  // p_center.theta = obs_.obstacle_theta;
  // Box2d box = obs_.GetBoundingBox(p_center);
  // obs_.polygon_points = box.get_corners();

  // 多边形-------------------------
  obs_.polygon_points.clear();
  for (size_t i = 0; i < other_obs_.shape.footprint.points.size(); i++)
  {
    // geometry_msgs::Pose sds;
    // sds.position.x = other_obs_.shape.footprint.points[i].x;
    // sds.position.y = other_obs_.shape.footprint.points[i].y;
    // sds.position.z = 0.0; // 压缩二维
    // obs_.pinnacle.poses.push_back(sds);
    obs_.polygon_points.push_back(Vec2d(other_obs_.shape.footprint.points[i].x, other_obs_.shape.footprint.points[i].y));
  }

  // 填充速度（用于车辆类障碍的方向性扫掠延长与日志记录）
  obs_.obstacle_velocity = other_obs_.state.twist_covariance.twist.linear.x;

  // 车辆类感知障碍（type 1/2 且 4 顶点框）：按航向+速度做方向性扫掠延长：
  // 前进(v>=0)沿航向车头伸出 |v|*6s，后退(v<0)车尾伸出，只做速度延长。
  // 延长后保留 6 个顶点：原始 4 顶点 + 运动方向最前两个顶点的平移副本，
  // 覆盖"原始位置 → 6 秒后位置"的整个扫掠带（原始框 ∪ 前移框的并集边界）。
  // 规则矩形退化为矩形（多出的两点与侧边共线，无害），不规则四边形同样成立。
  const bool is_vehicle_box = (obs_.obstacle_type == 1 || obs_.obstacle_type == 2) &&
                              obs_.polygon_points.size() == 4;
  if (is_vehicle_box)
  {
    // 速度扫掠延长秒数参数化（参数表 obstacle_extend_time_perception_sec，默认与 MQTT 一致 6s）
    const double total_extend =
        std::abs(obs_.obstacle_velocity) *
        Config_.obstacle_extend_time_perception_sec;
    if (total_extend > 0.2 * Config_.obstacle_extend_time_perception_sec)
    {
      const double dir = (obs_.obstacle_velocity >= 0.0) ? 1.0 : -1.0;
      const double c = std::cos(obs_.obstacle_theta);
      const double s = std::sin(obs_.obstacle_theta);
      const double mx = dir * c; // 移动方向（前进为航向，后退为反向）
      const double my = dir * s;

      // 找沿移动方向投影最大的两个顶点（凸四边形中必然相邻，构成车头/车尾面）。
      // 不变式：max_i = 最大投影，max_j = 次大投影（初始化条件须为 >，写反会
      // 在部分顶点序下选中"最前点+最后点"，把车尾角也平移出去，扫掠形状歪斜）。
      double proj[4];
      for (int i = 0; i < 4; ++i)
      {
        proj[i] = (obs_.polygon_points[i].x() - obs_.centerpoint.position.x) * mx +
                  (obs_.polygon_points[i].y() - obs_.centerpoint.position.y) * my;
      }
      int max_i = 0, max_j = 1;
      if (proj[1] > proj[0])
      {
        max_i = 1;
        max_j = 0;
      }
      for (int i = 2; i < 4; ++i)
      {
        if (proj[i] > proj[max_j])
        {
          max_j = i;
          if (proj[max_j] > proj[max_i])
          {
            const int tmp = max_i;
            max_i = max_j;
            max_j = tmp;
          }
        }
      }

      // 按周长方向重建 6 顶点扫掠多边形（保持原绕向，凸且不自交）。
      // 前移面在遍历方向上的两个顶点为 (first, second)（相邻，含 3→0 环绕），
      // 新边界顺序：... p_first → p_first' → p_second' → p_second ...
      // 若像"每个原始点后紧跟其副本"那样插入，会造出 p1→p1'→p2→p2' 的对角穿越。
      const int lo = std::min(max_i, max_j);
      const int hi = std::max(max_i, max_j);
      const int first = (hi == lo + 1) ? lo : hi;  // (0,3) 环绕时 3 在前
      const int second = (hi == lo + 1) ? hi : lo;
      const Vec2d shift(total_extend * mx, total_extend * my);
      std::vector<Vec2d> swept;
      swept.reserve(6);
      for (int i = 0; i < 4; ++i)
      {
        if (i == second)
        {
          swept.emplace_back(obs_.polygon_points[i] + shift); // 第二前移点副本先于原始点
        }
        swept.emplace_back(obs_.polygon_points[i]);
        if (i == first)
        {
          swept.emplace_back(obs_.polygon_points[i] + shift); // 第一前移点副本紧跟原始点
        }
      }
      obs_.polygon_points = std::move(swept);

      // 中心沿运动方向平移一半延长量，长度同步增加（供按中心+长宽取框的下游近似）
      obs_.centerpoint.position.x += 0.5 * total_extend * mx;
      obs_.centerpoint.position.y += 0.5 * total_extend * my;
      obs_.obstacle_length += total_extend; // 宽度不变
    }
  }

  // 填充加速度
  obs_.obstacle_acc = 0;
  // obs_.obstacle_acc = 0;

  // 填充预测轨迹
  // if (obs_.obstacle_velocity > 0.2)
  // {
  //     oba_.Generater_Trajectory(obs_.trajectory_prediction, obs_.centerpoint,
  //                               Config_.dynamic_obs_predict_time, obs_.obstacle_theta, obs_.obstacle_velocity, obs_.obstacle_acc);
  // }
  // 填充时间(默认时间为感知发送这一帧障碍物时的时间)
  // obs_.timestamp_ = ros::Time::now();
  obs_.timestamp_ = timestamp_;

  return true;
}
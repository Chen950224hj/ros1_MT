#ifndef OBSTACLE_TEST_H
#define OBSTACLE_TEST_H
#include <ros/ros.h>
#include <string>
#include <vector>
#include <fstream>
#include <eigen3/Eigen/Dense>
#include <boost/thread.hpp>
#include "Obstacle.h"
#include "object_msgs/DynamicObjectArray.h"
#include "object_msgs/Semantic.h"
#include "object_msgs/Shape.h"
#include "object_msgs/State.h"
#include <visualization_msgs/MarkerArray.h>
#include <visualization_msgs/Marker.h>
#include "ObjectDecision.h"

using namespace Eigen;

class ObstacleTest
{
public:
  ObstacleTest();
  ~ObstacleTest();
  void Publish_StaticObstacle();

  void Publish_DynamicObstacle(double x_pose_covariance, double y_pose_covariance, double head,
                               double x_pose_covariance1, double y_pose_covariance1, double head1);

  // ---- 跟车速度规划测试：沿 config/1111.txt 发布动态障碍物（类型=车）----
  // 速度表：0~30s 静止等待，之后按档循环（见 FollowSpeedSchedule 注释）。
  void Publish_DynamicObstacleFollow(double x, double y, double yaw_rad, double speed_mps);
  bool LoadFollowPath(const std::string &filepath); // 解析 x,y,yaw(rad)，并累计弧长
  double FollowSpeedSchedule(double t_sec) const;   // 时间->速度 [m/s]
  void thread_obstacle_test(void);
  void thread_obstacle_visualization(void);

  void caculate_points(std::string obstacle_path, std::vector<double> &sample_x,
                       std::vector<double> &sample_y, std::vector<double> &sample_h);
  void Turn_obstacles_into_squares(visualization_msgs::Marker &marker,
                                   const object_msgs::DynamicObject Primitive_obstacle, const int id);
  void visualization(object_msgs::DynamicObjectArray Obstacles);
  void readPath(const std::vector<std::string>& file_paths, 
                              std::vector<double>& map_1_x, 
                              std::vector<double>& map_1_y,
                              std::vector<double>& map_yaw) ;

private:
  // thread
  boost::thread *routing_thread_obstacle_test;
  boost::thread *routing_thread_obstacle;
  ros::Publisher Pub_Obstacles;
  ros::Publisher Obstacle_Visualization;
  Obstacle_avoid oba;
  std::vector<double> map_1_x ;
  std::vector<double> map_1_y ;
  std::vector<double> map_1_yaw ;
    double speed;

  // 跟车测试路径（1111.txt）
  std::vector<double> follow_x_;
  std::vector<double> follow_y_;
  std::vector<double> follow_yaw_; // 弧度
  std::vector<double> follow_s_;   // 各点累计弧长 [m]
  double follow_total_length_ = 0.0;

};

#endif // OBSTACLE_TEST_H

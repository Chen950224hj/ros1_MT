#ifndef __GLOBAL_ROUTING_H
#define __GLOBAL_ROUTING_H

#include <iostream>
#include <ros/ros.h>
#include <boost/thread.hpp>
#include <geometry_msgs/PoseArray.h>
#include <nav_msgs/Odometry.h>
#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include "std_msgs/String.h"
#include "ReferenceLine_Split.h"
#include "global_path_struct.h"
#include <visualization_msgs/MarkerArray.h>
#include <tf/tf.h>
using namespace std;

class GlobalRouting
{
public:
  GlobalRouting(std::vector<std::string>& file_paths);
  ~GlobalRouting();
  const nav_msgs::Path thread_routing(void);


  void create_map(std::vector<std::string>& file_paths);
  void readPath(const std::vector<std::string>& file_paths, std::vector<double>& map_1_x, std::vector<double>& map_1_y) ;

  nav_msgs::Path referenceline_;
private:
  Eigen::MatrixXd hdmap_way_points;           // 中心点坐标
  ReferenceLine_Split Rs;                   // 参考线生成
  visualization_msgs::MarkerArray map_points;
  ros::Publisher map_points_pub_;
  // thread
  // boost::thread *routing_thread_;
public:
  // flag
  bool is_begin_reference;  // 控制参考线发布一次

};

#endif
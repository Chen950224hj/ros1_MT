#include "Obstacle_test.h"

#include <cmath>

ObstacleTest::ObstacleTest()
{
  ros::NodeHandle nh_;
  Pub_Obstacles = nh_.advertise<object_msgs::DynamicObjectArray>("/global_obstacles", 1);
  Obstacle_Visualization = nh_.advertise<visualization_msgs::MarkerArray>("/xsj/obstacle/vehicle_obstacles", 10);

  routing_thread_obstacle_test = new boost::thread(boost::bind(&ObstacleTest::thread_obstacle_test, this));
  routing_thread_obstacle = new boost::thread(boost::bind(&ObstacleTest::thread_obstacle_visualization, this));
}
ObstacleTest::~ObstacleTest()
{
}

// 输入：位置和朝向
void ObstacleTest::Publish_DynamicObstacle(double x_pose_covariance, double y_pose_covariance, double head,
                                           double x_pose_covariance1, double y_pose_covariance1, double head1)
{
  // 求障碍物顶点,往障碍物的运动方向看
  PPoint left_front;
  PPoint left_buttom;
  PPoint right_front;
  PPoint right_buttom;

  object_msgs::DynamicObject Object;
    object_msgs::DynamicObjectArray Objects;
  /////////////////////////////////////////////////////////////////////////
  // 障碍物id
  Object.id = "d-car";
  // 类型
  Object.semantic.type = 1; // CAR=1
  // 形状
  Object.shape.type = 2;
  /*----------------长宽高----------------*/
  Object.shape.dimensions.x = 2.2;
  Object.shape.dimensions.y = 1.6;
  Object.shape.dimensions.z = 0.5;

  // 中心点
  Object.state.pose_covariance.pose.position.x = x_pose_covariance;
  Object.state.pose_covariance.pose.position.y = y_pose_covariance;

  /*----------------顶点----------------*/
  PPoint center(x_pose_covariance, y_pose_covariance);
  oba.CalculateCarBoundaryPoint(Object.shape.dimensions.x, Object.shape.dimensions.y, center, head, left_front, left_buttom,
                                right_buttom, right_front);
  Object.shape.footprint.points.resize(4);
  // 左下角(从侧边看)
  Object.shape.footprint.points[0].x = right_buttom.x;
  Object.shape.footprint.points[0].y = right_buttom.y;
  // 左上角(从侧边看)
  Object.shape.footprint.points[1].x = left_buttom.x;
  Object.shape.footprint.points[1].y = left_buttom.y;
  // 右上角(从侧边看)
  Object.shape.footprint.points[2].x = left_front.x;
  Object.shape.footprint.points[2].y = left_front.y;
  // 右下角(从侧边看)
  Object.shape.footprint.points[3].x = right_front.x;
  Object.shape.footprint.points[3].y = right_front.y;
  // 线速度
  Object.state.twist_covariance.twist.linear.x = speed;
  // 朝向
  Object.state.pose_covariance.pose.orientation = tf::createQuaternionMsgFromRollPitchYaw(0, 0, head);
  Objects.objects.push_back(Object);

  ///////////////////////////////////////////////////////////////////////
  // 障碍物id
  // Object.id = "2";
  // // 类型
  // Object.semantic.type = 1; // CAR=1
  // // 形状
  // Object.shape.type = 2;
  // /*----------------长宽高----------------*/
  // Object.shape.dimensions.x = 2.2;
  // Object.shape.dimensions.y = 1.6;
  // Object.shape.dimensions.z = 0.5;

  // // 中心点
  // Object.state.pose_covariance.pose.position.x = x_pose_covariance1;
  // Object.state.pose_covariance.pose.position.y = y_pose_covariance1;

  // /*----------------顶点----------------*/
  // PPoint center1(x_pose_covariance1, y_pose_covariance1);
  // oba.CalculateCarBoundaryPoint(Object.shape.dimensions.x, Object.shape.dimensions.y, center1, head1, left_front, left_buttom,
  //                               right_buttom, right_front);
  // Object.shape.footprint.points.resize(4);
  // // 左下角(从侧边看)
  // Object.shape.footprint.points[0].x = right_buttom.x;
  // Object.shape.footprint.points[0].y = right_buttom.y;
  // // 左上角(从侧边看)
  // Object.shape.footprint.points[1].x = left_buttom.x;
  // Object.shape.footprint.points[1].y = left_buttom.y;
  // // 右上角(从侧边看)
  // Object.shape.footprint.points[2].x = left_front.x;
  // Object.shape.footprint.points[2].y = left_front.y;
  // // 右下角(从侧边看)
  // Object.shape.footprint.points[3].x = right_front.x;
  // Object.shape.footprint.points[3].y = right_front.y;
  // // 线速度
  // Object.state.twist_covariance.twist.linear.x = 1.0;
  // // 朝向
  // Object.state.pose_covariance.pose.orientation = tf::createQuaternionMsgFromRollPitchYaw(0, 0, head1);
  // Objects.objects.push_back(Object);


  Pub_Obstacles.publish(Objects);
}

void ObstacleTest::Publish_StaticObstacle()
{
    object_msgs::DynamicObjectArray Objects;

  object_msgs::DynamicObject Object;
 // Objects.objects.clear();
  //////////////////////////////单个静态障碍物测试算法////////////////////////////////////
  // // 障碍物id
  // Object.id = "0";
  // // 类型
  // Object.semantic.type = 1; // CAR=1
  // // 形状
  // Object.shape.type = 2;
  // // 顶点
  // Object.shape.footprint.points.resize(4);
  // // 左下角
  // Object.shape.footprint.points[0].x = 28.4072;
  // Object.shape.footprint.points[0].y = -35.0751;
  // // 左上角
  // Object.shape.footprint.points[1].x = 27.7214;
  // Object.shape.footprint.points[1].y = -36.6077;
  // // 右上角
  // Object.shape.footprint.points[2].x = 23.7005;
  // Object.shape.footprint.points[2].y = -33.0203;
  // // 右下角
  // Object.shape.footprint.points[3].x = 25.3506;
  // Object.shape.footprint.points[3].y = -32.0688;
  // /*----------------长宽高----------------*/
  // Object.shape.dimensions.x = sqrt(pow(Object.shape.footprint.points[0].x - Object.shape.footprint.points[1].x, 2) +
  //                                  pow(Object.shape.footprint.points[0].y - Object.shape.footprint.points[1].y, 2));
  // Object.shape.dimensions.y = sqrt(pow(Object.shape.footprint.points[0].x - Object.shape.footprint.points[3].x, 2) +
  //                                  pow(Object.shape.footprint.points[0].y - Object.shape.footprint.points[3].y, 2));
  // Object.shape.dimensions.z = 1;
  // // 中心点
  // Object.state.pose_covariance.pose.position.x = 26.5318;
  // Object.state.pose_covariance.pose.position.y = -34.0422;
  // // 线速度
  // Object.state.twist_covariance.twist.linear.x = 0;
  // // 朝向
  // double h = atan2(Object.shape.footprint.points[0].y - Object.shape.footprint.points[3].y,
  //                  Object.shape.footprint.points[0].x - Object.shape.footprint.points[3].x);
  // Object.state.pose_covariance.pose.orientation = tf::createQuaternionMsgFromRollPitchYaw(0, 0, h + M_PI_2);
  // Objects.objects.push_back(Object);

  //---------------------混合A*测试障碍物（直接构建一个停车场）--------------------//
  ////////////////////////////////////////////////////////////////
    // 障碍物id   520158.66.1428647916,5474699



  Object.id = "2";
  // 类型
  Object.semantic.type = 1; // CAR=1
  // 形状
  Object.shape.type = 2;
  // 顶点
  Object.shape.footprint.points.resize(4);
  // 左下角    520111,5474865     520158.66.3150013161,  5474699.9
  // 左下角         X_init: 382852.17        Y_init: 3120983        Psi_init: 2.0

  Object.shape.footprint.points[0].x = 520158.66 - 1.25;
  Object.shape.footprint.points[0].y = 5474699 -1.25;
  // 左上角
  Object.shape.footprint.points[1].x = 520158.66-1.25;
  Object.shape.footprint.points[1].y = 5474699+1.25;
  // 右上9
  Object.shape.footprint.points[2].x = 520158.66+1.25;
  Object.shape.footprint.points[2].y = 5474699+1.25;
  // 右下角
  Object.shape.footprint.points[3].x = 520158.66+1.25;
  Object.shape.footprint.points[3].y = 5474699 - 1.25;

  /*---------------长宽高----------------*/
  Object.shape.dimensions.x = 2;
  Object.shape.dimensions.y = 4;
  Object.shape.dimensions.z = 0.5;
  Object.state.pose_covariance.pose.position.x = 520158.66; //
  Object.state.pose_covariance.pose.position.y = 5474699.36263; //
  // 线速度
  Object.state.twist_covariance.twist.linear.x = 0;
  // 朝向
  Object.state.pose_covariance.pose.orientation = tf::createQuaternionMsgFromRollPitchYaw(0, 0, 0); // head
  Objects.objects.push_back(Object);
  /////////////////////////////////////////////////////////////
  // 障碍物id
  Object.id = "3";
  // 类型
  Object.semantic.type = 1; // CAR=1
  // 形状
  Object.shape.type = 2;
  // 顶点
  Object.shape.footprint.points.resize(4);
  // 左下角
  // 左下角

  Object.shape.footprint.points[0].x = 520158.66 - 1.25;
  Object.shape.footprint.points[0].y = 5474699 -1.25;
  // 左上角
  Object.shape.footprint.points[1].x = 520158.66-1.25;
  Object.shape.footprint.points[1].y = 5474699+1.25;
  // 右上9
  Object.shape.footprint.points[2].x = 520158.66+1.25;
  Object.shape.footprint.points[2].y = 5474699+1.25;
  // 右下角
  Object.shape.footprint.points[3].x = 520158.66+1.25;
  Object.shape.footprint.points[3].y = 5474699 - 1.25;

  /*---------------长宽高----------------*/
  Object.shape.dimensions.x = 2;
  Object.shape.dimensions.y = 4;
  Object.shape.dimensions.z = 0.5;
  // 中心点  我在静态障碍物中穿插一个动态的障碍物
  Object.state.pose_covariance.pose.position.x = 520158.66; //  x_pose_covariance
  Object.state.pose_covariance.pose.position.y = 5474699; //    y_pose_covariance
  // 线速度
  Object.state.twist_covariance.twist.linear.x = 0;
  // 朝向
  Object.state.pose_covariance.pose.orientation = tf::createQuaternionMsgFromRollPitchYaw(0, 0, 0); // head
  Objects.objects.push_back(Object);
  ///////////////////////////////////////////////////////////
  // 障碍物id
  Object.id = "4";
  // 类型
  Object.semantic.type = 1; // CAR=1
  // 形状
  Object.shape.type = 2;
  // 顶点
  Object.shape.footprint.points.resize(4);
  // 左下角

  Object.shape.footprint.points[0].x = 520158.66 - 1.25;
  Object.shape.footprint.points[0].y = 5474699 -1.25;
  // 左上角
  Object.shape.footprint.points[1].x = 520158.66-1.25;
  Object.shape.footprint.points[1].y = 5474699+1.25;
  // 右上9
  Object.shape.footprint.points[2].x = 520158.66+1.25;
  Object.shape.footprint.points[2].y = 5474699+1.25;
  // 右下角
  Object.shape.footprint.points[3].x = 520158.66+1.25;
  Object.shape.footprint.points[3].y = 5474699 - 1.25;

  /*---------------长宽高----------------*/
  Object.shape.dimensions.x = 2.5;
  Object.shape.dimensions.y = 2.5;
  Object.shape.dimensions.z = 0.5;
  // 中心点  我在静态障碍物中穿插一个动态的障碍物
  Object.state.pose_covariance.pose.position.x = 520158.66; //
  Object.state.pose_covariance.pose.position.y = 5474699; //
  // 线速度
  Object.state.twist_covariance.twist.linear.x = 0;
  // 朝向
  Object.state.pose_covariance.pose.orientation = tf::createQuaternionMsgFromRollPitchYaw(0, 0, 1.57); // head


  Object.id = "5558";
  // 类型
  Object.semantic.type = 1; // CAR=1
  // 形状
  Object.shape.type = 2;
  // 顶点
  Object.shape.footprint.points.resize(4);
  // 左下角

  Object.shape.footprint.points[0].x =  395944.976 - 1.0;
  Object.shape.footprint.points[0].y = 3093335.5 - 3;
  // 左上角
  Object.shape.footprint.points[1].x = 395944.976- 1.0;
  Object.shape.footprint.points[1].y = 3093335.5+ 3;
  // 右上9
  Object.shape.footprint.points[2].x = 395944.976+ 1.0;
  Object.shape.footprint.points[2].y = 3093335.5+ 3;
  // 右下角
  Object.shape.footprint.points[3].x = 395944.976+ 1.0;
  Object.shape.footprint.points[3].y = 3093335.5 - 3;

  /*---------------长宽高----------------*/
  Object.shape.dimensions.x = 2;
  Object.shape.dimensions.y = 6;
  Object.shape.dimensions.z = 0.5;
  // 中心点  我在静态障碍物中穿插一个动态的障碍物
  Object.state.pose_covariance.pose.position.x = 395944.976; //
  Object.state.pose_covariance.pose.position.y = 3093335.5; //
  // 线速度
  Object.state.twist_covariance.twist.linear.x = 0;
  // 朝向
  Object.state.pose_covariance.pose.orientation = tf::createQuaternionMsgFromRollPitchYaw(0, 0, 1.57); // head



  Objects.objects.push_back(Object);
   Objects.objects.push_back(Object);

   Objects.objects.push_back(Object);

   Objects.objects.push_back(Object);
   Objects.objects.push_back(Object);
   Objects.objects.push_back(Object);
   Objects.objects.push_back(Object);
   Objects.objects.push_back(Object);
   Objects.objects.push_back(Object);
   Objects.objects.push_back(Object);
   Objects.objects.push_back(Object);
   Objects.objects.push_back(Object);
   Objects.objects.push_back(Object);
   Objects.objects.push_back(Object);
   Objects.objects.push_back(Object);
   Objects.objects.push_back(Object);
   Objects.objects.push_back(Object);
   Objects.objects.push_back(Object);
  //  Objects.objects.push_back(Object);
  //  Objects.objects.push_back(Object);
  //  Objects.objects.push_back(Object);
  //  Objects.objects.push_back(Object);
  //  Objects.objects.push_back(Object);
  //  Objects.objects.push_back(Object);
  //  Objects.objects.push_back(Object);
  //  Objects.objects.push_back(Object);
  //  Objects.objects.push_back(Object);
  //  Objects.objects.push_back(Object);
  //  Objects.objects.push_back(Object);
  //  Objects.objects.push_back(Object);
  //  Objects.objects.push_back(Object);
  //  Objects.objects.push_back(Object);
  //  Objects.objects.push_back(Object);
  //  Objects.objects.push_back(Object);
  //  Objects.objects.push_back(Object);
  //  Objects.objects.push_back(Object);
  //  Objects.objects.push_back(Object);
  //  Objects.objects.push_back(Object);
  //  Objects.objects.push_back(Object);
  //  Objects.objects.push_back(Object);
  //  Objects.objects.push_back(Object);
  //  Objects.objects.push_back(Object);
  //  Objects.objects.push_back(Object);
  //  Objects.objects.push_back(Object);
  //  Objects.objects.push_back(Object);
  //  Objects.objects.push_back(Object);
  //  Objects.objects.push_back(Object);
  //  Objects.objects.push_back(Object);
  //  Objects.objects.push_back(Object);
  //  Objects.objects.push_back(Object);
  //  Objects.objects.push_back(Object);
  //  Objects.objects.push_back(Object);
  //  Objects.objects.push_back(Object);
  //  Objects.objects.push_back(Object);
  //  Objects.objects.push_back(Object);
  //  Objects.objects.push_back(Object);
  //  Objects.objects.push_back(Object);
  //  Objects.objects.push_back(Object);
  //  Objects.objects.push_back(Object);
  //  Objects.objects.push_back(Object);
  //  Objects.objects.push_back(Object);
  //  Objects.objects.push_back(Object);
  //  Objects.objects.push_back(Object);
  //  Objects.objects.push_back(Object);
  //  Objects.objects.push_back(Object);
  //  Objects.objects.push_back(Object);
  //  Objects.objects.push_back(Object);
  //  Objects.objects.push_back(Object);
   ///////////////////////////////////////////////////////

  Pub_Obstacles.publish(Objects);
}

// 显示障碍物
void ObstacleTest::visualization(object_msgs::DynamicObjectArray Obstacles)
{
  if (Obstacles.objects.size() > 0)
  {
    visualization_msgs::MarkerArray obstacle_MarkerArray;
    for (size_t i = 0; i < Obstacles.objects.size(); i++)
    {
      visualization_msgs::Marker marker;
      Turn_obstacles_into_squares(marker, Obstacles.objects[i], i);
      obstacle_MarkerArray.markers.push_back(marker);
      Obstacle_Visualization.publish(obstacle_MarkerArray);
    }
  }
}

// 已知顶点和中心点，将任何障碍物变成方形的二维平面，计算长和宽,并存储于Marker
void ObstacleTest::Turn_obstacles_into_squares(visualization_msgs::Marker &marker,
                                               const object_msgs::DynamicObject Primitive_obstacle, const int id)
{
  double Length = Primitive_obstacle.shape.dimensions.x;
  double width = Primitive_obstacle.shape.dimensions.y;

  marker.pose.orientation = Primitive_obstacle.state.pose_covariance.pose.orientation;
  marker.header.frame_id = Frame_id;
  marker.header.stamp = ros::Time::now();
  marker.ns = "basic_shapes";
  marker.id = id; // 注意了
  marker.type = visualization_msgs::Marker::CUBE;
  marker.action = visualization_msgs::Marker::ADD;
  marker.pose.position.x = Primitive_obstacle.state.pose_covariance.pose.position.x;
  marker.pose.position.y = Primitive_obstacle.state.pose_covariance.pose.position.y;
  marker.pose.position.z = 0;
  marker.scale.x = Length;
  marker.scale.y = width;
  marker.scale.z = Primitive_obstacle.shape.dimensions.z;
  marker.color.r = 0.0f;
  marker.color.g = 1.0f;
  marker.color.b = 1.0f;
  marker.color.a = 1.0;
  marker.lifetime = ros::Duration();
}

void ObstacleTest::readPath(const std::vector<std::string>& file_paths, 
                              std::vector<double>& map_1_x, 
                              std::vector<double>& map_1_y,
                              std::vector<double>& map_yaw) {
    for (const auto& filepath : file_paths) {
        std::ifstream file(filepath);
        std::string line;

        if (!file.is_open()) {
            ROS_ERROR("Unable to open file: %s", filepath.c_str());
            continue;  // 如果当前文件无法打开，跳过当前文件
        }

        while (std::getline(file, line)) {
            // 分割有效数据，存入vector中
            std::vector<std::string> v;
            std::string::size_type pos1, pos2;
            pos2 = line.find(",");
            pos1 = 0;
            while (std::string::npos != pos2) {
                v.push_back(line.substr(pos1, pos2 - pos1));
                pos1 = pos2 + 1;
                pos2 = line.find(",", pos1);
            }
            if (pos1 != line.length())
                v.push_back(line.substr(pos1));

            if (v.size() >= 2) {
                // 将坐标分别存入map_1_x和map_1_y
                map_1_x.push_back(std::atof(v[0].c_str()));
                map_1_y.push_back(std::atof(v[1].c_str()));
            }
            if (v.size() >= 4) {
                // 将第四列的弧度值转换为角度，并存入map_yaw
                double radians = std::atof(v[3].c_str());
                double degrees = radians * (180.0 / M_PI);  // 弧度转角度
                map_yaw.push_back(degrees);
            }
        }

        file.close();
    }
}

void ObstacleTest::caculate_points(std::string obstacle_path, std::vector<double> &sample_x,
                                   std::vector<double> &sample_y, std::vector<double> &sample_h)
{
  std::ifstream infile;
  double d;
  infile.open(obstacle_path + "/x");
  if (!infile)
    std::cout << "error:" << obstacle_path << std::endl;
  while (infile >> d)
    sample_x.push_back(d);
  infile.close();

  infile.open(obstacle_path + "/y");
  if (!infile)
    std::cout << "error:" << obstacle_path << std::endl;
  while (infile >> d)
    sample_y.push_back(d);
  infile.close();

  for (size_t i = 1; i < sample_y.size(); i++)
  {
    double yaw = atan2(sample_y[i] - sample_y[i - 1], sample_x[i] - sample_x[i - 1]);
    sample_h.push_back(yaw);
  }
}

// ================= 跟车速度规划测试：沿 1111.txt 发布动态障碍物 =================

// 解析 1111.txt（x, y, s, yaw_rad, 0 五列），yaw 保持弧度，并累加弧长。
bool ObstacleTest::LoadFollowPath(const std::string &filepath)
{
  follow_x_.clear();
  follow_y_.clear();
  follow_yaw_.clear();
  follow_s_.clear();
  follow_total_length_ = 0.0;

  // 常见工作目录兜底：依次尝试原路径及常见相对前缀
  std::vector<std::string> candidates;
  candidates.push_back(filepath);
  for (const char *prefix : {"config/", "../config/", "../planner/config/", "planner/config/"})
  {
    candidates.push_back(std::string(prefix) + filepath);
  }

  std::ifstream file;
  std::string used_path;
  for (const auto &cand : candidates)
  {
    file.open(cand);
    if (file.is_open())
    {
      used_path = cand;
      break;
    }
  }
  if (!file.is_open())
  {
    ROS_ERROR("LoadFollowPath: cannot open follow path file: %s (tried %zu candidates)",
              filepath.c_str(), candidates.size());
    return false;
  }

  std::string line;
  while (std::getline(file, line))
  {
    std::vector<std::string> v;
    std::string::size_type pos1 = 0, pos2 = line.find(",");
    while (std::string::npos != pos2)
    {
      v.push_back(line.substr(pos1, pos2 - pos1));
      pos1 = pos2 + 1;
      pos2 = line.find(",", pos1);
    }
    if (pos1 != line.length())
      v.push_back(line.substr(pos1));

    if (v.size() >= 4)
    {
      follow_x_.push_back(std::atof(v[0].c_str()));
      follow_y_.push_back(std::atof(v[1].c_str()));
      follow_yaw_.push_back(std::atof(v[3].c_str())); // 弧度，不再转角度
    }
  }
  file.close();

  if (follow_x_.size() < 2)
  {
    ROS_ERROR("LoadFollowPath: too few points (%zu) in %s", follow_x_.size(), used_path.c_str());
    return false;
  }

  follow_s_.resize(follow_x_.size());
  follow_s_[0] = 0.0;
  for (size_t i = 1; i < follow_x_.size(); ++i)
  {
    follow_s_[i] = follow_s_[i - 1] +
                   std::hypot(follow_x_[i] - follow_x_[i - 1], follow_y_[i] - follow_y_[i - 1]);
  }
  follow_total_length_ = follow_s_.back();

  ROS_INFO("LoadFollowPath: %s loaded, points=%zu total_length=%.1fm",
           used_path.c_str(), follow_x_.size(), follow_total_length_);
  return true;
}

// 速度表（时间 -> 速度）：
//   0 ~ 30s          静止等待（速度 0，障碍物停在起点）
//   30s 之后按档循环：5 km/h 60s → 7 km/h 60s → 3 km/h 60s → 9 km/h 60s → 重复
// 注意：规划器跟车分支要求 obs_speed >= 1.0 m/s（3.6 km/h），3 码档会被当作静态障碍停车。
double ObstacleTest::FollowSpeedSchedule(double t_sec) const
{
  constexpr double kHoldSec = 30.0;
  if (t_sec < kHoldSec)
    return 0.0;

  // {km/h, 持续时间 s}
  static constexpr double kSchedule[][2] = {
      {5.0, 60.0}, {7.0, 60.0}, {3.0, 60.0}, {9.0, 60.0}};
  constexpr int kPhaseCount = sizeof(kSchedule) / sizeof(kSchedule[0]);

  double period = 0.0;
  for (int i = 0; i < kPhaseCount; ++i)
    period += kSchedule[i][1];

  double t_in = std::fmod(t_sec - kHoldSec, period);
  double acc = 0.0;
  for (int i = 0; i < kPhaseCount; ++i)
  {
    if (t_in < acc + kSchedule[i][1])
      return kSchedule[i][0] / 3.6; // km/h -> m/s
    acc += kSchedule[i][1];
  }
  return kSchedule[kPhaseCount - 1][0] / 3.6;
}

// 发布单个动态障碍物（类型=车、矩形顶点、yaw 弧度）。
// CalculateCarBoundaryPoint 不接受负角，先归一化到 [0, 2π)。
void ObstacleTest::Publish_DynamicObstacleFollow(double x, double y, double yaw_rad,
                                                 double speed_mps)
{
  const double yaw_norm = std::fmod(yaw_rad + 2.0 * M_PI, 2.0 * M_PI);

  PPoint left_front, left_buttom, right_front, right_buttom;
  object_msgs::DynamicObject Object;
  object_msgs::DynamicObjectArray Objects;

  Object.id = "d-car";
  Object.semantic.type = 1; // CAR=1
  Object.shape.type = 2;
  Object.shape.dimensions.x = 2.2; // 长
  Object.shape.dimensions.y = 1.6; // 宽
  Object.shape.dimensions.z = 0.5;

  Object.state.pose_covariance.pose.position.x = x;
  Object.state.pose_covariance.pose.position.y = y;

  PPoint center(x, y);
  oba.CalculateCarBoundaryPoint(Object.shape.dimensions.x, Object.shape.dimensions.y,
                                center, yaw_norm, left_front, left_buttom,
                                right_buttom, right_front);
  Object.shape.footprint.points.resize(4);
  Object.shape.footprint.points[0].x = right_buttom.x; // 左下角(从侧边看)
  Object.shape.footprint.points[0].y = right_buttom.y;
  Object.shape.footprint.points[1].x = left_buttom.x; // 左上角
  Object.shape.footprint.points[1].y = left_buttom.y;
  Object.shape.footprint.points[2].x = left_front.x; // 右上角
  Object.shape.footprint.points[2].y = left_front.y;
  Object.shape.footprint.points[3].x = right_front.x; // 右下角
  Object.shape.footprint.points[3].y = right_front.y;

  Object.state.twist_covariance.twist.linear.x = speed_mps;
  Object.state.pose_covariance.pose.orientation =
      tf::createQuaternionMsgFromRollPitchYaw(0, 0, yaw_norm);

  Objects.objects.push_back(Object);
  Pub_Obstacles.publish(Objects);
}

// 线程函数
void ObstacleTest::thread_obstacle_test(void)
{
  ros::NodeHandle n4;
  ros::Rate loop_rate(100);
  std::string obstacle_test_path = "";
  ros::param::get("obstacle_test_path", obstacle_test_path);
  std::vector<double> sample_x, sample_x1, sample_x2;
  std::vector<double> sample_y, sample_y1, sample_y2;
  std::vector<double> sample_head, sample_head1, sample_head2;

  caculate_points(obstacle_test_path + "/sim_2/", sample_x, sample_y, sample_head);
  caculate_points(obstacle_test_path + "/sim_1/", sample_x1, sample_y1, sample_head1);

      std::vector<std::string> file_paths_1 = {
        // "../work/ws_apollo/traj_gis/0_-1.txt",
        // "../work/ws_apollo/traj_gis/4_-1.txt",
        // "../work/ws_apollo/traj_gis/3_-1.txt",
        // "../work/ws_apollo/traj_gis/6_-1.txt",
        // "../work/ws_apollo/traj_gis/5_-1.txt",
        // "../work/ws_apollo/traj_gis/2_-1.txt",
        // "../work/ws_apollo/traj_gis/1_-1.txt",
        // "../work/ws_apollo/traj_gis/16_-1.txt",
        // "../work/ws_apollo/traj_gis/8_-1.txt"
        // "../work/ws_apollo/traj_gis/13_-1.txt",
        // "/home/nvidia/work/ws_apollo/traj_gis/8_1.txt",
        "../work/Mining_truck_ws/traj_files/1_1.txt",
        // "/home/nvidia/work/ws_apollo/traj_gis/7_-1.txt"

    }; // 文件名
      readPath(file_paths_1, map_1_x, map_1_y,map_1_yaw) ;


  // ---- 跟车测试模式：沿 config/1111.txt 发布动态障碍物（ros 参数开关）----
  // roslaunch 或命令行参数：
  //   follow_obstacle_test=true   （开启；false 时保持原静态障碍物行为）
  //   follow_obstacle_file=1111.txt（相对 config 目录；空则默认 1111.txt）
  bool follow_test = false;
  std::string follow_file = "";
  ros::param::get("follow_obstacle_test", follow_test);
  ros::param::get("follow_obstacle_file", follow_file);
  if (follow_file.empty())
  {
    follow_file = "1111.txt";
  }
  const bool follow_ready = follow_test && LoadFollowPath(follow_file);
  if (follow_test && !follow_ready)
  {
    ROS_WARN("follow_obstacle_test=true but follow path load failed, fallback to static obstacle behavior");
  }
  ros::Time follow_start = ros::Time::now();
  ros::Time last_tick = ros::Time::now();
  double follow_dist = 0.0;   // 沿路径累计行驶里程 [m]
  size_t follow_idx = 0;      // 当前所在路径点
  double last_log_t = -100.0; // 每 5s 打一次状态日志

  int i = 0, j = 0, k = 0;
  sleep(1);
  int time = 80000;
  while (n4.ok())
  {
    if (follow_ready)
    {
      const ros::Time now = ros::Time::now();
      const double t = (now - follow_start).toSec();
      const double v = FollowSpeedSchedule(t); // 速度表：0~30s 静止，之后 5/7/3/9 km/h 循环
      const double dt = (now - last_tick).toSec();
      last_tick = now;

      // 里程推进（速度为 0 时原地等待）；闭环路径到头回绕
      follow_dist += v * dt;
      if (follow_dist >= follow_total_length_)
      {
        follow_dist = std::fmod(follow_dist, follow_total_length_);
        follow_idx = 0;
      }
      // 前进到弧长 follow_dist 所在路径点
      while (follow_idx + 1 < follow_s_.size() &&
             follow_s_[follow_idx + 1] <= follow_dist)
      {
        ++follow_idx;
      }
      // 相邻点线性插值位置；航向取最近点（点距 ~0.3m，够平滑）
      double x = follow_x_[follow_idx];
      double y = follow_y_[follow_idx];
      const double yaw = follow_yaw_[follow_idx];
      if (follow_idx + 1 < follow_s_.size())
      {
        const double s0 = follow_s_[follow_idx];
        const double s1 = follow_s_[follow_idx + 1];
        const double w = (s1 > s0) ? (follow_dist - s0) / (s1 - s0) : 0.0;
        x = follow_x_[follow_idx] * (1.0 - w) + follow_x_[follow_idx + 1] * w;
        y = follow_y_[follow_idx] * (1.0 - w) + follow_y_[follow_idx + 1] * w;
      }
      Publish_DynamicObstacleFollow(x, y, yaw, v);

      if (t - last_log_t >= 5.0)
      {
        last_log_t = t;
        ROS_INFO("[follow_obstacle] t=%.1fs v=%.2fm/s(%.1fkm/h) s=%.1fm idx=%zu",
                 t, v, v * 3.6, follow_dist, follow_idx);
      }
    }
    else
    {
      // 静态障碍物
      Publish_StaticObstacle();
    }

    //运动障碍物
   // Publish_DynamicObstacle(map_1_x[i], map_1_y[i], map_1_yaw[i], map_1_x[j], map_1_y[j], map_1_yaw[j]);
    // usleep(time);
    // double dx = map_1_x[j] - map_1_x[i+1];  // x 坐标的差
    // double dy = map_1_y[j] - map_1_y[j+1];  // y 坐标的差
    // double d =  std::sqrt(dx * dx + dy * dy);  // 欧几里得距离公式
    // speed = d/(0.000001*time);
    // //std::cout << "speed:" << speed <<std::endl;
    // j++;
    // i++;
    // if (j >= map_1_x.size()-4)
    // {
    //   j = 0;
    // }

    // if (i >= map_1_y.size()-4)
    // {
    //   i = 0;
    // }
    ros::spinOnce();
    loop_rate.sleep();
  }
}

// 显示真实障碍物
void ObstacleTest::thread_obstacle_visualization(void)
{
  ros::NodeHandle n3;
  ros::Rate loop_rate(5);
  while (n3.ok())
  {
   // visualization(Objects);
    ros::spinOnce();
    loop_rate.sleep();
  }
}


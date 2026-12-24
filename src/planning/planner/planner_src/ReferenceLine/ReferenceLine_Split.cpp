#include "ReferenceLine_Split.h"

ReferenceLine_Split::ReferenceLine_Split()
{
  ros::NodeHandle private_nh;
  //ros::param::get("which_smoothers", this->which_smoothers);
  // if (which_smoothers == true)
  //   ROS_WARN("CosThetaSmoother");
  // else
  if (true)
    ROS_WARN("FemPosDeviationSmoother");
  referenceline_pub_ = private_nh.advertise<nav_msgs::Path>("/xsj/reference/referenceLine_centerPoint_1", 10); // 发布参考线，给局部规划用/xsj/reference/referenceLine_centerPoint
}

ReferenceLine_Split::~ReferenceLine_Split()
{
}

bool ReferenceLine_Split::referenceLine_split(Eigen::MatrixXd &hdmap_way_points)
{

//referenceline
  //----------------------------------保存路径点-------------------------------------//
  // std::ofstream outFile, outFile1;
  // Eigen::MatrixXd after_interpolation;
  // Eigen::MatrixXd own_way_points;
  // own_way_points = Eigen::MatrixXd::Zero(2, 3); // 初始化零矩阵
  // own_way_points(0, 0) = 33.8497;          
  // own_way_points(0, 1) = -41.311;             
  // own_way_points(0, 2) = 0;
  // own_way_points(1, 0) = 13.9844;   
  // own_way_points(1, 1) = -21.3545;  
  // own_way_points(1, 2) = 0;

  // average_interpolation(own_way_points, after_interpolation, 0.2, 0.6);
  // // 打开文件
  // outFile.open("/x");
  // outFile1.open("/y");
  // // 写入数据
  // for (int i = 0; i < after_interpolation.rows(); i++)
  // {
  //   outFile << after_interpolation(i, 0) << "\n"; // x
  // }
  // for (int i = 0; i < after_interpolation.rows(); i++)
  // {
  //   outFile1 << after_interpolation(i, 1) << "\n"; // y
  // }
  // // 关闭文件
  // outFile.close();
  // outFile1.close();

  // 插值
      ROS_WARN("average_interpolation");

  average_interpolation(hdmap_way_points, path_point_after_interpolation, 0.2, 0.6); // 不能太密，也不能太稀疏
  return Publish(path_point_after_interpolation);
}

//----------------------------------参考线平滑算法-----------------------------------//
//这里可以加下返回referenceline这个变量，给规划器去用
bool ReferenceLine_Split::Publish(Eigen::MatrixXd &path_point_after_interpolation_)
{
  // nav_msgs::Path类型的参考线发布referenceline_pub_
  referenceline.poses.clear();
  referenceline.header.frame_id = "map";
  referenceline.header.stamp = ros::Time::now();
  geometry_msgs::PoseStamped pose_stamp;
  pose_stamp.header.frame_id = "map";
  pose_stamp.header.stamp = ros::Time::now();

  // 优化参考路径点
  bool status = false;                                // 是否平滑成功标志
  std::vector<std::pair<double, double>> raw_point2d; // 参考路径点
  std::vector<double> box_bounds;                     // 边界条件
  // 0.08m兼顾弯道保留与平滑连续性，配合SQP曲率约束抑制转角突变。
  constexpr double kReferenceLinePositionBound = 0.25;
  // 获取原始参考路径点和边界值
  for (int i = 0; i < path_point_after_interpolation_.rows(); i++)
  {
    raw_point2d.emplace_back(path_point_after_interpolation_(i, 0), path_point_after_interpolation_(i, 1));
    box_bounds.emplace_back(kReferenceLinePositionBound);
  }
  // std::cout << "raw_point2d:" << raw_point2d.size() << "\n";
  // fix front and back points to avoid end states deviate from the center of road

   box_bounds.front() = 0.0;
  // if ( box_bounds.size()  > 2 )
  // {
  //   box_bounds[1] = 0.0;

  // }
  // if ( box_bounds.size()  > 3 )
  // {
  //   box_bounds[box_bounds.size() - 1] = 0.0;

  // }

    box_bounds.back() = 0.0;

  // 标准化路径点坐标，以第一个点为基准
  NormalizePoints(&raw_point2d);

  // box contraints on pos are used in cos theta smoother, thus shrink the
  // bounds by 1.0 / sqrt(2.0)
  std::vector<double> bounds = box_bounds;
  const double box_ratio = 1.0 / std::sqrt(2.0);
  for (auto &bound : bounds)
  {
    bound *= box_ratio;
  }
  //  * 二次规划QP
  //  * 0.5x'Hx + f'x = min
  //  * lb < Ax < ub
  std::vector<std::pair<double, double>> smoothed_point2d;
  std::vector<double> opt_x;
  std::vector<double> opt_y;
  // 使用CosThetaSmoother
  // if (which_smoothers == true)
  // {
  //   CosThetaSmoother smoother; // 优化曲线
  //   status = smoother.Solve(raw_point2d, bounds, &opt_x, &opt_y);
  // }
  // 使用FemPosSmooth
  // else if (which_smoothers == false)
  if (true)
  {
    FemPosDeviationSmoother smoother; // 优化曲线
    // smoother.set_apply_curvature_constraint(false);
    // smoother.set_use_sqp(true);
    status = smoother.Solve(raw_point2d, bounds, &opt_x, &opt_y);
  }
  if (status == false) // 求解失败
  {
    ROS_WARN("reference line smoothing failed!");
    return false;
  }
  else // 求解成功
  {
        ROS_WARN("reference line smoothing success!");

    for (size_t i = 0; i < opt_x.size(); i++)
    {
      smoothed_point2d.emplace_back(opt_x[i], opt_y[i]);
    }
    DeNormalizePoints(&smoothed_point2d);

    // 发布
    for (int i = 0; i < smoothed_point2d.size(); i++)
    {
      pose_stamp.pose.position.x = smoothed_point2d[i].first;
      pose_stamp.pose.position.y = smoothed_point2d[i].second;
      pose_stamp.pose.position.z = 0;
      referenceline.poses.push_back(pose_stamp);
    }
     referenceline_pub_.publish(referenceline); // 只能发布一次
  }
  return true;

}

void ReferenceLine_Split::NormalizePoints(std::vector<std::pair<double, double>> *xy_points)
{
  zero_x_ = xy_points->front().first;
  zero_y_ = xy_points->front().second;
  std::for_each(xy_points->begin(), xy_points->end(), [this](std::pair<double, double> &point)
                {
    auto curr_x = point.first;
    auto curr_y = point.second;
    std::pair<double, double> xy(curr_x - zero_x_, curr_y - zero_y_);
    point = std::move(xy); });
}

void ReferenceLine_Split::DeNormalizePoints(std::vector<std::pair<double, double>> *xy_points)
{
  std::for_each(xy_points->begin(), xy_points->end(), [this](std::pair<double, double> &point)
                {
    auto curr_x = point.first;
    auto curr_y = point.second;
    std::pair<double, double> xy(curr_x + zero_x_, curr_y + zero_y_);
    point = std::move(xy); });
}

// 线性插值
void ReferenceLine_Split::average_interpolation(Eigen::MatrixXd &input, Eigen::MatrixXd &output, double interval_dis,
                                                double distance)
{
  // 1.定义一个容器，类型为Point3D_s,即（x,y,z）
  std::vector<Point3D_s> vec_3d;
  std::vector<Point3D_s> n_vec;
  Point3D_s p;
  // 2.遍历
  // p.x = input(0, 0);
  // p.y = input(0, 1);
  // p.z = input(0, 2);
  // vec_3d.push_back(p);

  // if (input.size() > 2)
  // {
  //   p.x = input(2, 0);
  //   p.y = input(2, 1);
  //   p.z = input(2, 2);
  // }
  // vec_3d.push_back(p);

  for (int i = 0; i < input.rows() - 1; i++)
  {
    double dis = (input.row(i + 1) - input.row(i)).norm(); // 求两点的距离，前一行和这一行坐标的距离
    // 两点距离太长的话就进行插点
    if (dis >= distance)
    {
      // 计算(x,y)两点的距离
      double sqrt_val = sqrt((input(i + 1, 0) - input(i, 0)) * (input(i + 1, 0) - input(i, 0)) +
                             (input(i + 1, 1) - input(i, 1)) * (input(i + 1, 1) - input(i, 1)));
      // 计算角度
      double sin_a = (input(i + 1, 1) - input(i, 1)) / sqrt_val;
      double cos_a = (input(i + 1, 0) - input(i, 0)) / sqrt_val;
      // 两点之间要插值的插值点的数量
      int num = dis / interval_dis; // 分割了一下
      // 插入点
      for (int j = 0; j < num; j++)
      {
        // i=0,j=0的时候其实是插入起点
        p.x = input(i, 0) + j * interval_dis * cos_a;
        p.y = input(i, 1) + j * interval_dis * sin_a;
        p.z = input(i, 2);
            //  std::cout << "average_interpolation size222 :" << p.x << "," << p.y << std::endl;

        vec_3d.push_back(p);
      }
    }
    // 3.有些点原本比较近，不需要插点，但是也要补进去，不然会缺失,dis >= 1防止点太密集
    else if (dis < distance)
    {
      p.x = input(i, 0);
      p.y = input(i, 1);
      p.z = input(i, 2);
         //     std::cout << "average_interpolation size :" << p.x << "," << p.y << std::endl;

      vec_3d.push_back(p);
    }
  }
  // 4.漏了终点，需要加上

  // p.x = input(input.rows() - 2, 0);
  // p.y = input(input.rows() - 2, 1);
  // p.z = input(input.rows() - 2, 2);
  // vec_3d.push_back(p);
  p.x = input(input.rows() - 1, 0);
  p.y = input(input.rows() - 1, 1);
  p.z = input(input.rows() - 1, 2);
  vec_3d.push_back(p);


//std::cout << "average_interpolation size :" << vec_3d.size() << std::endl;
  // 传给输出矩阵output
  output = Eigen::MatrixXd::Zero(vec_3d.size(), 3);
  int j = 0;
  for (std::vector<Point3D_s>::iterator it = vec_3d.begin(); it != vec_3d.end(); it++)
  {
    output(j, 0) = (*it).x;
    output(j, 1) = (*it).y;
    output(j, 2) = (*it).z;
    j++;
  }
}
// 线性插值
// void ReferenceLine_Split::average_interpolation(Eigen::MatrixXd &input, Eigen::MatrixXd &output, double interval_dis,
//                                                 double distance)
// {
//   // 1.定义一个容器，类型为Point3D_s,即（x,y,z）
//   std::vector<Point3D_s> vec_3d;
//   std::vector<Point3D_s> n_vec;
//   Point3D_s p;

//   // 2.处理：遍历input，保留符合条件的点
//   Point3D_s last_point = {input(0, 0), input(0, 1), input(0, 2)};  // 起点保留
//   vec_3d.push_back(last_point);  // 保留起点
//   for (int i = 1; i < input.rows() - 1; i++) 
//   {
//     // 计算当前点与上一个保留点的距离
//     double dis = sqrt((input(i, 0) - last_point.x) * (input(i, 0) - last_point.x) +
//                       (input(i, 1) - last_point.y) * (input(i, 1) - last_point.y));

//     if (dis >= distance) 
//     {
//       // 如果距离大于等于distance，保留当前点，并更新last_point
//       p.x = input(i, 0);
//       p.y = input(i, 1);
//       p.z = input(i, 2);
//       vec_3d.push_back(p);
//       last_point = p;  // 更新last_point为当前点
//     }
//   }
//   // 3.漏了终点，需要加上
//   p.x = input(input.rows() - 1, 0);
//   p.y = input(input.rows() - 1, 1);
//   p.z = input(input.rows() - 1, 2);
//   vec_3d.push_back(p);  // 保留终点

//   // 5.接下来的线性插值逻辑依然有效
//   std::vector<Point3D_s> final_points;
//     for (int i = 0; i < vec_3d.size() - 1; i++) 

//   //for (int i = 0; i < vec_3d.size() ; i++) 
//   {
//     // 原有插值逻辑，处理插入的中间点
//     double dis = (Eigen::Vector3d(vec_3d[i + 1].x, vec_3d[i + 1].y, vec_3d[i + 1].z) -
//                   Eigen::Vector3d(vec_3d[i].x, vec_3d[i].y, vec_3d[i].z)).norm();
//     if (dis >= distance) 
//     {
//       double sqrt_val = sqrt((vec_3d[i + 1].x - vec_3d[i].x) * (vec_3d[i + 1].x - vec_3d[i].x) +
//                              (vec_3d[i + 1].y - vec_3d[i].y) * (vec_3d[i + 1].y - vec_3d[i].y));
//       double sin_a = (vec_3d[i + 1].y - vec_3d[i].y) / sqrt_val;
//       double cos_a = (vec_3d[i + 1].x - vec_3d[i].x) / sqrt_val;
//       int num = dis / interval_dis;
//       for (int j = 0; j < num; j++) 
//       {
//         p.x = vec_3d[i].x + j * interval_dis * cos_a;
//         p.y = vec_3d[i].y + j * interval_dis * sin_a;
//         p.z = vec_3d[i].z;
//         final_points.push_back(p);
//       }
//     }
//     //     else if (dis < distance)
//     // {
//     //   p.x = vec_3d[i].x;
//     //   p.y = vec_3d[i].y;
//     //   p.z =  vec_3d[i].z;
//     //   final_points.push_back(p);
//     // }
//   }
// // 4. 确保最后一个点也加入插值结果
// // final_points.push_back(vec_3d[vec_3d.size() - 2]);

// final_points.push_back(vec_3d[vec_3d.size() - 1]);

//   // 将最终的插值点输出到output
//   output = Eigen::MatrixXd::Zero(final_points.size(), 3);
//   for (int i = 0; i < final_points.size(); i++) 
//   {
//     output(i, 0) = final_points[i].x;
//     output(i, 1) = final_points[i].y;
//     output(i, 2) = final_points[i].z;
//   }
// }

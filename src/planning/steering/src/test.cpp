#include <matplot/matplot.h>
#include <Eigen/Core>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>
#include "steering_plan/planning_interface.h"

using namespace zoomlion_planning;

int main() {
  Eigen::MatrixXd m(2, 2);
  m << 1, 2, 3, 4;
  std::cout << m << std::endl;

  // Pose2D start_pose{2, 70, 1.0, 0};
  // Pose2D end_pose{6, 70, 4.1415, 0};

  Pose2D start_pose{2, 50, 1.57, 0};
  Pose2D end_pose{14, 70, 0, 0};

  // Pose2D start_pose{0, -1, 0, 0};
  // Pose2D end_pose{0, 0, 3.14, 0};
  bool is_consider_boundary = true;

  Boundary boundary;
  boundary.safe_distance_tool = 0.0;
  boundary.safe_distance_vehicle = 0.0;
  boundary.shape_type = ShapeType::SHAPE_TYPE_POLYGON;
  boundary.position_type = PositionType::POSITION_TYPE_OUTSIDE;

  std::ifstream file("/home/syh9845/farm_ws2/src/farm_plan/test1208.txt");  // 替换为你的文件路径
  if (!file.is_open()) {
    std::cerr << "无法打开文件！\n";
    return 1;
  }
  // BoundariesData boundary_data;  // 存储所有组
  //   Boundary boundary;  // 当前组
  std::string line;
  boundary.shape_type = ShapeType::SHAPE_TYPE_POLYGON;
  boundary.position_type = PositionType::POSITION_TYPE_OUTSIDE;
  int cnt = 1;
  std::vector<Point2D> poly;
  while (std::getline(file, line)) {
    // 去除行首尾空格（可选）

    size_t first = line.find_first_not_of(" \t\r\n");

    if (first == std::string::npos) {
      // 空行，跳过
      continue;
    }
    size_t last = line.find_last_not_of(" \t\r\n");
    line = line.substr(first, (last - first + 1));
    // 判断是否是 END 标记

    if (line == "END") {
      continue;
    }

    // 尝试解析 x,y 格式

    std::istringstream iss(line);
    std::string tokenX, tokenY;
    if (std::getline(iss, tokenX, ',') && std::getline(iss, tokenY)) {
      try {
        double x = std::stod(tokenX);
        double y = std::stod(tokenY);
        Point2D point{x, y};
        poly.emplace_back(point);
        boundary.polygon.points.points.emplace_back(point);
      } catch (const std::exception &e) {
        std::cerr << "解析错误，跳过行: " << line << "\n";
      }
    } else {
      std::cerr << "格式错误，跳过行: " << line << "\n";
    }
  }
  file.close();

  VehicleParam vehicle_param;
  vehicle_param.type = VehicleType::VEHICLE_TYPE_ACKMAN;
  vehicle_param.common.min_radius = 5.0;
  vehicle_param.common.ref_point_to_mount = 2.0;

  Outline2D out_line;
  out_line.points.resize(4);
  out_line.points[0].x = -1.325;
  out_line.points[0].y = 1.525;
  out_line.points[1].x = 4.55;
  out_line.points[1].y = 1.525;
  out_line.points[2].x = 4.55;
  out_line.points[2].y = -1.525;
  out_line.points[3].x = -1.325;
  out_line.points[3].y = -1.525;
  vehicle_param.common.outline = out_line;
  vehicle_param.ackman.d1 = 4.5;
  vehicle_param.ackman.wheelbase = 3.1;
  vehicle_param.ackman.max_steer_angular_speed = 0.2142;
  vehicle_param.ackman.max_steer_theta = 0.6109;

  ImplementParam implement_param;
  implement_param.type = ImplementType::IMPLEMENT_TYPE_RIGIDITY;
  // implement_param.common.work_center_lateral_offset = 0.0;
  Outline2D implement;
  implement.points.resize(4);

  implement.points[0].x = 0.0;
  implement.points[0].y = 2.5;

  implement.points[1].x = 0.0;
  implement.points[1].y = 2.5;

  implement.points[2].x = 0.0;
  implement.points[2].y = -2.5;

  implement.points[3].x = 0.0;
  implement.points[3].y = -2.5;
  implement_param.common.outline_work_center = implement;
  implement_param.rigidity.can_raise = true;
  implement_param.rigidity.max_working_speed_backward = 0;
  implement_param.rigidity.max_working_kappa = 0;

  KinematicParam kinematic_limt;
  kinematic_limt.acc = 0.4;
  kinematic_limt.can_backward_turn = false;
  kinematic_limt.can_switch_kappa_mutate = false;
  kinematic_limt.dec = 0.2;
  kinematic_limt.is_consider_turning_speed_change = true;
  kinematic_limt.max_centripetal_acc = 0.5;
  kinematic_limt.max_radius = 7.0;
  kinematic_limt.speed_forward_straight_limit = 1.8333;
  kinematic_limt.speed_turning_backward_limit = 0.8333;

  TurnType type;
  type = TurnType::TURN_TYPE_8;

  auto result = TurnPlanning(start_pose, end_pose, is_consider_boundary, boundary, vehicle_param,
                             implement_param, kinematic_limt, type, 4, 0.2);
  if (result.error.error_type == CallbackType::CALLBACK_TYPE_SUCCESS) {
    std::cout << result.error.message << std::endl;
    auto points = result.ref_points;
    std::vector<double> x_list;
    std::vector<double> y_list;
    for (int i = 0; i < points.size(); ++i) {
      std::cout << "x: " << points[i].x << ", y: " << points[i].y << ", theta: " << points[i].theta
                << ", kappa: " << points[i].kappa << ", speed: " << points[i].speed
                << ", dis: " << points[i].dis << std::endl;
      x_list.emplace_back(points[i].x);
      y_list.emplace_back(points[i].y);
    }
    matplot::figure(true);
    matplot::hold(matplot::on);
    matplot::plot(x_list, y_list, "r");
    matplot::hold(matplot::on);

    // 绘制边界
    std::vector<double> x_edge;
    std::vector<double> y_edge;
    auto edge_points = boundary.polygon.points.points;
    for (int i = 0; i < edge_points.size(); ++i) {
      x_edge.emplace_back(edge_points[i].x);
      y_edge.emplace_back(edge_points[i].y);
    }
    matplot::plot(x_edge, y_edge, "b");
    matplot::hold(matplot::on);
    matplot::save("steering_01.png");

  } else {
    std::cout << result.error.message << std::endl;
  }
}
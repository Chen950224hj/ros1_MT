#include "steering_plan/common/math_tool.h"

namespace Math {
double LineMethod::cross(const Point2D& o, const Point2D& a, const Point2D& b) {
  return (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x);
}

double LineMethod::calculateDistance(const Pose2D& p1, const Pose2D& p2) {
  return std::sqrt(std::pow(p2.x - p1.x, 2) + std::pow(p2.y - p1.y, 2));
}

// 判断点q是否在线段pr上
bool LineMethod::onSegment(const Point2D& p, const Point2D& q, const Point2D& r) {
  if (q.x <= std::max(p.x, r.x) && q.x >= std::min(p.x, r.x) && q.y <= std::max(p.y, r.y) &&
      q.y >= std::min(p.y, r.y))
    return true;
  return false;
}

// 检查两线段是否相交
bool LineMethod::doIntersect(const Point2D& p1, const Point2D& q1, const Point2D& p2,
                             const Point2D& q2) {
  // 加速计算
  if (std::max(p1.x, q1.x) < std::min(p2.x, q2.x) || std::max(p2.x, q2.x) < std::min(p1.x, q1.x) ||
      std::max(p1.y, q1.y) < std::min(p2.y, q2.y) || std::max(p2.y, q2.y) < std::min(p1.y, q1.y)) {
    return false;
  }
  // 获取四个方向以找到四个点相对于其他线段的位置
  double d1 = cross(p1, q1, p2);
  double d2 = cross(p1, q1, q2);
  double d3 = cross(p2, q2, p1);
  double d4 = cross(p2, q2, q1);

  // 如果线段p1q1和p2q2相交，则
  // d1和d2必须有相反的符号，同时d3和d4也必须有相反的符号
  if (((d1 > 0 && d2 < 0) || (d1 < 0 && d2 > 0)) && ((d3 > 0 && d4 < 0) || (d3 < 0 && d4 > 0)))
    return true;

  // 如果一条线段的一个端点在另一条线段上，则它们也相交
  if (d1 == 0 && onSegment(p1, p2, q1)) return true;
  if (d2 == 0 && onSegment(p1, q2, q1)) return true;
  if (d3 == 0 && onSegment(p2, p1, q2)) return true;
  if (d4 == 0 && onSegment(p2, q1, q2)) return true;

  // 线段不相交
  return false;
}

// 按距离离散点。
std::vector<Point2D> LineMethod::interpolate(const std::vector<Point2D>& points,
                                             double interpolationDistance) {
  if (points.size() < 2 || interpolationDistance <= 0) return points;  // 检查输入条件

  std::vector<Point2D> interpolatedPoints;
  for (size_t i = 0; i < points.size() - 1; ++i) {
    const auto& p1 = points[i];
    const auto& p2 = points[i + 1];

    // 计算两点间的距离
    double dx = p2.x - p1.x;
    double dy = p2.y - p1.y;
    double distance = std::sqrt(dx * dx + dy * dy);

    interpolatedPoints.push_back(p1);  // 添加当前点

    if (distance > interpolationDistance) {  // 如果两点间距离大于指定插值距离，则需要插值
      int steps = static_cast<int>(distance / interpolationDistance);  // 计算需要插入的点数
      for (int j = 1; j <= steps; ++j) {
        // 插入新点
        double fraction = static_cast<double>(j) / (steps + 1);
        Point2D newPoint{p1.x + fraction * dx, p1.y + fraction * dy};
        interpolatedPoints.push_back(newPoint);
      }
    }
  }

  // 添加最后一个点
  interpolatedPoints.push_back(points.back());

  return interpolatedPoints;
}

// 检测点在区域内部函数
bool LineMethod::isPointInPolygon(const Point2D& point, const Outline2D& polygon) {
  int n = polygon.points.size();
  bool inside = false;

  for (int i = 0, j = n - 1; i < n; j = i++) {
    // 检查点是否在多边形的一条边上
    if ((polygon.points[i].y > point.y) != (polygon.points[j].y > point.y) &&
        point.x < (polygon.points[j].x - polygon.points[i].x) * (point.y - polygon.points[i].y) /
                          (polygon.points[j].y - polygon.points[i].y) +
                      polygon.points[i].x) {
      inside = !inside;
    }
  }

  return inside;
}

Outline2D CoordinateMethod::calVehicleCorner(const Pose2D& pose, const double center_to_front,
                                             const double center_to_rear, const double W) {
  Outline2D outline;
  outline.points.resize(4);

  // 半宽
  double halfWidth = W / 2.0;

  // 预计算sin和cos值
  double cosTheta = cos(pose.theta);
  double sinTheta = sin(pose.theta);

  // 计算四个角点的位置，按照左下角、右下角、右上角、左上角的顺序
  // 左下角（后方左侧）
  outline.points[0].x = pose.x + (-center_to_rear * cosTheta - halfWidth * sinTheta);
  outline.points[0].y = pose.y + (center_to_rear * sinTheta - halfWidth * cosTheta);
  // 左上角（前方左侧）
  outline.points[1].x = pose.x + (center_to_front * cosTheta - halfWidth * sinTheta);
  outline.points[1].y = pose.y + (-center_to_front * sinTheta - halfWidth * cosTheta);
  // 右上角（前方右侧）
  outline.points[2].x = pose.x + (center_to_front * cosTheta + halfWidth * sinTheta);
  outline.points[2].y = pose.y + (-center_to_front * sinTheta + halfWidth * cosTheta);
  // 右下角（后方右侧）
  outline.points[3].x = pose.x + (-center_to_rear * cosTheta + halfWidth * sinTheta);
  outline.points[3].y = pose.y + (center_to_rear * sinTheta + halfWidth * cosTheta);

  return outline;
}

Outline2D CoordinateMethod::calVehicleCorner(const Pose2D& pose, const Outline2D& vehicle) {
  Outline2D outline;
  outline.points.resize(vehicle.points.size());

  // 预计算sin和cos值
  double cosTheta = cos(pose.theta);
  double sinTheta = sin(pose.theta);

  // 对每个角点进行转换
  for (size_t i = 0; i < vehicle.points.size(); ++i) {
    double localX = vehicle.points[i].x;
    double localY = vehicle.points[i].y;

    // 应用旋转矩阵进行旋转
    double rotatedX = localX * cosTheta - localY * sinTheta;
    double rotatedY = localX * sinTheta + localY * cosTheta;

    // 将旋转后的偏移添加到中心位置
    outline.points[i].x = pose.x + rotatedX;
    outline.points[i].y = pose.y + rotatedY;
  }

  return outline;
}

// 用于拼接车辆与机具的轮廓，仅适用四个点的轮廓。
Outline2D CoordinateMethod::cornerSplice(const Outline2D& corner1, const Outline2D& corner2) {
  Outline2D outline;
  // outline.points.resize(corner1.points.size() + corner2.points.size());
  for (size_t i = 0; i < corner1.points.size(); ++i) {
    Point2D point_tmp;
    point_tmp.x = corner1.points[i].x;
    point_tmp.y = corner1.points[i].y;
    outline.points.push_back(point_tmp);
  }

  for (size_t i = corner2.points.size() - 2; i < corner2.points.size(); ++i) {
    Point2D point_tmp;
    point_tmp.x = corner2.points[i].x;
    point_tmp.y = corner2.points[i].y;
    outline.points.push_back(point_tmp);
  }

  for (size_t i = 0; i < corner2.points.size() - 2; ++i) {
    Point2D point_tmp;
    point_tmp.x = corner2.points[i].x;
    point_tmp.y = corner2.points[i].y;
    outline.points.push_back(point_tmp);
  }
  // for (size_t i = 0; i < outline.points.size(); ++i){
  //     if(i < corner1.points.size()){
  //         outline.points[i].x = corner1.points[i].x;
  //         outline.points[i].y = corner1.points[i].y;
  //     }else{
  //         outline.points[i].x = corner2.points[i - corner1.points.size()].x;
  //         outline.points[i].y = corner2.points[i - corner1.points.size()].y;
  //     }
  return outline;
}

Pose2D CoordinateMethod::vehicle2Cartesian(const Pose2D& cur_pose, const Pose2D& v_pose) {
  Pose2D tmp_pose;
  tmp_pose.x =
      cur_pose.x + v_pose.x * std::cos(cur_pose.theta) - v_pose.y * std::sin(cur_pose.theta);
  tmp_pose.y =
      cur_pose.y + v_pose.x * std::sin(cur_pose.theta) + v_pose.y * std::cos(cur_pose.theta);
  tmp_pose.theta = cur_pose.theta + v_pose.theta;
  return tmp_pose;
}

Pose2D CoordinateMethod::cartesian2Vehicle(const Pose2D& cur_pose, const Pose2D& global_pose) {
  Pose2D tmp_pose;
  tmp_pose.x = (global_pose.x - cur_pose.x) * std::cos(cur_pose.theta) +
               (global_pose.y - cur_pose.y) * std::sin(cur_pose.theta);
  tmp_pose.y = -(global_pose.x - cur_pose.x) * std::sin(cur_pose.theta) +
               (global_pose.y - cur_pose.y) * std::cos(cur_pose.theta);
  tmp_pose.theta = global_pose.theta - cur_pose.theta;
  return tmp_pose;
}

// 方向判断
double LineMethod::determineSide(const double x1, const double y1, const double theta,
                                 const double x2, const double y2) {
  // 计算从p1到p2的向量
  double vx = x2 - x1;
  double vy = y2 - y1;

  // 使用cos和sin来获取p1的航向方向向量
  double ux = cos(theta);
  double uy = sin(theta);

  // 计算"伪"叉积
  return ux * vy - uy * vx;
}
}  // namespace Math

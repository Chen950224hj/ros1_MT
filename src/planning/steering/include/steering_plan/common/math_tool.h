#pragma once

#include <cmath>
#include "steering_plan/planning_data_config.h"

using namespace zoomlion_planning;

namespace Math {
class LineMethod {
 public:
  static double cross(const Point2D& o, const Point2D& a, const Point2D& b);

  static bool onSegment(const Point2D& p, const Point2D& q, const Point2D& r);

  static bool doIntersect(const Point2D& p1, const Point2D& q1, const Point2D& p2,
                          const Point2D& q2);

  static bool isPointInPolygon(const Point2D& point, const Outline2D& polygon);

  static double determineSide(const double x1, const double y1, const double theta, const double x2,
                              const double y2);

  static double calculateDistance(const Pose2D& p1, const Pose2D& p2);

  static std::vector<Point2D> interpolate(const std::vector<Point2D>& points,
                                          double interpolationDistance);
};

class CoordinateMethod {
 public:
  static Outline2D calVehicleCorner(const Pose2D& pose, const double center_to_front,
                                    const double center_to_rear, const double W);

  static Outline2D calVehicleCorner(const Pose2D& pose, const Outline2D& vehicle);

  static Outline2D cornerSplice(const Outline2D& corner1, const Outline2D& corner2);

  static Pose2D vehicle2Cartesian(const Pose2D& cur_pose, const Pose2D& v_pose);
  static Pose2D cartesian2Vehicle(const Pose2D& cur_pose, const Pose2D& global_pose);
};
}  // namespace Math
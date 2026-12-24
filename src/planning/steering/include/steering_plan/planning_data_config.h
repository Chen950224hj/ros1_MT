#pragma once

#include <cmath>
#include <list>
#include <string>
#include <utility>
#include <vector>

namespace zoomlion_planning {

struct Point2D {
  double x;
  double y;
};

struct Outline2D {
  std::vector<Point2D> points;
};

struct Pose2D {
  double x;
  double y;
  double theta;
  double kappa;
  // bool operator==(const Pose2D& other) const {
  //     // 定义一个小的阈值用于浮点数比较
  //     const double epsilon = 1e-4;
  //     return (std::abs(x - other.x) < epsilon) &&
  //            (std::abs(y - other.y) < epsilon) &&
  //            (std::abs(theta - other.theta) < epsilon) &&
  //            (std::abs(kappa - other.kappa) < epsilon);
  // }
};

struct Control {
  double delta_s;
  double kappa;
  double sigma;
};

struct State {
  double x;
  double y;
  double theta;
  double kappa;
  // 方向（-1，0，1）
  double d;
  State() = default;
  State(double x, double y, double theta, double kappa, double d)
      : x(x), y(y), theta(theta), kappa(kappa), d(d) {}
};

// 掉头类型
enum class TurnType {
  TURN_TYPE_AUTO = 0,
  TURN_TYPE_FORWARD = 1,
  TURN_TYPE_OMEGA = 2,
  TURN_TYPE_8 = 3,
  TURN_TYPE_FISH = 4,
  TURN_TYPE_Y = 5,
  TURN_TYPE_K = 6,
  TURN_TYPE_SPECIAL_U = 10,
};

// 车辆类型
enum class VehicleType {
  VEHICLE_TYPE_ACKMAN = 0,
  VEHICLE_TYPE_ARTICULATE = 1,
};

// 车辆通用参数
struct VehicleParamCommon {
  double min_radius;
  double ref_point_to_mount;
  Outline2D outline;
};

// 阿克曼底盘参数
struct VehicleParamAckman {
  double wheelbase;
  double d1;
  double max_steer_theta;
  double max_steer_angular_speed;
};

// 折腰转向底盘参数
struct VehicleParamArticulate {
  double l1;
  double l2;
  double d1;
  double max_steer_theta;
  double max_steer_angular_speed;
};

// 车辆参数
struct VehicleParam {
  VehicleType type;
  VehicleParamCommon common;
  VehicleParamAckman ackman;
  VehicleParamArticulate articulate;
};

// 机具通用参数
struct ImplementParamCommon {
  double work_range;
  double work_center_to_mount_axle;
  double work_center_lateral_offset;
  Outline2D outline_work_center;
};

// 刚性机具参数
struct ImplementParamRigidity {
  bool can_raise;
  double max_working_kappa;
  double max_working_speed_backward;
};

// 机具类型
enum class ImplementType {
  IMPLEMENT_TYPE_RIGIDITY = 0,
  IMPLEMENT_TYPE_HINGE_JOINT = 1,
};

// 机具参数
struct ImplementParam {
  ImplementType type;
  ImplementParamCommon common;
  ImplementParamRigidity rigidity;
};

// 边界形状
enum class ShapeType {
  SHAPE_TYPE_POLYGON = 0,
  SHAPE_TYPE_CIRCLE = 1,
};

// 边界类型
enum class PositionType {
  POSITION_TYPE_OUTSIDE = 0,
  POSITION_TYPE_INSIDE = 1,
  POSITION_TYPE_INSIDE_HEADLINE = 2,
  POSITION_TYPE_OBSTACLE = 3,
  POSITION_TYPE_CROSS = 4,
};

// 多边形边界点
struct PolygonBoundary {
  Outline2D points;
};

// 圆形边界点
struct CircleBoundary {
  Point2D center;
  double radius;
};

// 边界参数
struct Boundary {
  ShapeType shape_type;
  PolygonBoundary polygon;
  CircleBoundary circle;
  PositionType position_type;
  double safe_distance_vehicle;
  double safe_distance_tool;
};

// 车辆运动限制参数
struct KinematicParam {
  double speed_forward_straight_limit;
  double speed_turning_backward_limit;
  std::vector<double> kappa;
  std::vector<double> speed_forward_limit;
  std::vector<double> speed_backward_limit;
  double acc;
  double dec;
  double max_radius;
  double max_centripetal_acc;
  bool can_switch_kappa_mutate;
  bool can_backward_turn;
  bool is_consider_turning_speed_change;
};

// 轨迹点类型
enum class TrajectoryType {
  TRAJECTORY_TYPE_DEFAULT = 0,
  TRAJECTORY_TYPE_WORK = 1,
  TRAJECTORY_TYPE_NOT_WORK = 2,
};

// 轨迹点
struct TrajectoryPoint {
  double x;
  double y;
  double theta;
  double kappa;
  double speed;
  double dis;
  TrajectoryType type;
  bool operator!=(const TrajectoryPoint &other) const {
    // 定义一个小的阈值用于浮点数比较
    const double epsilon = 1e-4;
    return (std::abs(dis - other.dis) > epsilon) || (std::abs(kappa - other.kappa) > epsilon);
  }
};

// 规划回调类型
enum class CallbackType {
  CALLBACK_TYPE_SUCCESS = 0,
  CALLBACK_TYPE_FAILURE = 1,
  CALLBACK_TYPE_PART_SUCCESS = 2,
  CALLBACK_TYPE_PARAM_ERROR = 3,
};

// 规划错误信息
struct ErrorMessage {
  CallbackType error_type;
  std::string message;
};

// 掉头规划结果
struct TurnPlanningResult {
  ErrorMessage error;
  std::vector<TrajectoryPoint> ref_points;
};

// 出入口线段
struct LineAccess {
  Point2D a_point;
  Point2D b_point;
  bool can_backward;
  double heading_error_threshold;
};

// 出入口参数
struct EntryExitParam {
  Pose2D entry_pose;
  Pose2D exit_pose;
  std::vector<std::vector<Pose2D>> entry_areas;
  std::vector<std::vector<Pose2D>> exit_areas;
  LineAccess entry_line;
  LineAccess exit_line;
};

// 作业线参数
struct InterRowParam {
  int count;
  std::vector<int> sequence;
  bool is_auto_work_line_theta;
  double work_line_theta;
};

// 收边线类型
enum class EdgeLineType {
  EDGE_LINE_AUTO = 0,
  EDGE_LINE_LOOP = 1,
  EDGE_LINE_SPIRAL = 2,
};

// 作业线类型
enum class WorkLineType {
  WORK_LINE_FULL_COVERAGE = 0,
  WORK_LINE_FULL_HEADLINE_INSIDE = 1,
  WORK_LINE_FULL_PARALLEL_EDGE = 2,
};

// 绕障调整系数
struct AdjustBypassParam {
  double spacing_compress_ratio;
};

// 绕障类型
enum class BypassType {
  BYPASS_TYPE_NO = 0,
  BYPASS_TYPE_AUTO = 1,
  BYPASS_TYPE_ADJUST = 2,
};

// 绕障参数
struct BypassParam {
  BypassType type;
  AdjustBypassParam adjust;
};

// 代价参数
struct CostParam {
  double miss_coverage;
  double repeated_coverage_1;
  double repeated_coverage_2;
  double repeated_coverage_3more;
  double roll_over;
  double switch_cost;
  double implement_action;
};

// 地头线类型
enum class HeadLineType {
  HEADLINE_TYPE_NO = 0,
  HEADLINE_TYPE_AUTO = 1,
  HEADLINE_TYPE_UP_DOWN = 2,
  HEADLINE_TYPE_CONTINUE = 3,
  HEADLINE_TYPE_SEGMENT = 4,
};

// 分段地头线
struct SegmentHeadLine {
  std::vector<Point2D> points;
  bool is_end_extend;
};

// 地头线参数
struct HeadLine {
  HeadLineType type;
  std::vector<SegmentHeadLine> segment;
  Outline2D continue_line;
  int auto_headline_row;
};

// 轨迹段
struct TrajectorySegment {
  std::vector<TrajectoryPoint> points;
};

// 结果路径类型
enum class PathType {
  PATH_TYPE_FULL = 0,
  PATH_TYPE_SEGMENT = 1,
};

// 作业统计参数
struct Statistic {
  double total_length;
  double work_length;
  double backward_length;
  double coverage_rate;
  double miss_area;
  double overlap_rate;
  double overlap_2_rate;
  double overlap_3more_rate;
  int switch_num;
  int implement_action;
};

// 全局规划结果
struct FullPathPlanningResult {
  int id;
  ErrorMessage error;
  Statistic statistic;
  PathType type;
  std::vector<TrajectorySegment> ref_points;
};

enum class EvaluationMode {
  FULL = 1,         // 计算所有指标
  ONLY_LENGTH = 2,  // 只计算长度指标(不计算覆盖率等耗时较多部分)
};

}  // namespace zoomlion_planning
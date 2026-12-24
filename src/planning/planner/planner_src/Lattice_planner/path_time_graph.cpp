
#include "path_time_graph.h"
#include "math_utils.h"
#include "../global_routing/path_loader.h"
#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

object_msgs::DynamicObjectArray obs_arr_;

namespace
{
// 参考线首尾各沿端点航向外延 extend_len（直线外延），返回扩增后的拷贝。
// 车体角点越过参考线首/尾时，MatchToPath 只能把投影钳到端点，
// GetPathFrenetCoordinate 中 l = hypot(角点-端点) 会把纵向距离混进横向 l，
// 使 ego 的 min_l/max_l 虚大（路线终点附近实测可达 ±5.x）。
// 外延后角点可正常投影到端点切线，l 恢复为横向距离。
std::vector<ReferencePoint> ExtendReferenceLineEnds(
    const std::vector<ReferencePoint> &reference_points, const double extend_len)
{
  if (reference_points.size() < 2 || extend_len <= 0.0)
  {
    return reference_points;
  }

  constexpr double kExtendStep = 0.5;  // 外延点间距，与参考线重采样量级一致
  const int extra = static_cast<int>(std::ceil(extend_len / kExtendStep));

  std::vector<ReferencePoint> extended;
  extended.reserve(reference_points.size() + 2 * extra);

  // 头部：沿首点航向反向外延，s 递减（仅用于插值，不参与排序）
  const ReferencePoint &front = reference_points.front();
  for (int i = extra; i >= 1; --i)
  {
    const double d = i * kExtendStep;
    ReferencePoint p = front;
    p.set_x(front.get_x() - d * std::cos(front.heading()));
    p.set_y(front.get_y() - d * std::sin(front.heading()));
    p.set_s(front.s() - d);
    extended.emplace_back(p);
  }

  extended.insert(extended.end(), reference_points.begin(), reference_points.end());

  // 尾部：沿末点航向正向外延，s 递增
  const ReferencePoint &back = reference_points.back();
  for (int i = 1; i <= extra; ++i)
  {
    const double d = i * kExtendStep;
    ReferencePoint p = back;
    p.set_x(back.get_x() + d * std::cos(back.heading()));
    p.set_y(back.get_y() + d * std::sin(back.heading()));
    p.set_s(back.s() + d);
    extended.emplace_back(p);
  }

  return extended;
}
}  // namespace

PathTimeGraph::PathTimeGraph()
{
  GetRoadWidth();
  cur_region_id_ = -1;
  // cur_path_type_ = "NAN";
  zpollo::planning::BoundariesLoader boundarys_loader;
  const std::string sandArea_filename = "traj_files/sandArea.txt";
  // const std::string unload_filename = "traj_files/unloadArea.txt";
  // 沙堆
  boundarys_loader.LoadBoundaryFile(sandArea_filename);
  std::vector<std::vector<Vec2d>> sand_areas = boundarys_loader.GetBoundaries();
  sand_area_ = sand_areas.front();
  // 装载区
  const std::string load_filename = "traj_files/loadArea.txt";
  boundarys_loader.LoadBoundaryFile(load_filename);
  std::vector<std::vector<Vec2d>> load_areas = boundarys_loader.GetBoundaries();
  load_area_ = load_areas.front();
  // 卸载区
  const std::string unload_filename = "traj_files/unloadArea.txt";
  boundarys_loader.LoadBoundaryFile(unload_filename);
  std::vector<std::vector<Vec2d>> unload_areas = boundarys_loader.GetBoundaries();
  unload_area_ = unload_areas.front();
  // 停车场
  const std::string parking_filename = "traj_files/parkingArea.txt";
  boundarys_loader.LoadBoundaryFile(parking_filename);
  std::vector<std::vector<Vec2d>> parking_areas = boundarys_loader.GetBoundaries();
  parking_area_ = parking_areas.front();
}

PathTimeGraph::PathTimeGraph(const std::vector<const Obstacle *> &obstacles, const std::vector<ReferencePoint> &discretized_ref_points, const double s_start, const double s_end,
                             const double t_start, const double t_end, const std::array<double, 3> &init_d)
{
  if (s_start <= s_end)
  {
  }
  if (t_start <= t_end)
  {
  }
  path_range_.first = s_start;
  path_range_.second = s_end;
  time_range_.first = t_start;
  time_range_.second = t_end;
  init_d_ = init_d;
  // meeting_obs_sl_boundaries_.clear();
  is_meeting_ = false;
  is_follow_ = false;
  left_avoid_ = true;
  right_avoid_ = true;
  can_return_lane_ = true;
  SetupObstacles(obstacles, discretized_ref_points);
  GetRoadWidth();
}

PathTimeGraph::PathTimeGraph(const std::vector<const Obstacle *> &obstacles,
                             const std::vector<ReferencePoint> &discretized_ref_points,
                             const double s_start, const double s_end)
{

  path_range_.first = s_start;
  path_range_.second = s_end;
  is_meeting_ = false;
  is_follow_ = false;
  // left_avoid_ = true;
  // right_avoid_ = true;
  GetRoadWidth();
}

void PathTimeGraph::init(const std::vector<const Obstacle *> &obstacles,
                         const std::vector<ReferencePoint> &discretized_ref_points,
                         const double s_start,
                         const double s_end,
                         const double t_start,
                         const double t_end,
                         const std::array<double, 3> &init_d,
                         const ReferenceLine &narrow_road,
                         const double init_v)

{
  if (s_start <= s_end)
  {
  }
  if (t_start <= t_end)
  {
  }
  path_range_.first = s_start;
  path_range_.second = s_end;
  time_range_.first = t_start;
  time_range_.second = t_end;
  init_d_ = init_d;
  init_v_ = init_v;
  // meeting_obs_sl_boundaries_.clear();
  is_meeting_ = false;
  is_follow_ = false;
  left_avoid_ = true;
  right_avoid_ = true;
  can_return_lane_ = true;
  narrow_road_ = narrow_road;
  detour_obs_.clear();
  bounds_.clear();
  path_time_obstacle_map_.clear();
  path_time_obstacles_.clear();
  static_obs_sl_boundaries_.clear();
  avoid_obs_sl_boundaries_.clear();
  dynamic_obstacle_boxes_.clear();
  current_area_.clear();
  // bounds_.clear();
  discretized_ref_points_ = discretized_ref_points;
  PPose cur_point(cur_x_, cur_y_, 0.0);
  PPose end_point(cur_ref_end_x_, cur_ref_end_y_, 0.0);
  is_filter_ = true;
  is_filter_ = false;
  if (Math::GeometricMethod::isPointInPolygon(cur_point, load_area_) && Math::GeometricMethod::isPointInPolygon(end_point, load_area_))
  {
    cur_region_id_ = 1;
    current_area_ = load_area_;
  }
  else if (Math::GeometricMethod::isPointInPolygon(cur_point, unload_area_) && Math::GeometricMethod::isPointInPolygon(end_point, unload_area_))
  {
    cur_region_id_ = 2;
    current_area_ = unload_area_;
  }
  else if (Math::GeometricMethod::isPointInPolygon(cur_point, parking_area_) && Math::GeometricMethod::isPointInPolygon(end_point, parking_area_))
  {
    cur_region_id_ = 3;
    current_area_ = parking_area_;
  }
  else
  {
    cur_region_id_ = -1;
    is_filter_ = false;
  }

  SetupObstacles(obstacles, discretized_ref_points);
}

std::vector<std::vector<std::pair<double, double>>> PathTimeGraph::GetPathBlockingIntervals(const double t_start,
                                                                                            const double t_end,
                                                                                            const double t_resolution)
{
  // 每个时刻，每个障碍物的s_lower, s_upper
  std::vector<std::vector<std::pair<double, double>>> intervals;
  for (double t = t_start; t <= t_end; t += t_resolution)
  {
    intervals.push_back(GetPathBlockingIntervals(t));
  }

  return intervals;
}

// 每个时刻，每个障碍物的s_lower, s_upper
std::vector<std::pair<double, double>> PathTimeGraph::GetPathBlockingIntervals(const double t)
{
  if (time_range_.first <= t && t <= time_range_.second)
  {
  }
  std::vector<std::pair<double, double>> intervals;
  for (auto &pt_obstacle : path_time_obstacles_)
  {
    double maxs = pt_obstacle.max_s_;
    double maxt = pt_obstacle.max_t_;
    double mins = pt_obstacle.min_s_;
    double mint = pt_obstacle.min_t_;

    // std::cout << "maxt:" << maxt << std::endl;
    // std::cout << "mint:" << mint << std::endl;
    // std::cout << "max_s:" << maxs << std::endl;
    // std::cout << "min_s:" << mins << std::endl;
    // std::cout << "///////////////////////////////" << std::endl;

    if (t > maxt || t < mint)
    {
      continue;
    }
    // lerp 线性插值 接收三个数据 a,b,t 该函数返回a,b之间以t 为百分比的值
    double s_upper = common::math::lerp(maxs, mint, maxs, maxt, t);

    double s_lower = common::math::lerp(mins, mint, mins, maxt, t);

    intervals.emplace_back(s_lower, s_upper);
  }

  return intervals;
}

bool PathTimeGraph::is_InNarrow(const double start_s, const double end_s)
{
  std::vector<NarrowRoad> narrow_roads = narrow_road_.getNarrowRoad();
  for (auto const narrow_road : narrow_roads)
  {
    // 若在窄路
    if (!(end_s < narrow_road.start.s || narrow_road.end.s < start_s))
    {
      return true;
    }
  }
  return false;
}

// 求SL图
SL_Boundary PathTimeGraph::ComputeObstacleBoundary(
    const std::vector<Vec2d> &vertices,
    const std::vector<ReferencePoint> &discretized_ref_points)
{
  // std::cout<<"discretized_ref_points:"<<discretized_ref_points.size()<<"\n";
  double start_s(std::numeric_limits<double>::max());
  double end_s(std::numeric_limits<double>::lowest());
  double start_l(std::numeric_limits<double>::max());
  double end_l(std::numeric_limits<double>::lowest());
  // std::cout << "vertices.size" << vertices.size()<<  std::endl;
  // #pragma omp parallel for

  for (const auto &point : vertices) // 遍历顶点
  {
    // 找匹配点：端点外推版 —— 参考线首尾外的顶点 s 沿端点切线延伸、l 取切线垂直距离，
    // 避免投影钳到端点后纵向量混入 l（否则终点外正对线头的顶点 l 虚大为到端点的弦长）。
    auto sl_point = PathMatcher::GetPathFrenetCoordinateExtended(discretized_ref_points,
                                                                 point.x(), point.y());
    // std::cout<<"sl_point.s: " << sl_point.first <<std::endl;
    // std::cout<<"sl_point.l: " << sl_point.second <<std::endl;

    start_s = std::fmin(start_s, sl_point.first);
    end_s = std::fmax(end_s, sl_point.first);
    start_l = std::fmin(start_l, sl_point.second);
    end_l = std::fmax(end_l, sl_point.second);
  }

  if (Config_.FLAGS_plan_mode == false)
  {

    if (start_s >= (discretized_ref_points.back().accumulated_s_ + (Config_.front_edge_to_center + 1.5 * Config_.FLAGS_vehicle_length)))
    {
      /// std::cout << "障碍物在终点1.5倍车长外，忽略:" << discretized_ref_points.back().accumulated_s_ << std::endl;
      start_l = 100.0;
      end_l = 100.0;
    }
    else if (start_s >= (discretized_ref_points.back().accumulated_s_ + Config_.front_edge_to_center + 2.2))
    {
      if (end_l > -0.5 * Config_.FLAGS_vehicle_width && start_l < 0.5 * Config_.FLAGS_vehicle_width)
      {
      }
      else
      {
        start_l = 100.0;
        end_l = 100.0;
      }
    }
  }
  else
  {
    if (Config_.FLAGS_cur_gear == true)
    {
      if (start_s >= (std::max(discretized_ref_points.back().accumulated_s_ + (Config_.front_edge_to_center), cur_max_s_) + 1.5 * Config_.FLAGS_vehicle_length))
      {
        std::cout << "障碍物在终点1.5倍车长外，忽略:" << discretized_ref_points.back().accumulated_s_ << std::endl;
        start_l = 100.0;
        end_l = 100.0;
      }
      else if (start_s >= (discretized_ref_points.back().accumulated_s_ + Config_.front_edge_to_center))
      {
        // if (end_l > -0.5 * Config_.FLAGS_vehicle_width && start_l < 0.5 * Config_.FLAGS_vehicle_width)
        // {
        // }
        // else
        // {
        //   start_l = 100.0;
        //   end_l = 100.0;
        // }
      }
    }
    else
    {
      if (start_s >= (std::max(discretized_ref_points.back().accumulated_s_ + (Config_.back_edge_to_center), cur_max_s_) + Config_.obstacle_collision_distance))
      {
        /// std::cout << "障碍物在终点1.5倍车长外，忽略:" << discretized_ref_points.back().accumulated_s_ << std::endl;
        start_l = 100.0;
        end_l = 100.0;
      }
      else if (start_s >= (discretized_ref_points.back().accumulated_s_ + Config_.back_edge_to_center))
      {
        // if (end_l > -0.5 * Config_.FLAGS_vehicle_width && start_l < 0.5 * Config_.FLAGS_vehicle_width)
        // {
        // }
        // else
        // {
        //   start_l = 100.0;
        //   end_l = 100.0;
        // }
      }
    }
  }
  SL_Boundary sl_boundary;

  sl_boundary.start_l_ = start_l;
  sl_boundary.end_l_ = end_l;
  sl_boundary.start_s_ = start_s;
  sl_boundary.end_s_ = end_s;

  // std::cout << "dddddddd mapping static obstacle: "
  //     << ", start_s : " << sl_boundary.start_s_
  //     << ", end_s : " << sl_boundary.end_s_
  //     << ", start_l : " << sl_boundary.start_l_
  //     << ", end_l : " << sl_boundary.end_l_ << "\n";
  // std::cout << end_l << "ddd" <<start_s << std::endl;

  return sl_boundary;
}
void PathTimeGraph::SetupObstacles(
    const std::vector<const Obstacle *> &obstacles,
    const std::vector<ReferencePoint> &discretized_ref_points)
{

  const double total_time = Config_.FLAGS_prediction_total_time;
  uint32_t num_of_time_stamps_ = static_cast<uint32_t>(std::floor(total_time / Config_.eval_time_interval));

  // 遍历每个障碍物

  // for (const Obstacle obstacle : history_obs)
  // {
  //   obs_copy_2 = obstacle;
  //   SetStaticObstacle(&obs_copy_2, discretized_ref_points);
  // }
  // #pragma omp parallel for
  for (const Obstacle *obstacle : obstacles)
  {
    if (obstacle->IsVirtual())
    {
      continue;
    }

    GetRoadWidth();
    // 调用 SplitAndComputeBoundaries 函数获取分割标志和 SL_Boundary 列表
    auto sl_boundaries = SplitAndComputeBoundaries(obstacle->obstacle_id, obstacle->polygon_points, discretized_ref_points);

    // 遍历所有的 SL_Boundary 并处理
    if (!sl_boundaries.empty())
    {
      for (auto &sl_boundary : sl_boundaries)
      {
        checkObstacle(sl_boundary);
        CanAvoidObstacle(obstacle, sl_boundary);
        // 会车/跟车判断：MQTT 车辆，或感知车辆类障碍（以 object_msgs/Semantic.msg 为准）
        const bool is_mqtt_obstacle =
            obstacle->obstacle_id.find("mqtt") != std::string::npos;
        const bool is_perception_vehicle =
            !is_mqtt_obstacle &&
            (obstacle->obstacle_type == object_msgs::Semantic::CAR ||
             obstacle->obstacle_type == object_msgs::Semantic::TRUCK ||
             obstacle->obstacle_type == object_msgs::Semantic::BUS);
        // 先算会车标志，SetStaticObstacle 才能按 is_meeting_ 加宽左侧范围
        if (is_mqtt_obstacle || is_perception_vehicle)
        {
          SetMeetingObstacle(sl_boundary, discretized_ref_points);
        }
        SetStaticObstacle(obstacle, sl_boundary);
        if (is_mqtt_obstacle || is_perception_vehicle)
        {
          SetFollowObstacle(sl_boundary);
        }
      }
    }
    //  std::cout << "static2" <<std::endl;
    // 判断原车车道是否有障碍物
    // 只考虑动态障碍物的会车
    // if (obstacle->obstacle_velocity > 0.3)
    // {
    // }

    // if((std::abs (sl_boundary.start_s_ - path_range_.first ) <= 100) &&
    //       obstacle->HasTrajectory()){
    //   SetPredictedObstacle(obstacle, discretized_ref_points);

    // }
    if (!obstacle->HasTrajectory()) // 没有预测轨迹就是静态障碍物
    {
    }
    else if (false)
    {

      // std::cout << "dynamic" <<std::endl;
      SetDynamicObstacle(obstacle, discretized_ref_points);
      // 计算每个时间点的位置，转换成标定框加入动态障碍物队列
      std::vector<Box2d> box_by_time;
      for (uint32_t t = 0; t <= num_of_time_stamps_; ++t)
      {
        PlanningTrajectoryPoint trajectory_point = obstacle->GetPointAtTime(t * Config_.eval_time_interval);

        Box2d obstacle_box = obstacle->GetBoundingBox(trajectory_point);
        static constexpr double kBuff = 0.5;
        Box2d expanded_obstacle_box = Box2d(obstacle_box.center(), obstacle_box.heading(),
                                            obstacle_box.length() + kBuff, obstacle_box.width() + kBuff);
        box_by_time.push_back(expanded_obstacle_box);
      }
      dynamic_obstacle_boxes_.push_back(std::move(box_by_time));
    }
  }
  // std::cout << "static_obs_sl_boundaries_:" << static_obs_sl_boundaries_.size() << "\n";
  // std::cout << "[" << path_range_.first << "," << path_range_.second << "]"
  //           << "\n";

  std::sort(static_obs_sl_boundaries_.begin(), static_obs_sl_boundaries_.end(), [](const SL_Boundary &sl0, const SL_Boundary &sl1)
            { return sl0.start_s_ < sl1.start_s_; });

  for (auto &path_time_obstacle : path_time_obstacle_map_)
  {
    //
    if (path_time_obstacle.second.upper_left_point_.s() == 0 && path_time_obstacle.second.upper_right_point_.s() == 0)
    {
      continue;
    }
    path_time_obstacles_.push_back(path_time_obstacle.second); // 存ST图
  }
}

// 处理多边形分割并计算分割后多边形的 SL_Boundary
double PathTimeGraph::GoalBandUpperS() const
{
  if (discretized_ref_points_.empty())
  {
    return path_range_.second;
  }
  // 终点外容忍带上界 = max(线尾+轮廓+碰撞距, 自车轮廓+前瞻)：
  // 前进在自车轮廓（cur_max_s_）基础上再考虑 50m，后退考虑 10m，
  // 保证终点外带内障碍与车前（后）近处障碍都不被过滤丢弃。
  const double lookahead = (Config_.FLAGS_cur_gear == false) ? 10.0 : 50.0;
  const double edge = (Config_.FLAGS_cur_gear == false)
                          ? Config_.back_edge_to_center
                          : Config_.front_edge_to_center;
  const double goal_band =
      std::max(discretized_ref_points_.back().accumulated_s_ + edge,
               cur_max_s_) +
      Config_.obstacle_collision_distance;
  return std::max(goal_band, cur_max_s_ + lookahead);
}

namespace
{
// 裁剪防御上限：单块最多切分数 / 单个障碍物总切片数 / 顶点数 / 坐标范围 / 退化宽度。
constexpr int kMaxClipPieces = 200;
constexpr int kMaxTotalClipPieces = 500;
constexpr size_t kMaxClipVertices = 2000;
constexpr double kMaxClipCoord = 1e8;
constexpr double kMinClipWidth = 1e-3;

// 半平面裁剪（Sutherland-Hodgman）：保留 normal·p >= offset 的一侧。
std::vector<Vec2d> ClipPolygonByHalfPlane(const std::vector<Vec2d> &polygon,
                                          const Vec2d &normal, const double offset)
{
  std::vector<Vec2d> clipped;
  const size_t n = polygon.size();
  if (n < 3)
  {
    return clipped;
  }
  clipped.reserve(n + 2);
  for (size_t i = 0; i < n; ++i)
  {
    const Vec2d &cur = polygon[i];
    const Vec2d &next = polygon[(i + 1) % n];
    const double cur_d = normal.InnerProd(cur) - offset;
    const double next_d = normal.InnerProd(next) - offset;
    if (cur_d >= 0.0)
    {
      clipped.push_back(cur);
    }
    if ((cur_d > 0.0 && next_d < 0.0) || (cur_d < 0.0 && next_d > 0.0))
    {
      const double ratio = cur_d / (cur_d - next_d);
      clipped.emplace_back(cur.x() + ratio * (next.x() - cur.x()),
                           cur.y() + ratio * (next.y() - cur.y()));
    }
  }
  return clipped;
}

// 沿最小外接矩形长边方向按 step 米切分多边形：
// 外接矩形只用于确定切分方向，切线与长边垂直；
// 切片顶点来自原始多边形的顶点/边与切线的交点（不引入外接矩形角点）。
// 返回空表示不切（顶点不足、退化、长度 <= step、异常输入等）。
std::vector<std::vector<Vec2d>> SplitPolygonByObbLength(
    const std::vector<Vec2d> &vertices, const double step)
{
  std::vector<std::vector<Vec2d>> pieces;
  if (vertices.size() < 3 || step <= 0.0 ||
      vertices.size() > kMaxClipVertices)
  {
    return pieces;
  }
  for (const auto &pt : vertices)
  {
    if (!std::isfinite(pt.x()) || !std::isfinite(pt.y()) ||
        std::abs(pt.x()) > kMaxClipCoord || std::abs(pt.y()) > kMaxClipCoord)
    {
      return pieces;
    }
  }

  // MinAreaBoundingBox() 内部对非凸多边形会再求凸包且忽略失败返回值，
  // 共线等退化输入会递归到空多边形；先自己求凸包并检查，失败则不切。
  common::math::Polygon2d hull;
  if (!common::math::Polygon2d::ComputeConvexHull(vertices, &hull) ||
      !hull.is_convex())
  {
    return pieces;
  }

  const Box2d obb = hull.MinAreaBoundingBox();
  double heading = obb.heading();
  double length = obb.length();
  double width = obb.width();
  // length 沿 heading，不保证是长边，统一成沿长边切。
  if (width > length)
  {
    heading += M_PI_2;
    std::swap(length, width);
  }
  if (!std::isfinite(heading) || !std::isfinite(length) ||
      length <= 1.5 * step || width < kMinClipWidth)
  {
    return pieces;
  }

  const Vec2d u_dir = Vec2d::CreateUnitVec2d(heading);
  double u_min = std::numeric_limits<double>::max();
  double u_max = std::numeric_limits<double>::lowest();
  for (const auto &pt : vertices)
  {
    const double u = u_dir.InnerProd(pt);
    u_min = std::fmin(u_min, u);
    u_max = std::fmax(u_max, u);
  }
  if (!(u_max > u_min))
  {
    return pieces;
  }

  // 异常超长输入不切，避免片数溢出或产生海量切片。
  const double slice_count = std::ceil((u_max - u_min) / step);
  if (!std::isfinite(slice_count) || slice_count < 1.0 ||
      slice_count > static_cast<double>(kMaxClipPieces))
  {
    return pieces;
  }
  const int num_pieces = static_cast<int>(slice_count);
  pieces.reserve(num_pieces);
  for (int k = 0; k < num_pieces; ++k)
  {
    const double lo = u_min + k * step;
    const double hi = std::fmin(u_max, lo + step);
    std::vector<Vec2d> piece = ClipPolygonByHalfPlane(vertices, u_dir, lo);
    piece = ClipPolygonByHalfPlane(piece, Vec2d(-u_dir.x(), -u_dir.y()), -hi);
    if (piece.size() < 3)
    {
      // 出现 <3 顶点的退化薄片（相切/零宽/尖刺）：保守起见放弃整块裁剪，
      // 返回空让调用方回退原始/父片，保证原始顶点一个都不丢。
      // 正常有面积的切片不会走到这里，不增加额外计算。
      return {};
    }
    pieces.emplace_back(std::move(piece));
  }
  return pieces;
}
}  // namespace

std::vector<SL_Boundary> PathTimeGraph::SplitAndComputeBoundaries(
    const std::string &id,
    const std::vector<Vec2d> &vertices,
    const std::vector<ReferencePoint> &discretized_ref_points)
{
  std::vector<SL_Boundary> sl_boundaries;
  SL_Boundary original_sl_boundary = ComputeObstacleBoundary(vertices, discretized_ref_points);

  // 裁剪分辨率（m）：参数表可配，异常值回退 1m。
  const double clip_step =
      (Config_.obstacle_clip_length_m > 0.0)
          ? Config_.obstacle_clip_length_m
          : 1.0;

  // 只对进入考虑范围的障碍物裁剪：终点外容忍带之外 / 规划起点后方 /
  // 道路宽度之外的整体障碍物保持原边界，交给后续过滤。
  // 横向完全落在道路左右边界内的障碍物也不需要裁剪（纵向范围判断不变）。
  // 纵向跨度 <= 裁剪分辨率时本身就只够一片，也不需要裁剪。
  if (original_sl_boundary.start_s_ > GoalBandUpperS() ||
      original_sl_boundary.end_s_ < path_range_.first ||
      original_sl_boundary.start_l_ > left_width_ ||
      original_sl_boundary.end_l_ < -right_width_ ||
      (original_sl_boundary.start_l_ >= -right_width_ &&
       original_sl_boundary.end_l_ <= left_width_) ||
      (original_sl_boundary.end_s_ - original_sl_boundary.start_s_ <= 1.5 * clip_step))
  {
    sl_boundaries.push_back(original_sl_boundary);
    return sl_boundaries;
  }

  // 考虑范围内：沿最小外接矩形长边、按参数表分辨率切片。
  // 多块多边形是原障碍物的完整分解，拼起来与原障碍物一致。
  const std::vector<std::vector<Vec2d>> pieces =
      SplitPolygonByObbLength(vertices, clip_step);
  if (pieces.empty())
  {
    sl_boundaries.push_back(original_sl_boundary);
    return sl_boundaries;
  }

  // 添加一个最终切片：记录可视化下标 + 追加 obs_arr_。
  auto append_piece = [&](SL_Boundary &&boundary, const std::vector<Vec2d> &polygon)
  {
    // 仅可视化：记录该切片在 obs_arr_ 中即将占据的下标，供“最近切片标红”使用
    boundary.viz_index = obs_arr_.objects.size();
    sl_boundaries.push_back(std::move(boundary));

    // 可视化：裁剪后的多边形追加到障碍物显示数组（沿用原逻辑）
    object_msgs::DynamicObject object;
    object.shape.footprint.points.resize(polygon.size());
    object.id = id;
    for (size_t i = 0; i < polygon.size(); ++i)
    {
      object.shape.footprint.points[i].x = polygon[i].x();
      object.shape.footprint.points[i].y = polygon[i].y();
    }
    obs_arr_.objects.emplace_back(object);
  };

  sl_boundaries.reserve(pieces.size());
  for (const auto &polygon : pieces)
  {
    SL_Boundary piece_boundary = ComputeObstacleBoundary(polygon, discretized_ref_points);

    // 第二遍裁剪：只针对“横跨道路左右边界 + 纵向 s 跨度仍 > 1.1 倍分辨率”的混合片。
    // 目的：把 L 型转角片拆成“前段横挡”和“外侧纵边”，避免外侧纵边用较小的
    // start_s_ 继承中心带 gap（或大停距）造成不必要的提前停。
    // 完全在边界内/外的片不再切；只做一遍，且受总片数上限保护。
    const bool inside_lateral =
        piece_boundary.start_l_ >= -right_width_ &&
        piece_boundary.end_l_ <= left_width_;
    const bool outside_lateral =
        piece_boundary.start_l_ > left_width_ ||
        piece_boundary.end_l_ < -right_width_;
    const bool straddles_lateral = !inside_lateral && !outside_lateral;
    const bool long_s =
        (piece_boundary.end_s_ - piece_boundary.start_s_) > 1.8 * clip_step;

    std::vector<std::vector<Vec2d>> sub_pieces;
    if (straddles_lateral && long_s)
    {
      sub_pieces = SplitPolygonByObbLength(polygon, clip_step);
    }

    // 不满足第二遍条件 / 切不出来 / 超过总片数上限：保留第一遍的片。
    if (sub_pieces.empty() ||
        static_cast<int>(sl_boundaries.size()) +
                static_cast<int>(sub_pieces.size()) >
            kMaxTotalClipPieces)
    {
      append_piece(std::move(piece_boundary), polygon);
      continue;
    }

    for (const auto &sub_polygon : sub_pieces)
    {
      append_piece(ComputeObstacleBoundary(sub_polygon, discretized_ref_points),
                   sub_polygon);
    }
  }
  return sl_boundaries;
}

bool PathTimeGraph::canRecoverDrive(const double cur_x, const double cur_y,
                                    const double cur_heading, const std::vector<ReferencePoint> &discretized_ref_points)
{
  PPose car_center = Math::GeometricMethod::calCenterPoint(cur_x, cur_y,
                                                           cur_heading, Config_.FLAGS_vehicle_length, Config_.back_edge_to_center);
  Box2d car_box({car_center.x, car_center.y}, cur_heading, Config_.FLAGS_vehicle_length,
                Config_.FLAGS_vehicle_width);
  std::vector<Vec2d> car_polygon_points = car_box.get_corners();
  // 首尾外延参考线，避免角点越过线端后 l 混入纵向分量
  const std::vector<ReferencePoint> extended_ref_points =
      ExtendReferenceLineEnds(discretized_ref_points,
                              Config_.FLAGS_vehicle_length + Config_.path_output_resolution);
  SL_Boundary car_sl_boundary = ComputeObstacleBoundary(car_polygon_points, extended_ref_points);
  // 如果原车道无障碍物，且车辆完全进入原车道，则表示绕障结束。
  if (can_return_lane_ &&
      car_sl_boundary.start_l_ > -0.5 * Config_.FLAGS_default_reference_line_width &&
      car_sl_boundary.end_l_ < 0.5 * Config_.FLAGS_default_reference_line_width)
  {
    return true;
  }
  return false;
}

void PathTimeGraph::checkObstacle(const SL_Boundary &sl_boundary)
{

  // std::string obstacle_id = obstacle->obstacle_id; // 赋值id
  // SL_Boundary sl_boundary = ComputeObstacleBoundary(obstacle->polygon_points, discretized_ref_points);
  double left_width = 0.5 * Config_.FLAGS_default_reference_line_width;
  double right_width = 0.5 * Config_.FLAGS_default_reference_line_width;

  if (Config_.FLAGS_plan_mode == false)
  {
    if (cur_max_l_ >= 0)
    {
      left_width = std::max(left_width, std::abs(cur_max_l_ + Config_.FLAGS_lateral_ignore_buffer));
    }
    if (cur_min_l_ <= 0)
    {
      right_width = std::max(right_width, std::abs(cur_min_l_ - 0.5));
    }
  }
  else
  {
    if (cur_max_l_ >= 0)
    {
      left_width = std::max(left_width, std::abs(cur_max_l_ + Config_.FLAGS_lateral_ignore_buffer));
    }
    if (cur_min_l_ <= 0)
    {
      right_width = std::max(right_width, std::abs(cur_min_l_ - 0.5));
    }
  }

  if (sl_boundary.start_s_ > path_range_.first + 40.0 ||
      sl_boundary.end_s_ < (path_range_.first) - 26.0 ||
      sl_boundary.start_l_ > left_width ||
      sl_boundary.end_l_ < -right_width)
  {
    // std::cout << "Obstacle [" << obstacle_id << "] is out of range."<<"\n";
    return;
  }

  can_return_lane_ = false;
}

void PathTimeGraph::SetMeetingObstacle(const SL_Boundary &sl_boundary, const std::vector<ReferencePoint> &discretized_ref_points)
{

  // is_meeting_ = false;
  // for (const Obstacle *obstacle : obstacles)
  // {
  //   // 只考虑动态障碍物
  //   if (obstacle->obstacle_velocity < 0.3)
  //   {
  //     continue;
  //   }
  // std::string obstacle_id = obstacle->obstacle_id; // 赋值id

  // SL_Boundary sl_boundary = ComputeObstacleBoundary(obstacle->polygon_points, discretized_ref_points);

  // 初步设置会车时，ROI的宽度为b-d。
  /*
  a    b    c     d    e
  ||     |     ||     |     ||
  ||     |     ||     |     ||
  ||     |     ||   ego ||
  ||     |     ||     |     ||
  */

  double left_width;
  // left_width = Config_.FLAGS_default_reference_line_width / 2.0 + Config_.FLAGS_default_reference_line_width;
  // 左侧半个车道内
  left_width = 1.0 * Config_.FLAGS_default_reference_line_width;
  // 当前默认右侧无道路。后续可调整
  // double right_width = Config_.FLAGS_default_reference_line_width * 0.5;
  // 当前车道中心线
  double right_width = Config_.FLAGS_default_reference_line_width * 0.5 ;
  if (sl_boundary.start_s_ > std::min(path_range_.second + 50.0, (discretized_ref_points.back().accumulated_s_ + Config_.front_edge_to_center + 1.0)) ||
      // sl_boundary.start_s_ < (path_range_.first - 10) ||
      // sl_boundary.end_s_ > path_range_.second ||
      sl_boundary.end_s_ < (path_range_.first - 35) ||
      sl_boundary.start_l_ > left_width ||
      sl_boundary.end_l_ < right_width ||
      // 以 right_width 为基准，右侧延伸量大于左侧延伸量：障碍物大部分在本车道，不按会车处理
      std::abs(sl_boundary.start_l_ - right_width) >
          std::abs(sl_boundary.end_l_ - right_width))
  {
    // std::cout << "Obstacle [" << obstacle_id << "] is out of range."<<"\n";
    return;
  }
  // if ((sl_boundary.start_s_ * sl_boundary.end_s_ < 0) && (sl_boundary.start_l_ * sl_boundary.end_l_ < 0))
  // {
  //   return;
  // }

  // if (std::abs(sl_boundary.end_s_ - sl_boundary.start_s_) > (50.0))
  // {
  //   return;
  // }

  is_meeting_ = true;
}

void PathTimeGraph::SetFollowObstacle(const SL_Boundary &sl_boundary)
{

  // for (const Obstacle *obstacle : obstacles)
  // {
  //   // 只考虑动态障碍物
  //   if (obstacle->obstacle_velocity < 0.3)
  //   {
  //     continue;
  //   }
  // std::string obstacle_id = obstacle->obstacle_id; // 赋值id

  // SL_Boundary sl_boundary = ComputeObstacleBoundary(obstacle->polygon_points, discretized_ref_points);

  // 跟车ROI，当前车道前方
  double left_width = 0.5 * Config_.FLAGS_default_reference_line_width;
  double right_width = Config_.FLAGS_default_reference_line_width * 0.5;
  if (sl_boundary.start_s_ > path_range_.first + 60 ||
      // sl_boundary.start_s_ < (path_range_.first - 10) ||
      // sl_boundary.end_s_ > path_range_.second ||
      sl_boundary.end_s_ < (path_range_.first) ||
      sl_boundary.start_l_ > left_width ||
      sl_boundary.end_l_ < -right_width)
  {
    // std::cout << "Obstacle [" << obstacle_id << "] is out of range."<<"\n";
    return;
  }

  is_follow_ = true;
}

// 判断是否能够绕障碍物
void PathTimeGraph::CanAvoidObstacle(const Obstacle *obstacle,
                                     SL_Boundary &sl_boundary)
{

  // SL_Boundary sl_boundary = ComputeObstacleBoundary(obstacle->polygon_points, discretized_ref_points);

  double left_max = 1.5 * Config_.FLAGS_default_reference_line_width;
  double right_max = 0.5 * Config_.FLAGS_default_reference_line_width;
  // 若包含窄路段，则调整范围
  if (is_InNarrow(path_range_.first, path_range_.second))
  {
    narrow_road_.GetLaneWidth(path_range_.first, &left_max, &right_max);
    // std::cout << "narrow_road_+++++++++" << std::endl;
  }
  double max_l = 60.0;
  if (Config_.FLAGS_enable_detour)
  {
    max_l = 60.0;
  }
  if (sl_boundary.start_s_ > path_range_.first + max_l ||
      sl_boundary.end_s_ < (path_range_.first - 15) ||
      sl_boundary.start_l_ > left_max ||
      sl_boundary.end_l_ < -right_max)
  {
    // std::cout << "Obstacle [" << obstacle_id << "] is out of range."<<"\n";
    return;
  }

  // 若存在纵向距离小于8 m的障碍物，则无法绕障。(暂定8m)
  if (Config_.FLAGS_enable_detour)
  {
    if (sl_boundary.start_s_ - path_range_.first - Config_.front_edge_to_center < 8.0)
    {
      left_avoid_ = false;
      right_avoid_ = false;
      // std::cout << "小于8m" << std::endl;
      // return;
    }
  }
  // 若存在导致左侧横向空间小于7m的障碍物，则左侧无法绕障。
  if (left_max - sl_boundary.end_l_ < 6.0)
  {
    left_avoid_ = false;
    // std::cout << "left_max : " << left_max << ", sl_boundary.end_l:  " << sl_boundary.end_l_ << std::endl;
  }
  // 若存在导致右侧横向空间小于7m的障碍物，则右侧无法绕障。
  // 障碍物在车道线左侧
  if (sl_boundary.start_l_ > 0)
  {
    if (sl_boundary.start_l_ + right_max < 6.0)
    {
      right_avoid_ = false;
      // std::cout << "right_max + sl_boundary.start_l_ +++" << sl_boundary.start_l_ + right_max << std::endl;
      // std::cout << "right_max : " << right_max << ", sl_boundary.start_l_:  " << sl_boundary.start_l_ << std::endl;
    }
  }
  else
  {
    // std::cout << "sl_boundary.start_l_ < 0" << std::endl;

    right_avoid_ = false;
  }
  sl_boundary.obstacle_id = obstacle->obstacle_id;
  sl_boundary.timestamp_ = obstacle->timestamp_;
  sl_boundary.obstacle_velocity = obstacle->obstacle_velocity;
  sl_boundary.obstacle_theta = obstacle->obstacle_theta;
  sl_boundary.centerpoint = obstacle->centerpoint;
  sl_boundary.obstacle_length = obstacle->obstacle_length;
  sl_boundary.obstacle_width = obstacle->obstacle_width;
  sl_boundary.obstacle_type = obstacle->obstacle_type;

  // 绕障障碍物存储
  std::vector<Vec2d> detour_obs_points;
  for (size_t i = 0; i < obstacle->polygon_points.size(); i++)
  {
    // geometry_msgs::Point point;
    Vec2d point;
    point.set_x(obstacle->polygon_points[i].x());
    point.set_y(obstacle->polygon_points[i].y());
    detour_obs_points.emplace_back(point);
  }
  detour_obs_.emplace_back(detour_obs_points);

  // 障碍物类型
  sl_boundary.SetBoundaryType(SL_Boundary::BoundaryType::YIELD);
  if (sl_boundary.obstacle_velocity < 0.1)
    sl_boundary.is_static_obstacle = true;
  else
    sl_boundary.is_static_obstacle = false;
  avoid_obs_sl_boundaries_.push_back(sl_boundary);
}

// 需要处理SL_Boundary和ST_Boundary两个对象
void PathTimeGraph::SetStaticObstacle(const Obstacle *obstacle,
                                      SL_Boundary &sl_boundary)
{
  //***************临时处理，当栅格规划时，区域外的障碍物都不处理 *******************
  // if(Config_.FLAGS_plan_mode == true && Config_.FLAGS_cur_gear == false ){
  //   auto poly_points = obstacle->polygon_points;
  //   bool obs_is_in_area = false;
  //   for(const auto pt:poly_points){
  //     PPose point(pt.x(), pt.y(),0.0);
  //     if(Math::GeometricMethod::isPointInPolygon(point, current_area_)){
  //       obs_is_in_area = true;
  //       break;
  //     }
  //   }
  //   if(!obs_is_in_area){
  //     return;
  //   }
  // }

  // //划定沙堆区域不考虑障碍物
  // if(Config_.FLAGS_plan_mode == true && Config_.FLAGS_cur_gear == false ){
  //   auto poly_points = obstacle->polygon_points;
  //   bool obs_is_in_area = true;
  //   for(const auto pt:poly_points){
  //     PPose point(pt.x(), pt.y(),0.0);
  //     if(!Math::GeometricMethod::isPointInPolygon(point, current_area_)){
  //       obs_is_in_area = false;
  //       break;
  //     }
  //   }
  //   if(obs_is_in_area){
  //     return;
  //   }
  // }

  // 滤除当前区域外的障碍物
  if (is_filter_)
  {
    auto poly_points = obstacle->polygon_points;
    bool obs_is_in_area = false;
    for (const auto pt : poly_points)
    {
      PPose point(pt.x(), pt.y(), 0.0);
      if (Math::GeometricMethod::isPointInPolygon(point, current_area_))
      {
        obs_is_in_area = true;
        break;
      }
    }
    if (!obs_is_in_area && current_area_.size() >= 3)
    {
      return;
    }
  }

  // 排土线动态过滤（倒车末段）：过滤框由 LaneFollowPlanner 每周期按
  // 「倒车 + 最后一条参考线」条件更新，空 = 关闭。完全落在框内的静态障碍
  // （排土线）不参与障碍停车判定，允许矿卡轮廓倒出排土线。
  // FLAGS_cur_gear==false 即倒车：与框生成条件一致的双保险，
  // 防止其他来源填充 sand_area_ 时在前进状态下误过滤。
  if (!sand_area_.empty() && !Config_.FLAGS_cur_gear)
  {
    bool obs_all_in_area = true;
    for (const auto pt : obstacle->polygon_points)
    {
      PPose point(pt.x(), pt.y(), 0.0);
      if (!Math::GeometricMethod::isPointInPolygon(point, sand_area_))
      {
        obs_all_in_area = false;
        break;
      }
    }
    if (obs_all_in_area)
    {
      return;
    }
  }
  //********************************************* **********************

  std::string obstacle_id = obstacle->obstacle_id; // 赋值id

  double left_width = 0.5 * Config_.FLAGS_default_reference_line_width;
  double right_width = 0.5 * Config_.FLAGS_default_reference_line_width;

  double s_min = path_range_.first;
  // 正常行驶
  if (Config_.FLAGS_enable_detour == false)
  {
    // left_width = 0.5 * Config_.FLAGS_default_reference_line_width;
    // right_width = 0.5 * Config_.FLAGS_default_reference_line_width;
    s_min = path_range_.first + Config_.obstacle_ignore_distance;
  }
  // 绕障中
  else
  {
    left_width = 1.5 * Config_.FLAGS_default_reference_line_width;
    right_width = 0.5 * Config_.FLAGS_default_reference_line_width;
    if (is_InNarrow(path_range_.first, path_range_.second))
    {
      narrow_road_.GetLaneWidth(path_range_.first, &left_width, &right_width);
    }
    s_min = path_range_.first;
  }

  if (Config_.FLAGS_default_reference_line_offset > 0.0)
  {
    right_width = right_width - 2 * Config_.FLAGS_default_reference_line_offset;
  }
  if (Config_.FLAGS_default_reference_line_offset < 0.0)
  {
    left_width = left_width + 2 * Config_.FLAGS_default_reference_line_offset;
  }

  // if(cur_max_l_ >= 0){
  //   left_width = std::max(left_width, std::abs(cur_max_l_+ Config_.FLAGS_lateral_ignore_buffer));
  // }
  // if(cur_min_l_ <= 0)
  // {
  //   right_width = std::max(right_width, std::abs(cur_min_l_ - 0.7));
  // }
  if (Config_.FLAGS_plan_mode == false)
  {
    if (cur_max_l_ >= 0)
    {
      left_width = std::max(left_width, std::abs(cur_max_l_ - 3.5));
    }
    if (cur_min_l_ <= 0)
    {
      if (!(obstacle->obstacle_id.find("mqtt") == std::string::npos))
      {
        right_width = std::max(right_width, std::abs(cur_min_l_ + 3.5));
      }
      else
      {
        right_width = std::max(right_width, std::abs(cur_min_l_ + 3.5));
      }
    }
  }
  else
  {
    if (cur_max_l_ >= 0)
    {
      left_width = std::max(left_width, std::abs(cur_max_l_ - 3.5));
    }
    if (cur_min_l_ <= 0)
    {
      right_width = std::max(right_width, std::abs(cur_min_l_ + 3.5));
    }
  }

  // 会车（通常左侧对向车）：按自车实际 max_l + 安全缓冲加宽左侧范围，
  // 使左侧会车障碍更容易进入静态障碍/停距统计。
  if (is_meeting_ && cur_max_l_ >= 0.0)
  {
    left_width = std::max(
        left_width,
        std::abs(cur_max_l_ + Config_.meeting_left_width_buffer_m));
  }
  // std::cout << " cur_max_l_: " << cur_max_l_ << ", cur_min_l_:" << cur_min_l_ << std::endl;
  //  SL的ROI范围
  //  这里可以根据start_s_/end_s_来计算实际变化的道路宽度
  //  上界用终点外容忍带（GoalBandUpperS），与 Split 过滤一致：
  //  带内终点外障碍进入停车统计，带外丢弃。
  if (sl_boundary.start_s_ > GoalBandUpperS() ||
      // sl_boundary.start_s_ < path_range_.first ||
      // sl_boundary.end_s_ > path_range_.second ||
      sl_boundary.end_s_ < s_min ||
      sl_boundary.start_l_ > left_width ||
      sl_boundary.end_l_ < -right_width)
  {
    // std::cout << "SL-Graph mapping static obstacle: " << obstacle_id
    //       << ", start_s : " << sl_boundary.start_s_
    //       << ", end_s : " << sl_boundary.end_s_
    //       << ", start_l : " << sl_boundary.start_l_
    //       << ", end_l : " << sl_boundary.end_l_ << "\n";
    // std::cout << "Obstacle [" << obstacle_id << "] is out of range."<<"\n";
    return;
  }
  // if(sl_boundary.end_s_ - sl_boundary.start_l_ > (obstacle->obstacle_length + obstacle->obstacle_width + 10) ||
  // ((sl_boundary.start_s_ * sl_boundary.end_s_ < 0) && (sl_boundary.start_l_ * sl_boundary.end_l_ <0))){
  //   return;
  // }
  // if ((sl_boundary.start_s_ * sl_boundary.end_s_ < 0) && (sl_boundary.start_l_ * sl_boundary.end_l_ < 0))
  // {
  //   return;
  // }

  // if (!(obstacle->obstacle_id.find("mqtt") == std::string::npos) &&
  //     std::abs(sl_boundary.end_s_ - sl_boundary.start_s_) > (obstacle->obstacle_length + obstacle->obstacle_width + 10))
  // {
  //   return;
  // }
  // if (std::abs(sl_boundary.end_s_ - sl_boundary.start_s_) > (50.0))
  // {
  //   return;
  // }
  // SL障碍物基本信息
  sl_boundary.obstacle_id = obstacle->obstacle_id;
  sl_boundary.timestamp_ = obstacle->timestamp_;
  sl_boundary.obstacle_velocity = obstacle->obstacle_velocity;
  sl_boundary.obstacle_theta = obstacle->obstacle_theta;
  sl_boundary.centerpoint = obstacle->centerpoint;
  sl_boundary.obstacle_length = obstacle->obstacle_length;
  sl_boundary.obstacle_width = obstacle->obstacle_width;
  sl_boundary.obstacle_type = obstacle->obstacle_type;

  // 障碍物类型
  sl_boundary.SetBoundaryType(SL_Boundary::BoundaryType::YIELD);
  if (sl_boundary.obstacle_velocity < 0.1)
    sl_boundary.is_static_obstacle = true;
  else
    sl_boundary.is_static_obstacle = false;

  // ST障碍物基本信息
  path_time_obstacle_map_[obstacle_id].obstacle_id = obstacle_id;
  path_time_obstacle_map_[obstacle_id].timestamp_ = obstacle->timestamp_;
  path_time_obstacle_map_[obstacle_id].obstacle_velocity = obstacle->obstacle_velocity;
  path_time_obstacle_map_[obstacle_id].obstacle_theta = obstacle->obstacle_theta;
  path_time_obstacle_map_[obstacle_id].centerpoint = obstacle->centerpoint;
  path_time_obstacle_map_[obstacle_id].obstacle_length = obstacle->obstacle_length;
  path_time_obstacle_map_[obstacle_id].obstacle_width = obstacle->obstacle_width;
  path_time_obstacle_map_[obstacle_id].obstacle_type = obstacle->obstacle_type;
  if (path_time_obstacle_map_[obstacle_id].obstacle_velocity < 0.1)
    path_time_obstacle_map_[obstacle_id].is_static_obstacle = true;
  else
    path_time_obstacle_map_[obstacle_id].is_static_obstacle = false;

  //
  path_time_obstacle_map_[obstacle_id].set_bottom_left_point(SetPathTimePoint(obstacle_id, sl_boundary.start_s_, 0.0));
  path_time_obstacle_map_[obstacle_id].set_bottom_right_point(SetPathTimePoint(obstacle_id, sl_boundary.start_s_, Config_.FLAGS_trajectory_time_length));
  path_time_obstacle_map_[obstacle_id].set_upper_left_point(SetPathTimePoint(obstacle_id, sl_boundary.end_s_, 0.0));
  path_time_obstacle_map_[obstacle_id].set_upper_right_point(SetPathTimePoint(obstacle_id, sl_boundary.end_s_, Config_.FLAGS_trajectory_time_length));

  // 存储上下边界变量
  std::vector<STPoint> upper_points;
  std::vector<STPoint> lower_points;
  upper_points.emplace_back(sl_boundary.end_s_, 0.0);
  upper_points.emplace_back(sl_boundary.end_s_, Config_.FLAGS_trajectory_time_length);
  lower_points.emplace_back(sl_boundary.start_s_, 0.0);
  lower_points.emplace_back(sl_boundary.start_s_, Config_.FLAGS_trajectory_time_length);
  path_time_obstacle_map_[obstacle_id].SetUpper_points(upper_points);
  path_time_obstacle_map_[obstacle_id].SetLower_points(lower_points);
  // 障碍物边界类型，测试使用
  path_time_obstacle_map_[obstacle_id].SetBoundaryType(ST_Boundary::BoundaryType::YIELD);

  // static_obs_sl_boundaries_.push_back(std::move(sl_boundary));
  static_obs_sl_boundaries_.emplace_back(sl_boundary);

  // std::cout << "SL-Graph mapping static obstacle: " << obstacle_id
  //           << ", start_s : " << sl_boundary.start_s_
  //           << ", end_s : " << sl_boundary.end_s_
  //           << ", start_l : " << sl_boundary.start_l_
  //           << ", end_l : " << sl_boundary.end_l_ << "\n";
}

const std::vector<ST_Boundary> &PathTimeGraph::GetPathTimeObstacles() const
{
  return path_time_obstacles_;
}

// 只需要处理ST_Boundary对象
void PathTimeGraph::SetDynamicObstacle(const Obstacle *obstacle,
                                       const std::vector<ReferencePoint> &discretized_ref_points)
{
  double relative_time = time_range_.first; // 0s

  while (relative_time < time_range_.second) // 8s
  {
    // 循环遍历障碍物轨迹中的每一个点，每个点画一个ST图，最后把所有ST图组合起来，形成动态障碍物的ST图
    PlanningTrajectoryPoint point = obstacle->GetPointAtTime(relative_time);
    // std::cout << "*relative_time1:" << relative_time << "\n";
    // std::cout << "*relative_time2:" << point.relative_time << "\n";
    // std::cout << "--------------------------"
    //           << "\n";

    // GetBoundingBox包括：障碍物预测轨迹点的位置，朝向，障碍物的长和宽
    Box2d box = obstacle->GetBoundingBox(point);

    SL_Boundary sl_boundary = ComputeObstacleBoundary(box.GetAllCorners(), discretized_ref_points);

    // 道路宽度定死先
    // double left_width;
    //   if (Config_.FLAGS_enable_detour == false)
    // {
    //   left_width = Config_.FLAGS_default_reference_line_width / 2.0 ;
    // }
    // else
    // {
    // left_width = Config_.FLAGS_default_reference_line_width / 2.0  + Config_.FLAGS_default_reference_line_width  ;
    // left_width = Config_.FLAGS_default_reference_line_width / 2.0;

    // // }
    // double right_width = Config_.FLAGS_default_reference_line_width * 0.5;

    // 新增状态判断
    double left_width = 0.5 * Config_.FLAGS_default_reference_line_width;
    double right_width = 0.5 * Config_.FLAGS_default_reference_line_width;
    double s_min = path_range_.first;
    // 正常行驶
    if (Config_.FLAGS_enable_detour == false)
    {
      // left_width = 0.5 * Config_.FLAGS_default_reference_line_width;
      // right_width = 0.5 * Config_.FLAGS_default_reference_line_width;
      s_min = path_range_.first + Config_.obstacle_ignore_distance;
    }
    // 绕障中
    else
    {
      left_width = 1.5 * Config_.FLAGS_default_reference_line_width;
      right_width = 0.5 * Config_.FLAGS_default_reference_line_width;
      if (is_InNarrow(path_range_.first, path_range_.second))
      {
        narrow_road_.GetLaneWidth(path_range_.first, &left_width, &right_width);
      }
      s_min = path_range_.first;
    }

    if (Config_.FLAGS_default_reference_line_offset > 0.0)
    {
      right_width = right_width - 2 * Config_.FLAGS_default_reference_line_offset;
    }
    if (Config_.FLAGS_default_reference_line_offset < 0.0)
    {
      left_width = left_width + 2 * Config_.FLAGS_default_reference_line_offset;
    }
    // The obstacle is not shown on the region to be considered.
    if (sl_boundary.start_s_ > path_range_.second ||
        // sl_boundary.start_s_ < path_range_.first ||
        // sl_boundary.end_s_ > path_range_.second ||
        sl_boundary.end_s_ < s_min ||
        sl_boundary.start_l_ > left_width ||
        sl_boundary.end_l_ < -right_width)
    {
      if (path_time_obstacle_map_.find(obstacle->obstacle_id) != path_time_obstacle_map_.end()) // 找得到就跳出while
      {
        break;
      }
      relative_time += Config_.FLAGS_trajectory_time_resolution;
      continue;
    }

    // std::cout << "SL-Graph mapping static obstacle: " << obstacle->obstacle_id
    //           << ", start_s : " << sl_boundary.start_s_
    //           << ", end_s : " << sl_boundary.end_s_
    //           << ", start_l : " << sl_boundary.start_l_
    //           << ", end_l : " << sl_boundary.end_l_
    //           << ", relative_time:" << relative_time
    //           << "\n";

    // 找不到障碍物，也就是新出现的障碍物，则obstacle_id要给,且左边界值要给
    if (path_time_obstacle_map_.find(obstacle->obstacle_id) == path_time_obstacle_map_.end())
    {
      path_time_obstacle_map_[obstacle->obstacle_id].obstacle_id = obstacle->obstacle_id;
      path_time_obstacle_map_[obstacle->obstacle_id].set_bottom_left_point(SetPathTimePoint(obstacle->obstacle_id, sl_boundary.start_s_, relative_time));
      path_time_obstacle_map_[obstacle->obstacle_id].set_upper_left_point(SetPathTimePoint(obstacle->obstacle_id, sl_boundary.end_s_, relative_time));
    }

    // ST障碍物基本信息
    path_time_obstacle_map_[obstacle->obstacle_id].timestamp_ = obstacle->timestamp_;
    path_time_obstacle_map_[obstacle->obstacle_id].obstacle_velocity = obstacle->obstacle_velocity;
    path_time_obstacle_map_[obstacle->obstacle_id].obstacle_theta = obstacle->obstacle_theta;
    path_time_obstacle_map_[obstacle->obstacle_id].centerpoint = obstacle->centerpoint;
    path_time_obstacle_map_[obstacle->obstacle_id].obstacle_length = obstacle->obstacle_length;
    path_time_obstacle_map_[obstacle->obstacle_id].obstacle_width = obstacle->obstacle_width;
    path_time_obstacle_map_[obstacle->obstacle_id].obstacle_type = obstacle->obstacle_type;
    if (path_time_obstacle_map_[obstacle->obstacle_id].obstacle_velocity < 0.1)
      path_time_obstacle_map_[obstacle->obstacle_id].is_static_obstacle = true;
    else
      path_time_obstacle_map_[obstacle->obstacle_id].is_static_obstacle = false;

    path_time_obstacle_map_[obstacle->obstacle_id].time_start_s.emplace_back(relative_time, sl_boundary.start_s_);
    path_time_obstacle_map_[obstacle->obstacle_id].time_end_s.emplace_back(relative_time, sl_boundary.end_s_);

    // 障碍物边界类型，测试使用
    path_time_obstacle_map_[obstacle->obstacle_id].SetBoundaryType(ST_Boundary::BoundaryType::OVERTAKE);

    //
    path_time_obstacle_map_[obstacle->obstacle_id].set_bottom_right_point(SetPathTimePoint(obstacle->obstacle_id, sl_boundary.start_s_, relative_time));
    path_time_obstacle_map_[obstacle->obstacle_id].set_upper_right_point(SetPathTimePoint(obstacle->obstacle_id, sl_boundary.end_s_, relative_time));

    relative_time += Config_.FLAGS_trajectory_time_resolution;
  }

  // 存储上下边界变量
  std::vector<STPoint> upper_points;
  std::vector<STPoint> lower_points;
  upper_points.emplace_back(path_time_obstacle_map_[obstacle->obstacle_id].upper_left_point_.s(),
                            path_time_obstacle_map_[obstacle->obstacle_id].upper_left_point_.t());
  upper_points.emplace_back(path_time_obstacle_map_[obstacle->obstacle_id].upper_right_point_.s(),
                            path_time_obstacle_map_[obstacle->obstacle_id].upper_right_point_.t());
  lower_points.emplace_back(path_time_obstacle_map_[obstacle->obstacle_id].bottom_left_point_.s(),
                            path_time_obstacle_map_[obstacle->obstacle_id].bottom_left_point_.t());
  lower_points.emplace_back(path_time_obstacle_map_[obstacle->obstacle_id].bottom_right_point_.s(),
                            path_time_obstacle_map_[obstacle->obstacle_id].bottom_right_point_.t());
  path_time_obstacle_map_[obstacle->obstacle_id].SetUpper_points(upper_points);
  path_time_obstacle_map_[obstacle->obstacle_id].SetLower_points(lower_points);

  // std::cout << "id:" << obstacle->obstacle_id << ","
  //           << "min_s:" << path_time_obstacle_map_[obstacle->obstacle_id].bottom_left_point_.s() << ","
  //           << "max_s:" << path_time_obstacle_map_[obstacle->obstacle_id].upper_left_point_.s() << std::endl;

  // std::cout << "ST-Graph mapping static obstacle: " << obstacle->obstacle_id << "\n"
  //           << "start_t : " << path_time_obstacle_map_[obstacle->obstacle_id].bottom_left_point_.t() << "\n"
  //           << "-start_s : " << path_time_obstacle_map_[obstacle->obstacle_id].bottom_left_point_.s()
  //           << ",end_s : " << path_time_obstacle_map_[obstacle->obstacle_id].upper_left_point_.s() << "\n"
  //           << "end_t : " << path_time_obstacle_map_[obstacle->obstacle_id].bottom_right_point_.t() << "\n"
  //           << "-start_s : " << path_time_obstacle_map_[obstacle->obstacle_id].bottom_right_point_.s()
  //           << ",end_s : " << path_time_obstacle_map_[obstacle->obstacle_id].upper_right_point_.s() << "\n";
  // std::cout << "-----------------------------------------------"
  //           << "\n";
}

void PathTimeGraph::SetPredictedObstacle(const Obstacle *obstacle,
                                         const std::vector<ReferencePoint> &discretized_ref_points)
{
  double relative_time = time_range_.first; // 0s

  while (relative_time < time_range_.second) // 4s
  {
    // 循环遍历障碍物轨迹中的每一个点，每个点画一个ST图，最后把所有ST图组合起来，形成动态障碍物的ST图
    PlanningTrajectoryPoint point = obstacle->GetPointAtTime(relative_time);
    // std::cout << "*relative_time1:" << relative_time << "\n";
    // std::cout << "*relative_time2:" << point.relative_time << "\n";
    // std::cout << "--------------------------"
    //           << "\n";

    PPose car_center = Math::GeometricMethod::calCenterPoint(point.x, point.y,
                                                             point.theta, Config_.FLAGS_vehicle_length, Config_.back_edge_to_center);
    Box2d car_box({car_center.x, car_center.y}, point.theta, Config_.FLAGS_vehicle_length,
                  Config_.FLAGS_vehicle_width);

    // GetBoundingBox包括：障碍物预测轨迹点的位置，朝向，障碍物的长和宽
    // Box2d box = obstacle->GetBoundingBox(point);

    // SL_Boundary sl_boundary = ComputeObstacleBoundary(box.GetAllCorners(), discretized_ref_points);
    SL_Boundary sl_boundary = ComputeObstacleBoundary(car_box.get_corners(), discretized_ref_points);

    std::string obstacle_id = obstacle->obstacle_id; // 赋值id

    double left_width = 0.5 * Config_.FLAGS_default_reference_line_width;
    double right_width = 0.5 * Config_.FLAGS_default_reference_line_width;

    double s_min = path_range_.first;
    // 正常行驶
    if (Config_.FLAGS_enable_detour == false)
    {
      // left_width = 0.5 * Config_.FLAGS_default_reference_line_width;
      // right_width = 0.5 * Config_.FLAGS_default_reference_line_width;
      s_min = path_range_.first + Config_.obstacle_ignore_distance;
    }
    // 绕障中
    else
    {
      left_width = 1.5 * Config_.FLAGS_default_reference_line_width;
      right_width = 0.5 * Config_.FLAGS_default_reference_line_width;
      if (is_InNarrow(path_range_.first, path_range_.second))
      {
        narrow_road_.GetLaneWidth(path_range_.first, &left_width, &right_width);
      }
      s_min = path_range_.first;
    }

    if (Config_.FLAGS_default_reference_line_offset > 0.0)
    {
      right_width = right_width - 2 * Config_.FLAGS_default_reference_line_offset;
    }
    if (Config_.FLAGS_default_reference_line_offset < 0.0)
    {
      left_width = left_width + 2 * Config_.FLAGS_default_reference_line_offset;
    }

    if (Config_.FLAGS_plan_mode == false)
    {
      if (cur_max_l_ >= 0)
      {
        left_width = std::max(left_width, std::abs(cur_max_l_ + Config_.FLAGS_lateral_ignore_buffer));
      }
      if (cur_min_l_ <= 0)
      {
        if (!(obstacle->obstacle_id.find("mqtt") == std::string::npos))
        {
          right_width = std::max(right_width, std::abs(cur_min_l_ - 0.5));
        }
        else
        {
          right_width = std::max(right_width, std::abs(cur_min_l_ - 0.5));
        }
      }
    }
    else
    {
      if (cur_max_l_ >= 0)
      {
        left_width = std::max(left_width, std::abs(cur_max_l_ + Config_.FLAGS_lateral_ignore_buffer));
      }
      if (cur_min_l_ <= 0)
      {
        right_width = std::max(right_width, std::abs(cur_min_l_ - 0.5));
      }
    }

    // std::cout << " cur_max_l_: " << cur_max_l_ << ", cur_min_l_:" << cur_min_l_ << std::endl;
    // SL的ROI范围
    // 这里可以根据start_s_/end_s_来计算实际变化的道路宽度
    if (sl_boundary.start_s_ > path_range_.second ||
        // sl_boundary.start_s_ < path_range_.first ||
        // sl_boundary.end_s_ > path_range_.second ||
        sl_boundary.end_s_ < s_min ||
        sl_boundary.start_l_ > left_width ||
        sl_boundary.end_l_ < -right_width)
    {

      relative_time += Config_.FLAGS_trajectory_time_resolution;
      continue;
    }
    if ((sl_boundary.start_s_ * sl_boundary.end_s_ < 0) && (sl_boundary.start_l_ * sl_boundary.end_l_ < 0))
    {
      relative_time += Config_.FLAGS_trajectory_time_resolution;
      continue;
    }

    if (!(obstacle->obstacle_id.find("mqtt") == std::string::npos) &&
        std::abs(sl_boundary.end_s_ - sl_boundary.start_s_) > (obstacle->obstacle_length + obstacle->obstacle_width + 10))
    {
      relative_time += Config_.FLAGS_trajectory_time_resolution;
      continue;
    }
    // SL障碍物基本信息
    sl_boundary.obstacle_id = obstacle->obstacle_id;
    sl_boundary.timestamp_ = obstacle->timestamp_;
    sl_boundary.obstacle_velocity = obstacle->obstacle_velocity;
    sl_boundary.obstacle_theta = obstacle->obstacle_theta;
    sl_boundary.centerpoint = obstacle->centerpoint;
    sl_boundary.obstacle_length = obstacle->obstacle_length;
    sl_boundary.obstacle_width = obstacle->obstacle_width;
    sl_boundary.obstacle_type = obstacle->obstacle_type;

    // 障碍物类型
    sl_boundary.SetBoundaryType(SL_Boundary::BoundaryType::YIELD);
    if (sl_boundary.obstacle_velocity < 0.1)
      sl_boundary.is_static_obstacle = true;
    else
      sl_boundary.is_static_obstacle = true;

    // ST障碍物基本信息
    path_time_obstacle_map_[obstacle_id].obstacle_id = obstacle_id;
    path_time_obstacle_map_[obstacle_id].timestamp_ = obstacle->timestamp_;
    path_time_obstacle_map_[obstacle_id].obstacle_velocity = obstacle->obstacle_velocity;
    path_time_obstacle_map_[obstacle_id].obstacle_theta = obstacle->obstacle_theta;
    path_time_obstacle_map_[obstacle_id].centerpoint = obstacle->centerpoint;
    path_time_obstacle_map_[obstacle_id].obstacle_length = obstacle->obstacle_length;
    path_time_obstacle_map_[obstacle_id].obstacle_width = obstacle->obstacle_width;
    path_time_obstacle_map_[obstacle_id].obstacle_type = obstacle->obstacle_type;
    if (path_time_obstacle_map_[obstacle_id].obstacle_velocity < 0.1)
      path_time_obstacle_map_[obstacle_id].is_static_obstacle = true;
    else
      path_time_obstacle_map_[obstacle_id].is_static_obstacle = true;

    //
    path_time_obstacle_map_[obstacle_id].set_bottom_left_point(SetPathTimePoint(obstacle_id, sl_boundary.start_s_, 0.0));
    path_time_obstacle_map_[obstacle_id].set_bottom_right_point(SetPathTimePoint(obstacle_id, sl_boundary.start_s_, Config_.FLAGS_trajectory_time_length));
    path_time_obstacle_map_[obstacle_id].set_upper_left_point(SetPathTimePoint(obstacle_id, sl_boundary.end_s_, 0.0));
    path_time_obstacle_map_[obstacle_id].set_upper_right_point(SetPathTimePoint(obstacle_id, sl_boundary.end_s_, Config_.FLAGS_trajectory_time_length));

    // 存储上下边界变量
    std::vector<STPoint> upper_points;
    std::vector<STPoint> lower_points;
    upper_points.emplace_back(sl_boundary.end_s_, 0.0);
    upper_points.emplace_back(sl_boundary.end_s_, Config_.FLAGS_trajectory_time_length);
    lower_points.emplace_back(sl_boundary.start_s_, 0.0);
    lower_points.emplace_back(sl_boundary.start_s_, Config_.FLAGS_trajectory_time_length);
    path_time_obstacle_map_[obstacle_id].SetUpper_points(upper_points);
    path_time_obstacle_map_[obstacle_id].SetLower_points(lower_points);
    // 障碍物边界类型，测试使用
    path_time_obstacle_map_[obstacle_id].SetBoundaryType(ST_Boundary::BoundaryType::YIELD);

    // static_obs_sl_boundaries_.push_back(std::move(sl_boundary));
    static_obs_sl_boundaries_.emplace_back(sl_boundary);

    relative_time += Config_.FLAGS_trajectory_time_resolution;
  }
}

// 障碍物是否已经构建图
bool PathTimeGraph::IsObstacleInGraph(const std::string &obstacle_id)
{
  return path_time_obstacle_map_.find(obstacle_id) != path_time_obstacle_map_.end();
}

//-------------------------------------------判断是否需停车-------------------------------------//
double PathTimeGraph::Update_obs_stop_s(const double s_start, const double s_end)
{
  double stop_s_min = 100000.0;
  stop_gap_ = 0.0;  // 每周期复位: 无赢家时不得残留上一周期的 gap
  global_result.peception_obstacles_min_s = 7000.0;
  global_result.peception_obstacles_min_l = 7000.0;
  global_result.mqtt_obstacles_min_s = 7000.0;
  global_result.mqtt_obstacles_min_l = 7000.0;
  obs_type_ = -100;
  // 仅可视化：每周期清空“实际考虑范围”集合，由 UpdateLateralBoundsByObstacle_min_s 重新填充
  considered_obs_ids_.clear();
  nearest_viz_index_ = std::numeric_limits<std::size_t>::max();
  double delta_s = Config_.FLAGS_default_delta_s_lateral_optimization;
  GetLateralBounds_test(s_start, s_end, delta_s);
  // std::cout << "---------------------1----------------------" << std::endl;
  // 有静态障碍物的话，二次规划是低速避开静态障碍物
  if (static_obs_sl_boundaries_.size() > 0)
  {
    stop_s_min = 200000.0;
    for (const SL_Boundary &static_sl_boundary : static_obs_sl_boundaries_)
    {
      // 单次调用: 函数内部会把本次使用的 gap 写入 latest_stop_gap_
      const double candidate =
          UpdateLateralBoundsByObstacle_min_s(static_sl_boundary, s_start, s_end);
      if (candidate < stop_s_min)
      {
        stop_s_min = candidate;
        stop_gap_ = latest_stop_gap_;
        obs_id_ = static_sl_boundary.obstacle_id;
        obs_type_ = static_sl_boundary.obstacle_type;
        // 仅可视化：记录获胜（停车距离最近）切片在 obs_arr_ 中的下标
        nearest_viz_index_ = static_sl_boundary.viz_index;
      }
    }
  }
  // std::cout << "parking_distance:" <<  stop_s_min - s_start
  //         << "\n";
  stop_s_ = stop_s_min;
  return stop_s_min;
}

std::pair<bool, double> PathTimeGraph::is_ExceedBoundary(const double cur_x, const double cur_y,
                                                         const double cur_heading, const std::vector<ReferencePoint> &discretized_ref_points)
{
  // 存储当前车辆位置，航向

  ReferencePoint cur_matched_point = PathMatcher::MatchToPath(discretized_ref_points, cur_x, cur_y);

  cur_x_ = cur_matched_point.get_x();
  cur_y_ = cur_matched_point.get_y();
  cur_heading_ = cur_matched_point.heading();

  std::pair<bool, double> car_range;
  double cur_heading_tmp = (Config_.FLAGS_cur_gear == false) ? (cur_heading + M_PI) : cur_heading;
  PPose car_center = Math::GeometricMethod::calCenterPoint(cur_x, cur_y,
                                                           cur_heading_tmp, Config_.FLAGS_vehicle_length, Config_.back_edge_to_center);
  Box2d car_box({car_center.x, car_center.y}, cur_heading_tmp, Config_.FLAGS_vehicle_length,
                Config_.FLAGS_vehicle_width);
  std::vector<Vec2d> car_polygon_points = car_box.get_corners();
  // 首尾外延参考线：车头/车尾越过参考线终点时，角点投影会被钳到端点，
  // 使 l 变成“到端点的欧氏距离”（纵向分量混入），在终点附近虚大到 ±5.x。
  const std::vector<ReferencePoint> extended_ref_points =
      ExtendReferenceLineEnds(discretized_ref_points,
                              Config_.FLAGS_vehicle_length + Config_.path_output_resolution);
  SL_Boundary car_sl_boundary = ComputeObstacleBoundary(car_polygon_points, extended_ref_points);
  // 存储当前位置车辆轮廓的l值
  cur_min_l_ = car_sl_boundary.start_l_;
  cur_max_l_ = car_sl_boundary.end_l_;
  cur_max_s_ = car_sl_boundary.end_s_;
  std::cout << " cur_max_l_: " << cur_max_l_ << ", cur_min_l_:" << cur_min_l_ << std::endl;

  double max_dis = std::abs(car_sl_boundary.start_l_) > std::abs(car_sl_boundary.end_l_) ? car_sl_boundary.start_l_ : car_sl_boundary.end_l_;
  // 增加0.3m阈值
  double min_dis_to_boundary = (Config_.FLAGS_default_reference_line_width / 2.0 + Config_.path_output_resolution) - std::abs(max_dis);

  // 若绕障状态
  // if (Config_.FLAGS_enable_detour == true)
  if (true)
  {
    double car_min_l = car_sl_boundary.start_l_;
    double car_max_l = car_sl_boundary.end_l_;
    double right_dis = car_min_l + 0.5 * Config_.FLAGS_default_reference_line_width + Config_.path_output_resolution;
    double left_dis = 1.5 * Config_.FLAGS_default_reference_line_width + 0.9 - car_max_l;
    // 右边超出边界
    if (right_dis < 0)
    {
      min_dis_to_boundary = right_dis;
      // 右边
      max_dis = -1;
    }
    // 左边超过边界
    else if (left_dis < 0)
    {
      min_dis_to_boundary = left_dis;
      max_dis = 1;
    }
    else
    {
      // 未超过边界
      min_dis_to_boundary = 1;
    }
  }
  // 先判断是否超过边界。
  if (min_dis_to_boundary < 0)
  {
    car_range.first = true;
    global_result.ego_point_boundary_min_dis.first = true;
    // 左边超出边界
    if (max_dis > 0)
    {
      car_range.second = std::abs(min_dis_to_boundary);
      global_result.ego_point_boundary_min_dis.second = std::abs(min_dis_to_boundary);
      std::cout << "左侧超出： " << std::abs(min_dis_to_boundary) << std::endl;
    }
    // 右边超过边界
    else
    {
      car_range.second = min_dis_to_boundary;
      global_result.ego_point_boundary_min_dis.second = min_dis_to_boundary;
      std::cout << "右侧超出： " << min_dis_to_boundary << std::endl;
    }
  }
  // 未超过边界。赋值为0
  else
  {
    car_range.first = false;
    global_result.ego_point_boundary_min_dis.first = false;
    car_range.second = 0.0;
    global_result.ego_point_boundary_min_dis.second = 0.0;
  }
  return car_range;
}

double PathTimeGraph::UpdateLateralBoundsByObstacle_min_s(const SL_Boundary &sl_boundary, const double s_start, const double s_end)
{
  double s_min;
  double end_s = sl_boundary.end_s_;
  double end_l = sl_boundary.end_l_;
  double start_s = sl_boundary.start_s_;
  double start_l = sl_boundary.start_l_;

  double s_end_tmp = std::max(s_end, cur_max_s_ + 2.0);

  if (start_s > s_end_tmp || end_s < s_start)
  {
    s_min = 300000.0;
    // std::cout << "UpdateLateralBoundsByObstacle_min_s:" << s_min << std::endl;

    return s_min;
  }

  // 障碍物在参考线中心上，需要调整宽度才有解     原始右左边界判断是否有可行空间,是否在(如果从左边绕：车宽+1米-0.5*道路宽度  ）左边绕的道路宽度根据会车更新
  // 右边绕：保留挡墙距离，车宽+2米-0.5*道路宽度
  //   if (Config_.FLAGS_enable_detour == false)
  //   {
  //   if (end_l > -(Config_.FLAGS_vehicle_width + 1.0 - 0.5*Config_.FLAGS_default_reference_line_width) && start_l < (Config_.FLAGS_vehicle_width + 2.0 - 0.5*Config_.FLAGS_default_reference_line_width))
  //   {
  //     double stop_s;
  //     stop_s = std::max(s_start , start_s -  18.0) ;
  // //  0.5*sl_boundary.obstacle_length
  //     // for (size_t i = start_index; i < end_index; ++i)
  //     // {
  //     //   bounds->operator[](i).first = -Config_.FLAGS_detour_epsilon;
  //     //   bounds->operator[](i).second = Config_.FLAGS_detour_epsilon;
  //     // }
  //     // s_min = start_s;
  //     return    stop_s;
  //   }
  //   else
  //   {
  //      s_min = 100000.0;
  //     return    s_min;
  //   }
  //   }
  //   else
  //   {

  // 计算障碍物s范围内的规划道路边界的l值范围。
  int start_index = static_cast<int>(start_s - s_start);
  int end_index = static_cast<int>(end_s - s_start);
  // start_index = start_index - 2;
  // end_index = end_index + 5;
  if (start_index < 0)
    start_index = 0;
  if (end_index > bounds_.size() - 2)
    end_index = bounds_.size() - 2;
  if (start_index > end_index)
    end_index = start_index;
  // std::cout<<"start_index: " << start_index << "end_index: " << end_index <<std::endl;
  double min_l = findMinInRangeByFirst(bounds_, start_index, end_index);
  double max_l = findMaxInRangeByFirst(bounds_, start_index, end_index);
  //min_l = min_l - Config_.FLAGS_vehicle_width / 2.0;
  //max_l = max_l + Config_.FLAGS_vehicle_width / 2.0;
  // std::cout << "min_l: " << min_l << ", max_l: " << max_l << std::endl;

  double mid_l = (min_l + max_l) / 2.0;
  // std::cout << "Config_.FLAGS_enable_detour :" << Config_.FLAGS_enable_detour << std::endl;
  if ((end_l > min_l && start_l < max_l) || Config_.FLAGS_enable_detour == false)
  // if ((end_l > min_l && start_l < max_l))
  {
    std::cout << "center" << start_l << "," << end_l << "," << start_s << ", " << end_s
              << "\n";
    double stop_s;
    // 若不在当前空间的正中心，停车距离为15m，否则30m
    // if ((end_l < mid_l && end_l < (mid_l - Config_.FLAGS_vehicle_width / 2.0) ||
    //      end_l > mid_l && start_l > (mid_l + Config_.FLAGS_vehicle_width / 2.0)))
    // {
    //   stop_s = std::max(stop_floor_s, start_s - 19);
    // }
    // else
    // {
    //   stop_s = std::max(stop_floor_s, start_s - 37);
    // }

    // double center_max_l = std::max(Config_.FLAGS_vehicle_width/2.0, std::abs(init_d_[0] + Config_.FLAGS_vehicle_width/2.0));
    // double center_min_l = std::max(Config_.FLAGS_vehicle_width/2.0, std::abs(init_d_[0] - Config_.FLAGS_vehicle_width/2.0));

    // double center_max_l = std::abs(init_d_[0] + Config_.FLAGS_vehicle_width / 2.0) + 0.2;
    // double center_min_l = std::abs(init_d_[0] - Config_.FLAGS_vehicle_width / 2.0) + 0.2;

    double center_max_l = cur_max_l_ + 0.2;
    double center_min_l = cur_min_l_ - 0.2;
    double edge_dis;
    edge_dis = (Config_.FLAGS_cur_gear == false) ? (Config_.back_edge_to_center) : Config_.front_edge_to_center;

    // 停点距离 config 化（对应新版 FLAGS_*_stop_gap 体系）：
    // 分档结构与 old 保持一致，仅把硬编码数值换成 config 参数。
    // 注意：新版没有“侧边停距”单独参数，此处按 old 的 12/30 比例(=0.4) 由正前方停距推导。
    // 启发式“可能动态”：type∉{0(未知),8(石头),9(挡墙)} 或 id 含 "d"/"mqtt"
    const bool maybe_dynamic =
        ((sl_boundary.obstacle_type != 0 &&
          sl_boundary.obstacle_type != 8 &&
          sl_boundary.obstacle_type != 9)) ||
        !(sl_boundary.obstacle_id.find("d") == std::string::npos) ||
        !(sl_boundary.obstacle_id.find("mqtt") == std::string::npos);

    // 跟车相对速度动态余量：本车快于动态障碍时，按速度差把停点外推
    // （前车减速时自动拉大跟车距离，避免贴停点触发 102）；
    // 障碍近乎静止（≤0.2 m/s）时不加——静止障碍停距维持原 gap 语义。
    const double rel_speed =
        std::max(0.0, init_v_ - sl_boundary.obstacle_velocity);
    // const double rel_margin =
    //     (sl_boundary.obstacle_velocity > 0.2)
    //         ? Config_.follow_rel_speed_margin_time * rel_speed
    //         : 0.0;
    const double rel_margin = 0.0;

    // 停点下界：允许落后车最多 5m（跟车越停点场景保留真实负值，
    // 供贴停点放宽判定使用；与 LatticePlan 的 s_min-5.0 钳位一致）。
    const double stop_floor_s = s_start - 10.0;

    // 终点外障碍停距策略：障碍起点越过参考线终点+车体轮廓距离（轮廓距离按档位
    // 取 front/back_edge_to_center）时，停距改用终点外专用 gap，按“可能动态/静态”
    // 分档，允许车辆贴近终点停车（如倒车排土线场景），不再套用 10/30m 大停距。
    const double line_end_s = discretized_ref_points_.back().accumulated_s_;
    if (start_s > line_end_s + edge_dis)
    {
      const double end_outside_gap = maybe_dynamic
                                         ? Config_.FLAGS_end_outside_dynamic_stop_gap
                                         : Config_.FLAGS_end_outside_static_stop_gap;
      stop_s = std::max(stop_floor_s, start_s - (end_outside_gap + edge_dis));
      // std::cout << "goal outside obstacle stop: start_s=" << start_s
      //           << " line_end=" << line_end_s
      //           << " edge_dis=" << edge_dis
      //           << " gap=" << end_outside_gap
      //           << " stop_s=" << stop_s << std::endl;
    }
    else if (Config_.FLAGS_plan_mode == false)
    {
      if (end_l > center_min_l && start_l < center_max_l)
      {
        stop_s = std::max(stop_floor_s, start_s - (Config_.FLAGS_driving_perception_static_stop_gap + edge_dis));
        // std::cout << "-------30+" << std::endl;
      }
      else if (end_l < center_min_l) // 右边
      {
        stop_s = std::max(stop_floor_s, start_s - (0.4 * Config_.FLAGS_driving_perception_static_stop_gap + edge_dis));
        // std::cout << "-------12+" << std::endl;
      }
      else if (start_l > center_max_l) // 左边
      {
        stop_s = std::max(stop_floor_s, start_s - (0.4 * Config_.FLAGS_driving_perception_static_stop_gap + edge_dis));
        // std::cout << "-------12+" << std::endl;
      }
      if (maybe_dynamic)
      {
        stop_s = std::max(stop_floor_s, start_s - (Config_.FLAGS_driving_perception_dynamic_stop_gap + edge_dis));
        // std::cout << "dynamic obstalce-------30+" << std::endl;
      }
    }
    else if (Config_.FLAGS_plan_mode == true && ((sl_boundary.obstacle_id.find("mqtt") == std::string::npos)))
    {
      // std::cout << "---obstacle_type: " << sl_boundary.obstacle_type << std::endl;
      if (maybe_dynamic)
      {
        if (end_l > center_min_l && start_l < center_max_l)
        {
          stop_s = std::max(stop_floor_s, start_s - (Config_.FLAGS_parking_perception_dynamic_stop_gap + edge_dis + rel_margin));
        }
        else if (end_l < center_min_l) // 右边
        {
          stop_s = std::max(stop_floor_s, start_s - (Config_.FLAGS_parking_perception_dynamic_stop_gap + edge_dis + rel_margin));
        }
        else if (start_l > center_max_l) // 左边
        {
          stop_s = std::max(stop_floor_s, start_s - (Config_.FLAGS_parking_perception_dynamic_stop_gap + edge_dis + rel_margin));
        }
      }
      else
      {
        if (end_l > center_min_l && start_l < center_max_l)
        {
          stop_s = std::max(stop_floor_s, start_s - (Config_.FLAGS_parking_perception_static_stop_gap + edge_dis + rel_margin));
        }
        else if (end_l < center_min_l) // 右边
        {
          stop_s = std::max(stop_floor_s, start_s - (Config_.FLAGS_parking_perception_static_stop_gap + edge_dis + rel_margin));
        }
        else if (start_l > center_max_l) // 左边
        {
          stop_s = std::max(stop_floor_s, start_s - (Config_.FLAGS_parking_perception_static_stop_gap + edge_dis + rel_margin));
        }
      }
    }
    else if (Config_.FLAGS_plan_mode == true && (!(sl_boundary.obstacle_id.find("mqtt") == std::string::npos)))
    {
      // old: 泊车 mqtt 统一 1.5×车长；新版按静/可能动态分两个参数
      // （矿卡 truck yaml 为 30.0，robust 物流小车为 10.0），
      // 此处按新版语义分档取值，如想保持 old 的完全统一可只用 static 参数。
      const double parking_mqtt_gap = maybe_dynamic
                                          ? Config_.FLAGS_parking_mqtt_dynamic_stop_gap
                                          : Config_.FLAGS_parking_mqtt_static_stop_gap;
      if (end_l > center_min_l && start_l < center_max_l)
      {
        stop_s = std::max(stop_floor_s, start_s - (parking_mqtt_gap + edge_dis + rel_margin));
      }
      else if (end_l < center_min_l) // 右边
      {
        stop_s = std::max(stop_floor_s, start_s - (parking_mqtt_gap + edge_dis + rel_margin));
      }
      else if (start_l > center_max_l) // 左边
      {
        stop_s = std::max(stop_floor_s, start_s - (parking_mqtt_gap + edge_dis + rel_margin));
      }
    }

    if (sl_boundary.obstacle_id.find("mqtt") == std::string::npos)
    {
      global_result.peception_obstacles_min_s = std::min(global_result.peception_obstacles_min_s, (start_s - s_start - edge_dis));
      if (std::abs(global_result.peception_obstacles_min_s - (start_s - s_start - edge_dis)) <= 0.001)
      {
        global_result.peception_obstacles_min_l = start_l;
        global_result.peception_obstacles_max_l = end_l;
        global_result.peception_obstacles_max_s = end_s - s_start - edge_dis;
      }
      // double min_l = std::min(std::abs(end_l), std::abs(start_l));
      // global_result.peception_obstacles_min_l = std::min(global_result.peception_obstacles_min_l, min_l);
    }
    else
    {
      // if (start_s > s_start + Config_.front_edge_to_center)
      // {
      //   global_result.mqtt_obstacles_min_s = std::min(global_result.mqtt_obstacles_min_s, (start_s - s_start - Config_.front_edge_to_center));
      // }
      // else
      // {
      //   global_result.mqtt_obstacles_min_s = std::min(global_result.mqtt_obstacles_min_s, (end_s - s_start - Config_.front_edge_to_center));
      // }
      // double min_l = std::min(std::abs(end_l), std::abs(start_l));
      // global_result.mqtt_obstacles_min_l = std::min(global_result.mqtt_obstacles_min_l, min_l);
      global_result.mqtt_obstacles_min_s = std::min(global_result.mqtt_obstacles_min_s, (start_s - s_start - edge_dis));
      if (std::abs(global_result.mqtt_obstacles_min_s - (start_s - s_start - edge_dis)) <= 0.001)
      {
        global_result.mqtt_obstacles_min_l = start_l;
        global_result.mqtt_obstacles_max_l = end_l;
        global_result.mqtt_obstacles_max_s = end_s - s_start - edge_dis;
      }
    }

    // {
    //   obs_sl obs;
    //   obs.l =std::min (std::abs(end_l) , std::abs(start_l));
    //   obs.s = std::abs(start_s - s_start - Config_.front_edge_to_center);
    //   global_result.mqtt_obstacles_sl.push_back(obs);

    // }

    //  0.5*sl_boundary.obstacle_length
    // for (size_t i = start_index; i < end_index; ++i)
    // {
    //   bounds->operator[](i).first = -Config_.FLAGS_detour_epsilon;
    //   bounds->operator[](i).second = Config_.FLAGS_detour_epsilon;
    // }
    // s_min = start_s;
    // std::cout << "UpdateLateralBoundsByObstacle_min_s:" << stop_s << std::endl;

    // 反推本障碍实际使用的安全停距 gap（含 0.4 侧边折算/终点外/mqtt 分档）；
    // 停点被 s_start 钳位（障碍已在脚下）时 gap 无意义，置 0 防沿用旧值。
    if (stop_s > s_start)
    {
        latest_stop_gap_ = start_s - stop_s - edge_dis;
    }
    else
    {
        latest_stop_gap_ = 0.0;
    }

    // 仅可视化：该障碍物本周期实际参与了停距计算（最近的由 Update_obs_stop_s 选出，
    // 这里只收集“考虑范围”，不改变任何停点/最近障碍判定）。
    if (!sl_boundary.obstacle_id.empty())
    {
      considered_obs_ids_.insert(sl_boundary.obstacle_id);
    }

    return stop_s;
  }
  else
  {
    s_min = 400000.0;
    // std::cout << "UpdateLateralBoundsByObstacle_min_s:" << s_min << std::endl;

    return s_min;
  }
  // }

  // //右边有障碍物
  // if (end_l < Config_.FLAGS_detour_epsilon)
  // {
  //   std::cout << "right" << end_l
  //             << "\n";
  //   for (size_t i = start_index; i < std::min(end_index + 1, bounds->size()); ++i)
  //   {
  //     bounds->operator[](i).first = std::max(bounds->operator[](i).first, end_l + Config_.FLAGS_nudge_buffer);
  //   }
  //   return;
  // }
  // 左边有障碍物
  // if (start_l > -Config_.FLAGS_detour_epsilon)
  // {
  //   std::cout << "left" << start_l
  //             << "\n";
  //   for (size_t i = start_index; i < std::min(end_index + 1, bounds->size()); ++i)
  //   {
  //     bounds->operator[](i).second = std::min(bounds->operator[](i).second, start_l - Config_.FLAGS_nudge_buffer);
  //   }
  //   return;
  // }
}

//-------------------------------------------根据s，求取l， 二次规划低速避开静态障碍物-------------------------------------//
std::vector<std::pair<double, double>> PathTimeGraph::GetLateralBounds(const double s_start,
                                                                       const double s_end, const double s_resolution)
{
  std::vector<std::pair<double, double>> bounds;
  std::vector<double> discretized_path;
  double s_range = s_end - s_start;
  double s_curr = s_start;
  size_t num_bound = static_cast<size_t>(s_range / s_resolution);
  double ego_width = Config_.FLAGS_vehicle_width;

  // Initialize bounds by reference line width
  for (size_t i = 0; i < num_bound; ++i)
  {
    double left_width;
    //   if (Config_.FLAGS_enable_detour == false)
    // {
    //   left_width = Config_.FLAGS_default_reference_line_width / 2.0 ;
    // }
    // else
    // {
    //  left_width = Config_.FLAGS_default_reference_line_width / 2.0  + Config_.FLAGS_default_reference_line_width  ;
    left_width = Config_.FLAGS_default_reference_line_width / 2.0;

    // }

    double right_width = Config_.FLAGS_default_reference_line_width / 2.0;

    if (Config_.FLAGS_default_reference_line_offset > 0.0)
    {
      right_width = right_width - 2 * Config_.FLAGS_default_reference_line_offset;
    }
    if (Config_.FLAGS_default_reference_line_offset < 0.0)
    {
      left_width = left_width + 2 * Config_.FLAGS_default_reference_line_offset;
    }
    // std::cout << "left_width:" << left_width <<  "Config_.FLAGS_default_reference_line_offset"<< Config_.FLAGS_default_reference_line_offset << std::endl;
    // 有些地方，车比较宽，有些地方比较窄，后面再完善
    // ptr_reference_line_info_->reference_line().GetLaneWidth(s_curr, &left_width, &right_width);

    double ego_d_lower = init_d_[0] - ego_width / 2.0;
    double ego_d_upper = init_d_[0] + ego_width / 2.0;

    bounds.emplace_back(std::min(-right_width, ego_d_lower - Config_.FLAGS_bound_buffer),
                        std::max(left_width, ego_d_upper + Config_.FLAGS_bound_buffer));

    // bounds.emplace_back(-right_width,
    //                 left_width);
    discretized_path.push_back(s_curr);
    s_curr += s_resolution;
  }
  // std::cout << "dddddddd" << std::endl;

  // 有静态障碍物的话，二次规划是低速避开静态障碍物
  if (static_obs_sl_boundaries_.size() > 0 && Config_.FLAGS_enable_detour == true)
  {
    //  std::cout << "ddddddd" << std::endl;
    for (const SL_Boundary &static_sl_boundary : static_obs_sl_boundaries_)
    {

      UpdateLateralBoundsByObstacle(static_sl_boundary, discretized_path, s_start, s_end, &bounds);
    }
  }

  // if (enable_detour == false)
  // {
  //   Config_.FLAGS_enable_detour = false;
  // }

  for (size_t i = 0; i < bounds.size(); ++i)
  {
    bounds[i].first += ego_width / 2.0;
    bounds[i].second -= ego_width / 2.0;
    // 如果存在[0,0]车得停下来，因为开不过去了，这个还没写
    if (bounds[i].first >= bounds[i].second)
    {
      bounds[i].first = 0.0;
      bounds[i].second = 0.0;
    }
  }

  // for (size_t i = 0; i < bounds.size(); ++i)
  // {
  //   std::cout << "[" << bounds[i].first << "," << bounds[i].second << "]" << std::endl;
  // }
  // std::cout << "////////////////////" << bounds.size() << "///////////////////" << std::endl;

  return bounds;
}

void PathTimeGraph::GetLateralBounds_test(const double s_start,
                                          const double s_end, const double s_resolution)
{
  // std::vector<std::pair<double, double>> bounds;
  bounds_.clear();
  std::vector<double> discretized_path;
  double s_range = s_end - s_start;
  double s_curr = s_start;
  size_t num_bound = static_cast<size_t>(s_range / s_resolution);
  double ego_width = Config_.FLAGS_vehicle_width;

  for (size_t i = 0; i < num_bound; ++i)
  {
    double left_width = Config_.FLAGS_default_reference_line_width / 2.0;
    double right_width = Config_.FLAGS_default_reference_line_width / 2.0;

    // 如果绕障状态，行驶范围为两个车道
    if (Config_.FLAGS_enable_detour)
    {
      // 两个车道宽度
      left_width = 1.5 * Config_.FLAGS_default_reference_line_width;

      right_width = Config_.FLAGS_default_reference_line_width / 2.0;
    }
    // 如果正常行驶,保持在车道内
    else
    {
      left_width = Config_.FLAGS_default_reference_line_width / 2.0;

      right_width = Config_.FLAGS_default_reference_line_width / 2.0;

      // 考虑会车情况的边界偏移
      if (Config_.FLAGS_default_reference_line_offset > 0.0)
      {
        right_width = right_width - 2 * Config_.FLAGS_default_reference_line_offset;
      }
      if (Config_.FLAGS_default_reference_line_offset < 0.0)
      {
        left_width = left_width + 2 * Config_.FLAGS_default_reference_line_offset;
      }
    }
    // 查询是否为窄路段，为窄路段则调整边界
    // ReferenceLine rf;
    narrow_road_.GetLaneWidth(s_curr, &left_width, &right_width);
    // std::cout<<"left_width: " << left_width << ", right_width: " << right_width<< std::endl;

    double ego_d_lower = init_d_[0] - ego_width / 2.0;
    double ego_d_upper = init_d_[0] + ego_width / 2.0;

    bounds_.emplace_back(std::min(-right_width, ego_d_lower - Config_.FLAGS_bound_buffer),
                         std::max(left_width, ego_d_upper + Config_.FLAGS_bound_buffer));

    discretized_path.push_back(s_curr);
    s_curr += s_resolution;
  }

  // 有障碍物且需要绕障（适用停车绕障的模式，不适用自动绕的模式）
  // 如果需要绕障碍且能够绕障碍（暂时没有标志，先flase不启用）
  if (Config_.FLAGS_enable_detour)
  {
    // 有障碍物
    if (avoid_obs_sl_boundaries_.size() > 0)
    {
      for (const SL_Boundary &avoid_sl_boundary : avoid_obs_sl_boundaries_)
      {
        // std::cout<<"------------++++++++++++"<<std::endl;
        UpdateLateralBoundsByObstacle_test(avoid_sl_boundary, discretized_path, s_start, s_end, &bounds_);
      }
    }
    last_s_start_ = s_start;
    last_s_end_ = s_end;
    last_bounds_ = bounds_;
  }

  for (size_t i = 0; i < bounds_.size(); ++i)
  {
    bounds_[i].first += ego_width / 2.0;
    bounds_[i].second -= ego_width / 2.0;
    // 如果存在[0,0]车得停下来，因为开不过去了，这个还没写
    if (bounds_[i].first >= bounds_[i].second)
    {
      bounds_[i].first = 0.0;
      bounds_[i].second = 0.0;
    }
  }

  // for (size_t i = 0; i < bounds.size(); ++i)
  // {
  //   std::cout << "[" << bounds[i].first << "," << bounds[i].second << "]" << std::endl;
  // }
  // std::cout << "////////////////////" << bounds_.size() << "///////////////////" << std::endl;

  // return bounds;
}

void PathTimeGraph::UpdateLateralBoundsByObstacle_test(const SL_Boundary &sl_boundary, const std::vector<double> &discretized_path,
                                                       const double s_start, const double s_end,
                                                       std::vector<std::pair<double, double>> *const bounds)
{
  double end_s = sl_boundary.end_s_;
  double end_l = sl_boundary.end_l_;
  double start_s = sl_boundary.start_s_;
  double start_l = sl_boundary.start_l_;
  double resolution = Config_.FLAGS_default_delta_s_lateral_optimization;

  if (start_s > s_end || end_s < s_start)
  {
    return;
  }

  auto start_iter = std::lower_bound(discretized_path.begin(), discretized_path.end(), start_s); //
  auto end_iter = std::upper_bound(discretized_path.begin(), discretized_path.end(), end_s);     // 返回第一个大于n的地址
  if (start_iter - discretized_path.begin() >= 3)
  {
    start_iter -= 3;
  }
  else
  {
    start_iter = discretized_path.begin();
  }
  // 统一钳到 end()：原 end_iter += 3 在 end_iter 接近 end() 时会越过 end()（UB），
  // 且端点外推后 end_s 可超出规划窗，该分支更容易命中。
  end_iter = discretized_path.end();
  size_t start_index = start_iter - discretized_path.begin();
  size_t end_index = end_iter - discretized_path.begin();

  // 根据上一次的边界，更新当前的整个边界
  for (int i = 0; i < bounds->size(); i++)
  {
    double left_l = bounds->operator[](i).second;
    double right_l = bounds->operator[](i).first;
    double cur_s = i * resolution + s_start;
    // 计算当前的s在上一次边界中的下标
    int last_index = static_cast<int>(cur_s - last_s_start_) / resolution;
    // 若在上一个边界内部，则进行对比更新
    if (last_index >= 0 && last_index < last_bounds_.size())
    {
      bounds->operator[](i).first = std::max(right_l, last_bounds_[last_index].first);
      bounds->operator[](i).second = std::min(left_l, last_bounds_[last_index].second);
    }
  }

  // 如果可以右侧(优先本车道内),意味着右侧从右边界开始，至少有7m的空间，因此需要根据障碍物的起始l更新左边界。
  if (right_avoid_)
  {
    for (size_t i = start_index; i < std::min(end_index + 1, bounds->size()); ++i)
    {
      bounds->operator[](i).second = std::min(bounds->operator[](i).second, start_l - Config_.FLAGS_nudge_buffer);
      // bounds->operator[](i).first = bounds->operator[](i).first + 0.2;
      // std::cout << "left_bounds_: " << bounds->operator[](i).second << std::endl;
      // std::cout << "right_bounds_: " << bounds->operator[](i).first << std::endl;
    }
    // std::cout<<"右侧绕"<<std::endl;
    return;
  }
  // 左侧绕，意味着左侧从道路左边界（两个车道宽）开始，至少有7m的空间，因此需要根据障碍物的终止L更新右边界。
  else if (left_avoid_)
  {
    double max_l = -100;
    for (size_t i = start_index; i < std::min(end_index + 1, bounds->size()); ++i)
    {
      bounds->operator[](i).first = std::max(bounds->operator[](i).first, end_l + Config_.FLAGS_nudge_buffer);
      // std::cout<<"left_bounds_: " << bounds->operator[](i).second << std::endl;
      // std::cout << "right_bounds_: " << bounds->operator[](i).first << std::endl;
      // bounds->operator[](i).second = bounds->operator[](i).second - 0.2;
      // std::cout<<"左侧绕"<<"first: "<< bounds->operator[](i).first << "min: " << end_l + Config_.FLAGS_nudge_buffer <<std::endl;
      max_l = std::max(max_l, bounds->operator[](i).first);
    }
    std::cout << "right_bounds_: " << max_l << std::endl;

    return;
  }

  return;
}

void PathTimeGraph::UpdateLateralBoundsByObstacle(const SL_Boundary &sl_boundary, const std::vector<double> &discretized_path,
                                                  const double s_start, const double s_end,
                                                  std::vector<std::pair<double, double>> *const bounds)
{
  double end_s = sl_boundary.end_s_;
  double end_l = sl_boundary.end_l_;
  double start_s = sl_boundary.start_s_;
  double start_l = sl_boundary.start_l_;

  // std::cout << "id:" << sl_boundary.obstacle_id << std::endl;
  // std::cout << "end_l:" << end_l << std::endl;
  // std::cout << "start_l:" << start_l << std::endl;
  // std::cout << "end_s:" << end_s << std::endl;
  // std::cout << "start_s:" << start_s << std::endl;
  // std::cout << "///////////////////////////////" << std::endl;
  // std::cout << "s:" << s_start << "," << s_end <<std::endl;

  if (start_s > s_end || end_s < s_start)
  {
    return;
  }

  auto start_iter = std::lower_bound(discretized_path.begin(), discretized_path.end(), start_s); //
  /*
    Apollo是写start_s
    auto end_iter = std::upper_bound(discretized_path.begin(), discretized_path.end(), start_s);
  */
  auto end_iter = std::upper_bound(discretized_path.begin(), discretized_path.end(), end_s); // 返回第一个大于n的地址
  size_t start_index = start_iter - discretized_path.begin();
  size_t end_index = end_iter - discretized_path.begin();

  // std::cout << "(" << start_index << "," << end_index << ")" << std::endl;

  // if (end_l < -0.5*Config_.FLAGS_default_reference_line_width  || start_l > 0.5* Config_.FLAGS_default_reference_line_width )
  // {
  //   enable_detour = false;
  // }
  // else
  // {
  // enable_detour = true;
  // }

  // 障碍物在参考线中心上，需要调整宽度才有解     原始右左边界判断是否有可行空间,是否在(如果从左边绕：车宽+1米-0.5*道路宽度  ）左边绕的道路宽度根据会车更新
  // 右边绕：保留挡墙距离，车宽+2米-0.5*道路宽度

  //   if (Config_.FLAGS_enable_detour == false)
  // {
  //     //if (end_l > -Config_.FLAGS_detour_epsilon && start_l < Config_.FLAGS_detour_epsilon)

  //   if (end_l > -(Config_.FLAGS_vehicle_width + 1.0 - 0.5*Config_.FLAGS_default_reference_line_width) && start_l < (Config_.FLAGS_vehicle_width + 2.0 - 0.5*Config_.FLAGS_default_reference_line_width))
  //   {
  //     std::cout << "center" << start_l  << ","<< end_l << "," << start_s << ", " << end_s
  //               << "\n";
  //     for (size_t i = start_index; i < end_index; ++i)
  //     {
  //       bounds->operator[](i).first = -Config_.FLAGS_detour_epsilon;
  //       bounds->operator[](i).second = Config_.FLAGS_detour_epsilon;
  //     }
  //     return;
  //   }
  //   //右边有障碍物
  //   if (end_l < Config_.FLAGS_detour_epsilon)
  //   {
  //     std::cout << "right:, start_l:" << start_l  << ", endl: "<< end_l << ", start_s: " << start_s << ", end_s: " << end_s
  //               << "\n";
  //     std::cout << "cur_s: " << s_start << std::endl;
  //     for (size_t i = start_index; i < std::min(end_index + 1, bounds->size()); ++i)
  //     {
  //       bounds->operator[](i).first = std::max(bounds->operator[](i).first, end_l + Config_.FLAGS_nudge_buffer);
  //     }
  //     return;
  //   }
  //   //左边有障碍物
  //   if (start_l > -Config_.FLAGS_detour_epsilon)
  //   {
  //     std::cout << "left" << start_l
  //               << "\n";
  //     for (size_t i = start_index; i < std::min(end_index + 1, bounds->size()); ++i)
  //     {
  //       bounds->operator[](i).second = std::min(bounds->operator[](i).second, start_l - Config_.FLAGS_nudge_buffer);
  //     }
  //     return;
  //   }
  // }
  // else
  // {
  if (end_l > -Config_.FLAGS_detour_epsilon && start_l < Config_.FLAGS_detour_epsilon)

  // if (end_l > -(Config_.FLAGS_vehicle_width + 1.0 - 0.5*Config_.FLAGS_default_reference_line_width) && start_l < (Config_.FLAGS_vehicle_width + 2.0 - 0.5*Config_.FLAGS_default_reference_line_width))
  {
    // std::cout << "center" << start_l  << ","<< end_l << "," << start_s << ", " << end_s
    //           << "\n";
    // std::cout << "center" << start_l  << ","<< end_l << "," << start_s << ", " << end_s
    //  << "\n";
    for (size_t i = start_index; i < end_index; ++i)
    {
      bounds->operator[](i).first = -Config_.FLAGS_detour_epsilon;
      bounds->operator[](i).second = Config_.FLAGS_detour_epsilon;
    }
    return;
  }
  // 右边有障碍物
  if (end_l < Config_.FLAGS_detour_epsilon)
  {
    // std::cout << "right" << end_l
    //           << "\n";
    std::cout << "right:, start_l:" << start_l << ", endl: " << end_l << ", start_s: " << start_s << ", end_s: " << end_s
              << "\n";
    for (size_t i = start_index; i < std::min(end_index + 1, bounds->size()); ++i)
    {
      bounds->operator[](i).first = std::max(bounds->operator[](i).first, end_l + Config_.FLAGS_nudge_buffer);
    }
    return;
  }
  // 左边有障碍物
  if (start_l > -Config_.FLAGS_detour_epsilon)
  {
    // std::cout << "left" << start_l
    //           << "\n";
    std::cout << "left" << start_l
              << "\n";
    for (size_t i = start_index; i < std::min(end_index + 1, bounds->size()); ++i)
    {
      bounds->operator[](i).second = std::min(bounds->operator[](i).second, start_l - Config_.FLAGS_nudge_buffer);
    }
    return;
  }
  // }
}

STPoint PathTimeGraph::SetPathTimePoint(const std::string &obstacle_id,
                                        const double s, const double t) const
{
  STPoint path_time_point(s, t);
  return path_time_point;
}

std::vector<STPoint> PathTimeGraph::GetObstacleSurroundingPoints(
    const std::string &obstacle_id, const double s_dist,
    const double t_min_density) const
{
  std::vector<STPoint> pt_pairs;

  if (t_min_density <= 0.0)
    return pt_pairs;
  // 找不到障碍物就返回
  if (path_time_obstacle_map_.find(obstacle_id) == path_time_obstacle_map_.end())
  {
    return pt_pairs;
  }
  // 通过ID拿到障碍物相关信息
  const auto &pt_obstacle = path_time_obstacle_map_.at(obstacle_id);

  double s0 = 0.0;
  double s1 = 0.0;

  double t0 = 0.0;
  double t1 = 0.0;

  // s_dist > 0.0的时候表示的是超车
  if (s_dist > 0.0)
  {
    s0 = pt_obstacle.upper_left_point_.s();
    s1 = pt_obstacle.upper_right_point_.s();

    t0 = pt_obstacle.upper_left_point_.t();
    t1 = pt_obstacle.upper_right_point_.t();
  }
  else // else的时候代表的是跟车的情况，跟车的话是考虑ST图的下面
  {
    // 获取ST图的左下角和右下角的s
    s0 = pt_obstacle.bottom_left_point_.s();
    s1 = pt_obstacle.bottom_right_point_.s();
    // 获取ST图的左下角和右下角的t
    t0 = pt_obstacle.bottom_left_point_.t();
    t1 = pt_obstacle.bottom_right_point_.t();
  }

  // std::cout << "s0:" << s0 << ","
  //           << "t0:" << t0 << "\n";
  // std::cout << "s1:" << s1 << ","
  //           << "t1:" << t1 << "\n";
  // 时间差
  double time_gap = t1 - t0;
  // if (time_gap <= -Config_.FLAGS_numerical_epsilon)
  if (time_gap <= -0.0000001)
    return pt_pairs;

  time_gap = std::fabs(time_gap); // 8s

  size_t num_sections = static_cast<size_t>(time_gap / t_min_density + 1); // 8
  // 设定时间间隔
  double t_interval = time_gap / static_cast<double>(num_sections); // 1s

  for (size_t i = 0; i <= num_sections; ++i)
  {
    double t = t_interval * static_cast<double>(i) + t0; // 静态障碍物是8s

    double s = common::math::lerp(s0, t0, s1, t1, t) + s_dist;

    STPoint ptt;
    ptt.set_t(t);
    ptt.set_s(s);
    pt_pairs.push_back(std::move(ptt));
  }

  return pt_pairs;
}

double PathTimeGraph::findMinInRangeByFirst(const std::vector<std::pair<double, double>> &bounds_,
                                            int start, int end) const
{
  if (bounds_.empty())
  {
    throw std::invalid_argument("Bounds vector is empty.");
  }
  if (start > end || end >= bounds_.size())
  {
    return -Config_.FLAGS_default_reference_line_width / 2.0;
    // throw std::out_of_range("Invalid range for finding minimum.");
  }

  auto min_it = std::max_element(
      bounds_.begin() + start,
      bounds_.begin() + end + 1, // 注意范围是 [start, end]，所以需要 +1
      [](const std::pair<double, double> &a, const std::pair<double, double> &b)
      {
        return a.first < b.first; // 比较 first 值,min_l
      });
  // // 使用 lower_bound 找到第一个 >= start_first 的位置
  // auto start_it = bounds_.begin();
  // if (start_first > bounds_.front().first)
  // {
  //   start_it = std::lower_bound(bounds_.begin(), bounds_.end(), start_first,
  //                               [](const std::pair<double, double> &p, double value)
  //                               {
  //                                 return p.first < value;
  //                               });
  // }

  // // 使用 upper_bound 找到最后一个 <= end_first 的位置
  // auto end_it = bounds_.end();
  // if (end_first < bounds_.back().first)
  // {
  //   end_it = std::upper_bound(bounds_.begin(), bounds_.end(), end_first,
  //                             [](double value, const std::pair<double, double> &p)
  //                             {
  //                               return value < p.first;
  //                             });
  // }

  // // 检查是否有效范围
  // if (start_it == bounds_.end() || end_it == bounds_.begin() || start_it > end_it)
  // {
  //   throw std::out_of_range("No valid range found for the given first values.");
  // }

  // // 找到范围内的最小值
  // auto min_it = std::min_element(start_it, end_it,
  //                                [](const std::pair<double, double> &a, const std::pair<double, double> &b)
  //                                {
  //                                  return a.second < b.second;
  //                                });

  return min_it->first;
}

// 找到 [start_first, end_first] 范围内 bounds_.second 的最大值
double PathTimeGraph::findMaxInRangeByFirst(const std::vector<std::pair<double, double>> &bounds_,
                                            int start, int end) const
{
  if (bounds_.empty())
  {
    throw std::invalid_argument("Bounds vector is empty.");
  }

  if (start > end || end >= bounds_.size())
  {
    return Config_.FLAGS_default_reference_line_width / 2.0;
    // throw std::out_of_range("Invalid range for finding maximum.");
  }

  auto max_it = std::min_element(
      bounds_.begin() + start,
      bounds_.begin() + end + 1, // 注意范围是 [start, end]，所以需要 +1
      [](const std::pair<double, double> &a, const std::pair<double, double> &b)
      {
        return a.second < b.second; // 比较 second 值,max_l
      });

  // // 使用 lower_bound 找到第一个 >= start_first 的位置
  // auto start_it = bounds_.begin();
  // if (start_first > bounds_.front().first)
  // {
  //   start_it = std::lower_bound(bounds_.begin(), bounds_.end(), start_first,
  //                               [](const std::pair<double, double> &p, double value)
  //                               {
  //                                 return p.first < value;
  //                               });
  // }
  // // 使用 upper_bound 找到最后一个 <= end_first 的位置
  // auto end_it = bounds_.end();
  // if (end_first < bounds_.back().first)
  // {
  //   end_it = std::upper_bound(bounds_.begin(), bounds_.end(), end_first,
  //                             [](double value, const std::pair<double, double> &p)
  //                             {
  //                               return value < p.first;
  //                             });
  // }
  // // 检查是否有效范围
  // if (start_it == bounds_.end() || end_it == bounds_.begin() || start_it > end_it)
  // {
  //   throw std::out_of_range("No valid range found for the given first values.");
  // }

  // // 找到范围内的最大值
  // auto max_it = std::max_element(start_it, end_it,
  //                                [](const std::pair<double, double> &a, const std::pair<double, double> &b)
  //                                {
  //                                  return a.second < b.second;
  //                                });

  return max_it->second;
}

void PathTimeGraph::GetRoadWidth()
{
  left_width_ = 0.5 * Config_.FLAGS_default_reference_line_width;
  right_width_ = 0.5 * Config_.FLAGS_default_reference_line_width;

  double s_min = path_range_.first;
  // 正常行驶
  // if (Config_.FLAGS_enable_detour == false)
  // {
  //   // left_width = 0.5 * Config_.FLAGS_default_reference_line_width;
  //   // right_width = 0.5 * Config_.FLAGS_default_reference_line_width;
  //   s_min = path_range_.first + Config_.obstacle_ignore_distance;
  // }
  // // 绕障中
  // else
  // {
  //   left_width = 1.5 * Config_.FLAGS_default_reference_line_width;
  //   right_width = 0.5 * Config_.FLAGS_default_reference_line_width;
  //   if (is_InNarrow(path_range_.first, path_range_.second))
  //   {
  //     narrow_road_.GetLaneWidth(path_range_.first, &left_width, &right_width);
  //   }
  //   s_min = path_range_.first;
  // }

  if (Config_.FLAGS_default_reference_line_offset > 0.0)
  {
    right_width_ = right_width_ - 2 * Config_.FLAGS_default_reference_line_offset;
  }
  if (Config_.FLAGS_default_reference_line_offset < 0.0)
  {
    left_width_ = left_width_ + 2 * Config_.FLAGS_default_reference_line_offset;
  }

  // if(cur_max_l_ >= 0){
  //   left_width = std::max(left_width, std::abs(cur_max_l_+ Config_.FLAGS_lateral_ignore_buffer));
  // }
  // if(cur_min_l_ <= 0)
  // {
  //   right_width = std::max(right_width, std::abs(cur_min_l_ - 0.7));
  // }
  
  // if (Config_.FLAGS_plan_mode == false)
  // {
  //   if (cur_max_l_ >= 0)
  //   {
  //     left_width_ = std::max(left_width_, std::abs(cur_max_l_ + Config_.FLAGS_lateral_ignore_buffer));
  //   }
  //   if (cur_min_l_ <= 0)
  //   {
  //     if (false)
  //     {
  //       right_width_ = std::max(right_width_, std::abs(cur_min_l_ - 0.5));
  //     }
  //     else
  //     {
  //       right_width_ = std::max(right_width_, std::abs(cur_min_l_ - 0.5));
  //     }
  //   }
  // }
  // else
  // {
  //   if (cur_max_l_ >= 0)
  //   {
  //     left_width_ = std::max(left_width_, std::abs(cur_max_l_ + Config_.FLAGS_lateral_ignore_buffer));
  //   }
  //   if (cur_min_l_ <= 0)
  //   {
  //     right_width_ = std::max(right_width_, std::abs(cur_min_l_ - 0.5));
  //   }
  // }
}

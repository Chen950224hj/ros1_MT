/******************************************************************************
 * Copyright 2019 The Apollo Authors. All Rights Reserved.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 * http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *****************************************************************************/

/**
 * @file
  Modification: Only some functions are referenced
**/

#pragma once
#include "Obstacle.h"
#include "path_struct.h"
#include "path_matcher.h"
#include "planner_result.h"
#include "math.h"
#include "reference_line.h"
#include "line_segment2d.h"
#include "vec2d.h"
#include <cstddef>
#include <limits>
#include <unordered_set>
// #include "vehicle_plan/DetourObs.h"
// #include "vehicle_plan/stop_obs.h"

class PathTimeGraph
{
public:
  PathTimeGraph();
  PathTimeGraph(const std::vector<const Obstacle *> &obstacles, const std::vector<ReferencePoint> &discretized_ref_points, const double s_start, const double s_end,
                const double t_start, const double t_end, const std::array<double, 3> &init_d);
  PathTimeGraph(const std::vector<const Obstacle *> &obstacles, const std::vector<ReferencePoint> &discretized_ref_points, const double s_start, const double s_end);
  ~PathTimeGraph() = default;
  void init(const std::vector<const Obstacle *> &obstacles,
            const std::vector<ReferencePoint> &discretized_ref_points,
            const double s_start, const double s_end,
            const double t_start,
            const double t_end,
            const std::array<double, 3> &init_d,
            const ReferenceLine &narrow_road,
            const double init_v);
  std::vector<std::vector<std::pair<double, double>>> GetPathBlockingIntervals(const double t_start, const double t_end,
                                                                               const double t_resolution);
  SL_Boundary ComputeObstacleBoundary(
      const std::vector<Vec2d> &vertices,
      const std::vector<ReferencePoint> &discretized_ref_points);

  std::vector<SL_Boundary> SplitAndComputeBoundaries(
      const std::string &id,
      const std::vector<Vec2d> &vertices,
      const std::vector<ReferencePoint> &discretized_ref_points);

  void SetupObstacles(const std::vector<const Obstacle *> &obstacles,
                      const std::vector<ReferencePoint> &discretized_ref_points);

  void SetStaticObstacle(const Obstacle *obstacle, SL_Boundary &sl_boundary);

  // 排土线动态过滤框（每周期由 LaneFollowPlanner 按“倒车+最后一条参考线”条件更新；
  // 空 = 过滤关闭）。完全落在框内的静态障碍不参与障碍停车判定。
  void set_sand_area(const std::vector<Vec2d> &area)
  {
    sand_area_ = area;
  }

  void SetMeetingObstacle(const SL_Boundary &sl_boundary, const std::vector<ReferencePoint> &discretized_ref_points);

  void CanAvoidObstacle(const Obstacle *obstacle, SL_Boundary &sl_boundary);

  void SetDynamicObstacle(const Obstacle *obstacle,
                          const std::vector<ReferencePoint> &discretized_ref_points);

  void SetPredictedObstacle(const Obstacle *obstacle,
                            const std::vector<ReferencePoint> &discretized_ref_points);
  double Update_obs_stop_s(const double s_start, const double s_end);

  void SetFollowObstacle(const SL_Boundary &sl_boundary);

  // 重载函数
  double get_obs_stop_s() const
  {
    return stop_s_;
  }

  // 当前挡路障碍实际使用的安全停距 gap（跟车状态窗口用）
  double get_stop_gap() const
  {
    return stop_gap_;
  }

  bool get_can_return_lane() const
  {
    return can_return_lane_;
  }

  std::pair<bool, double> is_ExceedBoundary(const double cur_x, const double cur_y,
                                            const double cur_heading, const std::vector<ReferencePoint> &discretized_ref_points);

  double UpdateLateralBoundsByObstacle_min_s(const SL_Boundary &sl_boundary, const double s_start, const double s_end);

  // 终点外容忍带上界：线尾 + 车体轮廓距离（前进 front_edge / 倒车 back_edge）
  // + 碰撞距，与自车轮廓投影 cur_max_s_ 取大。Split/SetStatic 的 s 过滤统一用它，
  // 带内障碍放行进入停距计算（终点外 gap 分支），带外丢弃。
  double GoalBandUpperS() const;

  std::vector<std::pair<double, double>> GetPathBlockingIntervals(const double t);

  std::vector<std::pair<double, double>> GetLateralBounds(const double s_start,
                                                          const double s_end, const double s_resolution);

  void GetLateralBounds_test(const double s_start,
                             const double s_end, const double s_resolution);

  void UpdateLateralBoundsByObstacle(const SL_Boundary &sl_boundary, const std::vector<double> &discretized_path,
                                     const double s_start, const double s_end,
                                     std::vector<std::pair<double, double>> *const bounds);

  void UpdateLateralBoundsByObstacle_test(const SL_Boundary &sl_boundary, const std::vector<double> &discretized_path,
                                          const double s_start, const double s_end,
                                          std::vector<std::pair<double, double>> *const bounds);

  STPoint SetPathTimePoint(const std::string &obstacle_id,
                           const double s, const double t) const;

  bool IsObstacleInGraph(const std::string &obstacle_id);

  bool is_InNarrow(const double start_s, const double end_s);

  const std::vector<ST_Boundary> &GetPathTimeObstacles() const;

  std::vector<STPoint> GetObstacleSurroundingPoints(
      const std::string &obstacle_id, const double s_dist,
      const double t_min_density) const;

  bool canRecoverDrive(const double cur_x, const double cur_y,
                       const double cur_heading, const std::vector<ReferencePoint> &discretized_ref_points);

  void checkObstacle(const SL_Boundary &sl_boundary);

  void GetRoadWidth();

  std::vector<ST_Boundary> get_path_time_obstacles()
  {
    return path_time_obstacles_;
  }
  std::vector<SL_Boundary> get_static_obs_sl_boundaries()
  {
    return static_obs_sl_boundaries_;
  }

  bool is_meeting() const
  {
    return is_meeting_;
  }

  bool left_avoid() const
  {
    return left_avoid_;
  }

  bool right_avoid() const
  {
    return right_avoid_;
  }

  std::string get_obs_id() const
  {
    return obs_id_;
  }

  int get_obs_type() const
  {
    return obs_type_;
  }

  // 仅用于可视化：本周期停距计算实际考虑到的障碍物 id（不参与任何规划判定）
  const std::unordered_set<std::string> &get_considered_obs_ids() const
  {
    return considered_obs_ids_;
  }

  // 仅用于可视化：本周期停距计算获胜（停车距离最近）切片在 obs_arr_ 中的下标
  std::size_t get_nearest_viz_index() const
  {
    return nearest_viz_index_;
  }

  std::vector<std::pair<double, double>> getBounds() const
  {
    return bounds_;
  }

  bool is_follow() const
  {
    return is_follow_;
  }

  double findMaxInRangeByFirst(const std::vector<std::pair<double, double>> &bounds_,
                               int start, int end) const;

  double findMinInRangeByFirst(const std::vector<std::pair<double, double>> &bounds_,
                               int start, int end) const;

  void set_region_id(const int region_id)
  {
    cur_region_id_ = region_id;
  }

  std::vector<std::vector<Vec2d>> get_detour_obs() const
  {
    return detour_obs_;
  }

  void set_pose_data(const double cur_x, const double cur_y, const double end_x, const double end_y)
  {
    cur_x_ = cur_x;
    cur_y_ = cur_y;
    cur_ref_end_x_ = end_x;
    cur_ref_end_y_ = end_y;
  }

  // bool get_avoid_dec() const
  // {
  //   return left_avoid_ && right_avoid_;
  // }

private:
  std::pair<double, double> path_range_;
  std::array<double, 3> init_d_;
  std::pair<double, double> time_range_;
  std::unordered_map<std::string, ST_Boundary> path_time_obstacle_map_;
  std::vector<ST_Boundary> path_time_obstacles_;
  std::vector<SL_Boundary> static_obs_sl_boundaries_;
  std::vector<SL_Boundary> avoid_obs_sl_boundaries_;
  // std::vector<SL_Boundary> meeting_obs_sl_boundaries_;
  std::vector<std::vector<Box2d>> dynamic_obstacle_boxes_;
  std::vector<ReferencePoint> discretized_ref_points_;
  bool is_meeting_;
  bool is_follow_;
  bool enable_detour;
  bool left_avoid_;
  bool right_avoid_;
  bool can_return_lane_;
  ReferenceLine narrow_road_;
  double init_v_;
  std::vector<std::pair<double, double>> bounds_;
  double cur_min_l_;
  double cur_max_l_;
  double cur_max_s_;
  std::string obs_id_;
  int obs_type_;
  // 仅用于可视化：本周期 Update_obs_stop_s 中实际参与停距计算的障碍物 id
  std::unordered_set<std::string> considered_obs_ids_;
  // 仅用于可视化：停距最小（获胜）切片在 obs_arr_ 中的下标
  std::size_t nearest_viz_index_ = std::numeric_limits<std::size_t>::max();
  double stop_s_;
  double stop_gap_;         // 当前挡路障碍实际使用的安全停距 gap (m)
  double latest_stop_gap_;  // UpdateLateralBoundsByObstacle_min_s 每次调用的结果
  double cur_x_;
  double cur_y_;
  double cur_heading_;
  double left_width_;
  double right_width_;
  // 记录绕障过程中上一次的规划纵向范围以及边界：
  std::vector<std::pair<double, double>> last_bounds_;
  double last_s_start_;
  double last_s_end_;

  std::vector<Vec2d> current_area_; // 当前的区域
  std::vector<Vec2d> sand_area_;    // 沙堆区域
  std::vector<Vec2d> load_area_;    // 装载区域
  std::vector<Vec2d> unload_area_;  // 卸载区域
  std::vector<Vec2d> parking_area_; // 停车场区域
  int cur_region_id_;               // 当前的区域id
  // std::string cur_path_type_;
  double cur_ref_end_x_;
  double cur_ref_end_y_;
  bool is_filter_ = false;

  std::vector<std::vector<Vec2d>> detour_obs_;
};

extern PlannerResult global_result;

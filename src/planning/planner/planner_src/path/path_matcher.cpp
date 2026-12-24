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

#include "path_matcher.h"
#include "math_utils.h"

bool PathMatcher::isEnd_ = false;
double PathMatcher::end_s_ = 0.0;

// 找匹配点ReferencePoint,这个加了插值InterpolateUsingLinearApproximation，也不是常函数
ReferencePoint PathMatcher::MatchToPath(const double s, const std::vector<ReferencePoint> &reference_points)
{
  // 空参考线保护：退化重建/越线尾场景可能传入空线，避免 front()/back() 越界崩溃
  if (reference_points.empty())
  {
    return ReferencePoint();
  }
  auto comp = [](const ReferencePoint &point, const double &s)
  { return point.accumulated_s_ < s; };
  auto it_lower = std::lower_bound(reference_points.begin(), reference_points.end(), s, comp);
  if (it_lower == reference_points.begin())
  {
    return reference_points.front();
  }
  else if (it_lower == reference_points.end())
  {
    return reference_points.back();
  }
  return InterpolateUsingLinearApproximation(*(it_lower - 1), *it_lower, s);
}

ReferencePoint PathMatcher::MatchToPath(const std::vector<ReferencePoint> &reference_points,
                                        const double x, const double y, const bool is_consider_heading, const double theta)
{
  // CHECK_GT(reference_line.size(), 0);
  // 空参考线保护：局部窗口切片为空时返回默认点，避免 front() 越界崩溃（线上 SIGSEGV）
  if (reference_points.empty())
  {
    return ReferencePoint();
  }

  auto func_distance_square = [](const ReferencePoint &point, const double x,
                                 const double y)
  {
    double dx = point.x_ - x;
    double dy = point.y_ - y;
    return dx * dx + dy * dy;
  };

  double distance_min = func_distance_square(reference_points.front(), x, y);
  std::size_t index_min = 0;
  // int count = 0;
  for (std::size_t i = 1; i < reference_points.size(); ++i)
  {
    double distance_temp = func_distance_square(reference_points[i], x, y);

    if(is_consider_heading){
      double ref_theta = common::math::normalizeRadianPI(reference_points[i].heading());
      double cur_theta = common::math::normalizeRadianPI(theta);
      double delta_theta = std::abs(common::math::normalizeRadianPI(cur_theta - ref_theta));
      if (distance_temp < distance_min && delta_theta < 60/57.3)
      {
          distance_min = distance_temp;
          index_min = i;
          // count = 0;
      }
    }else{
      if (distance_temp < distance_min)
      {
        distance_min = distance_temp;
        index_min = i;
        // count = 0;
      }
    }
    // else
    // {
    //   count++;
    // }
    // // 加速搜索
    // if (count > 50)
    //   break;
  }

  std::size_t index_start = (index_min == 0) ? index_min : index_min - 1;
  std::size_t index_end =
      (index_min + 1 == reference_points.size()) ? index_min : index_min + 1;

  isEnd_ = false;

  if (index_start == index_end)
  {
    return reference_points[index_start];
  }
  if (index_end - index_start == 1)
  {
    isEnd_ = true;
    end_s_ = reference_points[index_end].accumulated_s_;
  }
  // std::cout<<"index_start: " << index_start << "index_end: " << index_end<<std::endl;
  // std::cout<<"reference_points[index_start]: " << reference_points[index_start].x_ << "reference_points[index_end]: " << reference_points[index_end].x_<<std::endl;
  // std::cout<<"x: " << x << "y: " << y<<std::endl;


  return FindProjectionPoint(reference_points[index_start],
    reference_points[index_end], x, y);
}

ReferencePoint PathMatcher::MatchToPath_Fast(const std::vector<ReferencePoint> &reference_points,
                                             const double x, const double y,const double theta,  int &cur_index)
{
  // 规划起点在全局参考线上的快速匹配。
  // 输入 cur_index：搜索起点（LaneFollow 每周期常置 0）；输出：匹配下标（供切局部参考窗）。
  // 逻辑：从 cur_index 向后扫，找「距离更近 且 航向差 < 60°」的最近点 index_min，
  //       再在 [index_min-1, index_min+1] 上投影；最后 cur_index = index_start。
  // 航向约束用于减少弯道/回头段误配到远处相似几何。

  // 空参考线保护：避免 front() 越界崩溃（线上 SIGSEGV）
  if (reference_points.empty())
  {
    cur_index = 0;
    return ReferencePoint();
  }

  auto func_distance_square = [](const ReferencePoint &point, const double x,
                                 const double y)
  {
    double dx = point.x_ - x;
    double dy = point.y_ - y;
    return dx * dx + dy * dy;
  };

  double distance_min = func_distance_square(reference_points.front(), x, y);
  std::size_t index_min = 0;
  int count = 0;
  for (std::size_t i = cur_index; i < reference_points.size(); ++i)
  {

    double distance_temp = func_distance_square(reference_points[i], x, y);
    double ref_theta = common::math::normalizeRadianPI(reference_points[i].heading());
    double cur_theta = common::math::normalizeRadianPI(theta);
    double delta_theta = std::abs(common::math::normalizeRadianPI(cur_theta - ref_theta));

    if (distance_temp < distance_min && delta_theta < 60/57.3)
    {
      distance_min = distance_temp;
      index_min = i;
      count = 0;
    }
    else
    {
      count++;
    }
    // 往后计算10个点，若没有比当前值更小的点，则退出循环，（加速搜索）
    // if (count > 2000 && cur_index > 100 && distance_temp < 6.0)
    //   break;
  }

  std::size_t index_start = (index_min == 0) ? index_min : index_min - 1;
  std::size_t index_end =
      (index_min + 1 == reference_points.size()) ? index_min : index_min + 1;

  isEnd_ = false;
  cur_index = index_start; // 回写：一般为最近点前一点，作为 line_cur_index
  if (index_start == index_end)
  {
    return reference_points[index_start];
  }
  if (index_end - index_start == 1)
  {
    isEnd_ = true;
    end_s_ = reference_points[index_end].accumulated_s_;
  }
  return FindProjectionPoint(reference_points[index_start],
    reference_points[index_end], x, y);
}

PathPoint PathMatcher::MatchToPath(const std::vector<PathPoint> &reference_line,
                                   const double s)
{
  auto comp = [](const PathPoint &point, const double s)
  {
    return point.s < s;
  };

  auto it_lower =
      std::lower_bound(reference_line.begin(), reference_line.end(), s, comp);
  if (it_lower == reference_line.begin())
  {
    return reference_line.front();
  }
  else if (it_lower == reference_line.end())
  {
    return reference_line.back();
  }

  // interpolate between it_lower - 1 and it_lower
  // return interpolate(*(it_lower - 1), *it_lower, s);
  return InterpolateUsingLinearApproximation(*(it_lower - 1), *it_lower, s);
}

std::pair<double, double> PathMatcher::GetPathFrenetCoordinate(
    const std::vector<ReferencePoint> &reference_points, const double x,
    const double y)
{
  if (reference_points.empty())
  {
    return {0.0, 0.0};
  }

  auto matched_path_point = MatchToPath(reference_points, x, y);

  const ReferencePoint &front = reference_points.front();
  const ReferencePoint &back = reference_points.back();

  // 投影被钳到首/末点时（FindProjectionPoint 的 delta_s 钳位使匹配点 == 端点），
  // 沿该端点切线外推：s = 端点 s + 切线投影（前为负/后为正），l = 切线垂直距离（左正右负）。
  // 否则到端点的"弦长"会把纵向分量混进 l。
  auto extended_from_endpoint = [](const ReferencePoint &endpoint, const double x, const double y)
  {
    const double ct = std::cos(endpoint.heading());
    const double st = std::sin(endpoint.heading());
    const double dx = x - endpoint.x_;
    const double dy = y - endpoint.y_;
    const double along = ct * dx + st * dy; // 切线方向分量（终点之后为正）
    const double perp = ct * dy - st * dx;  // 垂直分量，左正右负
    return std::make_pair(endpoint.accumulated_s_ + along, perp);
  };

  const double dxf = matched_path_point.x_ - front.x_;
  const double dyf = matched_path_point.y_ - front.y_;
  const double dxb = matched_path_point.x_ - back.x_;
  const double dyb = matched_path_point.y_ - back.y_;

  if (dxf * dxf + dyf * dyf < 1e-9)
  {
    // 起点之前（投影钳到首点）：s 减切线投影，l 为首点切线的左右垂直距离
    return extended_from_endpoint(front, x, y);
  }
  if (dxb * dxb + dyb * dyb < 1e-9)
  {
    // 终点之后（投影钳到末点）：s 加切线投影，l 为末点切线的左右垂直距离
    return extended_from_endpoint(back, x, y);
  }

  // 线内顶点：匹配点残差垂直于切线，l = 垂距（左正右负）
  double rtheta = matched_path_point.heading_;
  double rx = matched_path_point.x_;
  double ry = matched_path_point.y_;
  double delta_x = x - rx;
  double delta_y = y - ry;
  double side = std::cos(rtheta) * delta_y - std::sin(rtheta) * delta_x;
  double l = std::hypot(delta_x, delta_y);
  return std::make_pair(matched_path_point.accumulated_s_, std::copysign(l, side));
}

std::pair<double, double> PathMatcher::GetPathFrenetCoordinateExtended(
    const std::vector<ReferencePoint> &reference_points, const double x,
    const double y)
{
  // 统一语义：GetPathFrenetCoordinate 已内置端点外推，Extended 保留为显式别名
  // （ComputeObstacleBoundary 等调用点用它强调"允许超出参考线首尾"的语义）。
  return GetPathFrenetCoordinate(reference_points, x, y);
}

ReferencePoint PathMatcher::FindProjectionPoint(const ReferencePoint &p0,
                                                const ReferencePoint &p1, const double x,
                                                const double y)
{
  double v0x = x - p0.x_;
  double v0y = y - p0.y_;

  double v1x = p1.x_ - p0.x_;
  double v1y = p1.y_ - p0.y_;

  double v1_norm = std::sqrt(v1x * v1x + v1y * v1y);
  double dot = v0x * v1x + v0y * v1y;

  double delta_s = 0.0;
  if (v1_norm > 1e-6)
  {
    delta_s = std::max(0.0, std::min(dot / v1_norm, v1_norm));
  }
  // double delta_s = dot / v1_norm;

  return InterpolateUsingLinearApproximation(p0, p1, p0.accumulated_s_ + delta_s);
}

ReferencePoint PathMatcher::InterpolateUsingLinearApproximation(const ReferencePoint &p0, const ReferencePoint &p1,
                                                                const double s)
{
  double s0 = p0.s();
  double s1 = p1.s();

  ReferencePoint path_point;
  double weight = (s - s0) / (s1 - s0);
  double x = (1 - weight) * p0.get_x() + weight * p1.get_x();
  double y = (1 - weight) * p0.get_y() + weight * p1.get_y();
  double theta = common::math::slerp(p0.heading(), p0.s(), p1.heading(), p1.s(), s);
  double kappa = (1 - weight) * p0.kappa() + weight * p1.kappa();
  double dkappa = (1 - weight) * p0.dkappa() + weight * p1.dkappa();
  path_point.set_x(x);
  path_point.set_y(y);
  path_point.set_heading(theta);
  path_point.set_kappa(kappa);
  path_point.set_dkappa(dkappa);
  path_point.set_s(s);
  return path_point;
}

PathPoint PathMatcher::InterpolateUsingLinearApproximation(const PathPoint &p0,
                                                           const PathPoint &p1,
                                                           const double s)
{
  double s0 = p0.s;
  double s1 = p1.s;

  PathPoint path_point;
  double weight = (s - s0) / (s1 - s0);
  double x = (1 - weight) * p0.x + weight * p1.x;
  double y = (1 - weight) * p0.y + weight * p1.y;
  double theta = common::math::slerp(p0.theta, p0.s, p1.theta, p1.s, s);
  double kappa = (1 - weight) * p0.kappa + weight * p1.kappa;
  double dkappa = (1 - weight) * p0.dkappa + weight * p1.dkappa;
  path_point.set_x(x);
  path_point.set_y(y);
  path_point.set_theta(theta);
  path_point.set_kappa(kappa);
  path_point.set_dkappa(dkappa);
  path_point.set_s(s);
  return path_point;
}

// 计算参考路径点的 headings accumulated_s kappas dkappas
bool PathMatcher::ComputePathProfile(const std::vector<std::pair<double, double>> &xy_points,
                                     std::vector<double> *headings, std::vector<double> *accumulated_s,
                                     std::vector<double> *kappas, std::vector<double> *dkappas)
{
  // CHECK_NOTNULL(headings);
  // CHECK_NOTNULL(kappas);
  // CHECK_NOTNULL(dkappas);
  headings->clear();
  kappas->clear();
  dkappas->clear();

  if (xy_points.size() < 2)
  {
    return false;
  }
  std::vector<double> dxs;
  std::vector<double> dys;
  std::vector<double> y_over_s_first_derivatives;
  std::vector<double> x_over_s_first_derivatives;
  std::vector<double> y_over_s_second_derivatives;
  std::vector<double> x_over_s_second_derivatives;

  // Get finite difference approximated dx and dy for heading and kappa calculation
  std::size_t points_size = xy_points.size();
  for (std::size_t i = 0; i < points_size; ++i)
  {
    double x_delta = 0.0;
    double y_delta = 0.0;
    if (i == 0)
    {
      x_delta = (xy_points[i + 1].first - xy_points[i].first);
      y_delta = (xy_points[i + 1].second - xy_points[i].second);
    }
    else if (i == points_size - 1)
    {
      x_delta = (xy_points[i].first - xy_points[i - 1].first);
      y_delta = (xy_points[i].second - xy_points[i - 1].second);
    }
    else
    {
      x_delta = 0.5 * (xy_points[i + 1].first - xy_points[i - 1].first);
      y_delta = 0.5 * (xy_points[i + 1].second - xy_points[i - 1].second);
    }
    dxs.push_back(x_delta);
    dys.push_back(y_delta);
  }

  // Heading calculation
  for (std::size_t i = 0; i < points_size; ++i)
  {
    headings->push_back(std::atan2(dys[i], dxs[i]));
  }

  // Get linear interpolated s for dkappa calculation
  double distance = 0.0;
  accumulated_s->push_back(distance);
  double fx = xy_points[0].first;
  double fy = xy_points[0].second;
  double nx = 0.0;
  double ny = 0.0;
  for (std::size_t i = 1; i < points_size; ++i)
  {
    nx = xy_points[i].first;
    ny = xy_points[i].second;
    double end_segment_s = std::sqrt((fx - nx) * (fx - nx) + (fy - ny) * (fy - ny));
    accumulated_s->push_back(end_segment_s + distance);
    distance += end_segment_s;
    fx = nx;
    fy = ny;
  }

  // Get finite difference approximated first derivative of y and x respective
  // to s for kappa calculation
  for (std::size_t i = 0; i < points_size; ++i)
  {
    double xds = 0.0;
    double yds = 0.0;
    if (i == 0)
    {
      xds = (xy_points[i + 1].first - xy_points[i].first) / (accumulated_s->at(i + 1) - accumulated_s->at(i));
      yds = (xy_points[i + 1].second - xy_points[i].second) / (accumulated_s->at(i + 1) - accumulated_s->at(i));
    }
    else if (i == points_size - 1)
    {
      xds = (xy_points[i].first - xy_points[i - 1].first) / (accumulated_s->at(i) - accumulated_s->at(i - 1));
      yds = (xy_points[i].second - xy_points[i - 1].second) / (accumulated_s->at(i) - accumulated_s->at(i - 1));
    }
    else
    {
      xds = (xy_points[i + 1].first - xy_points[i - 1].first) / (accumulated_s->at(i + 1) - accumulated_s->at(i - 1));
      yds = (xy_points[i + 1].second - xy_points[i - 1].second) / (accumulated_s->at(i + 1) - accumulated_s->at(i - 1));
    }
    x_over_s_first_derivatives.push_back(xds);
    y_over_s_first_derivatives.push_back(yds);
  }

  // Get finite difference approximated second derivative of y and x respective
  // to s for kappa calculation
  for (std::size_t i = 0; i < points_size; ++i)
  {
    double xdds = 0.0;
    double ydds = 0.0;
    if (i == 0)
    {
      xdds = (x_over_s_first_derivatives[i + 1] - x_over_s_first_derivatives[i]) /
             (accumulated_s->at(i + 1) - accumulated_s->at(i));
      ydds = (y_over_s_first_derivatives[i + 1] - y_over_s_first_derivatives[i]) /
             (accumulated_s->at(i + 1) - accumulated_s->at(i));
    }
    else if (i == points_size - 1)
    {
      xdds = (x_over_s_first_derivatives[i] - x_over_s_first_derivatives[i - 1]) /
             (accumulated_s->at(i) - accumulated_s->at(i - 1));
      ydds = (y_over_s_first_derivatives[i] - y_over_s_first_derivatives[i - 1]) /
             (accumulated_s->at(i) - accumulated_s->at(i - 1));
    }
    else
    {
      xdds = (x_over_s_first_derivatives[i + 1] - x_over_s_first_derivatives[i - 1]) /
             (accumulated_s->at(i + 1) - accumulated_s->at(i - 1));
      ydds = (y_over_s_first_derivatives[i + 1] - y_over_s_first_derivatives[i - 1]) /
             (accumulated_s->at(i + 1) - accumulated_s->at(i - 1));
    }
    x_over_s_second_derivatives.push_back(xdds);
    y_over_s_second_derivatives.push_back(ydds);
  }

  for (std::size_t i = 0; i < points_size; ++i)
  {
    double xds = x_over_s_first_derivatives[i];
    double yds = y_over_s_first_derivatives[i];
    double xdds = x_over_s_second_derivatives[i];
    double ydds = y_over_s_second_derivatives[i];

    double kappa = (xds * ydds - yds * xdds) / (std::sqrt(xds * xds + yds * yds) * (xds * xds + yds * yds) + 1e-6);
    kappas->push_back(kappa);
  }

  // Dkappa calculation
  for (std::size_t i = 0; i < points_size; ++i)
  {
    double dkappa = 0.0;
    if (i == 0)
    {
      dkappa = (kappas->at(i + 1) - kappas->at(i)) / (accumulated_s->at(i + 1) - accumulated_s->at(i));
    }
    else if (i == points_size - 1)
    {
      dkappa = (kappas->at(i) - kappas->at(i - 1)) / (accumulated_s->at(i) - accumulated_s->at(i - 1));
    }
    else
    {
      dkappa = (kappas->at(i + 1) - kappas->at(i - 1)) / (accumulated_s->at(i + 1) - accumulated_s->at(i - 1));
    }
    dkappas->push_back(dkappa);
  }
  return true;
}

// 移除重叠的参考路径点
void PathMatcher::RemoveDuplicates(std::vector<ReferencePoint> *points)
{
  // CHECK_NOTNULL(points);
  // int count = 0;
  // const double limit = kDuplicatedPointsEpsilon * kDuplicatedPointsEpsilon;
  // for (size_t i = 0; i < points->size(); ++i)
  // {
  //   if (count == 0 || (*points)[i].DistanceSquareTo((*points)[count - 1]) > limit)
  //   {
  //     (*points)[count++] = (*points)[i];
  //   }
  //   else
  //   {
  //     (*points)[count - 1].add_lane_waypoints((*points)[i].lane_waypoints());
  //   }
  // }
  // points->resize(count);
}

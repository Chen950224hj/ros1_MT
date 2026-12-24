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
 * Modified function input and used only some functions
 **/
#include "line_segment2d.h"
#include "math_utils.h"
namespace
{
bool IsWithin(double val, double bound1, double bound2)
{
  if (bound1 > bound2)
  {
    std::swap(bound1, bound2);
  }
  return val >= bound1 - kMathEpsilon && val <= bound2 + kMathEpsilon;
}

}  // namespace

LineSegment2d::LineSegment2d()
{
  unit_direction_ = Vec2d(1, 0);
}

LineSegment2d::LineSegment2d(const Vec2d& start, const Vec2d& end) : start_(start), end_(end)
{
  const double dx = end_.x() - start_.x();
  const double dy = end_.y() - start_.y();
  length_ = hypot(dx, dy);
  unit_direction_ = (length_ <= kMathEpsilon ? Vec2d(0, 0) : Vec2d(dx / length_, dy / length_));
  heading_ = unit_direction_.Angle();
}

Vec2d LineSegment2d::rotate(const double angle)
{
  Vec2d diff_vec = end_ - start_;
  diff_vec.SelfRotate(angle);
  return start_ + diff_vec;
}

double LineSegment2d::length() const
{
  return length_;
}

double LineSegment2d::length_sqr() const
{
  return length_ * length_;
}

double LineSegment2d::DistanceTo(const Vec2d& point) const
{
  if (length_ <= kMathEpsilon)
  {
    return point.DistanceTo(start_);
  }
  const double x0 = point.x() - start_.x();
  const double y0 = point.y() - start_.y();
  const double proj = x0 * unit_direction_.x() + y0 * unit_direction_.y();
  if (proj <= 0.0)
  {
    return hypot(x0, y0);
  }
  if (proj >= length_)
  {
    return point.DistanceTo(end_);
  }
  return std::abs(x0 * unit_direction_.y() - y0 * unit_direction_.x());
}

double LineSegment2d::DistanceTo(const Vec2d& point, Vec2d* const nearest_pt) const
{
  //   CHECK_NOTNULL(nearest_pt);
  if (length_ <= kMathEpsilon)
  {
    *nearest_pt = start_;
    return point.DistanceTo(start_);
  }
  const double x0 = point.x() - start_.x();
  const double y0 = point.y() - start_.y();
  const double proj = x0 * unit_direction_.x() + y0 * unit_direction_.y();
  if (proj < 0.0)
  {
    *nearest_pt = start_;
    return hypot(x0, y0);
  }
  if (proj > length_)
  {
    *nearest_pt = end_;
    return point.DistanceTo(end_);
  }
  *nearest_pt = start_ + unit_direction_ * proj;
  return std::abs(x0 * unit_direction_.y() - y0 * unit_direction_.x());
}

double LineSegment2d::DistanceSquareTo(const Vec2d& point) const
{
  if (length_ <= kMathEpsilon)
  {
    return point.DistanceSquareTo(start_);
  }
  const double x0 = point.x() - start_.x();
  const double y0 = point.y() - start_.y();
  const double proj = x0 * unit_direction_.x() + y0 * unit_direction_.y();
  if (proj <= 0.0)
  {
    return Square(x0) + Square(y0);
  }
  if (proj >= length_)
  {
    return point.DistanceSquareTo(end_);
  }
  return Square(x0 * unit_direction_.y() - y0 * unit_direction_.x());
}

double LineSegment2d::DistanceSquareTo(const Vec2d& point, Vec2d* const nearest_pt) const
{
  //   CHECK_NOTNULL(nearest_pt);
  if (length_ <= kMathEpsilon)
  {
    *nearest_pt = start_;
    return point.DistanceSquareTo(start_);
  }
  const double x0 = point.x() - start_.x();
  const double y0 = point.y() - start_.y();
  const double proj = x0 * unit_direction_.x() + y0 * unit_direction_.y();
  if (proj <= 0.0)
  {
    *nearest_pt = start_;
    return Square(x0) + Square(y0);
  }
  if (proj >= length_)
  {
    *nearest_pt = end_;
    return point.DistanceSquareTo(end_);
  }
  *nearest_pt = start_ + unit_direction_ * proj;
  return Square(x0 * unit_direction_.y() - y0 * unit_direction_.x());
}

bool LineSegment2d::IsPointIn(const Vec2d& point) const
{
  if (length_ <= kMathEpsilon)
  {
    return std::abs(point.x() - start_.x()) <= kMathEpsilon && std::abs(point.y() - start_.y()) <= kMathEpsilon;
  }
  const double prod = common::math::CrossProd(point, start_, end_);
  if (std::abs(prod) > kMathEpsilon)
  {
    return false;
  }
  return IsWithin(point.x(), start_.x(), end_.x()) && IsWithin(point.y(), start_.y(), end_.y());
}

double LineSegment2d::ProjectOntoUnit(const Vec2d& point) const
{
  return unit_direction_.InnerProd(point - start_);
}

double LineSegment2d::ProductOntoUnit(const Vec2d& point) const
{
  return unit_direction_.CrossProdVec(point - start_);
}

bool LineSegment2d::HasIntersect(const LineSegment2d& other_segment) const
{
  Vec2d point;
  return GetIntersect(other_segment, &point);
}

bool LineSegment2d::GetIntersect(const LineSegment2d& other_segment, Vec2d* const point) const
{
  //   CHECK_NOTNULL(point);
  if (IsPointIn(other_segment.start()))
  {
    *point = other_segment.start();
    return true;
  }
  if (IsPointIn(other_segment.end()))
  {
    *point = other_segment.end();
    return true;
  }
  if (other_segment.IsPointIn(start_))
  {
    *point = start_;
    return true;
  }
  if (other_segment.IsPointIn(end_))
  {
    *point = end_;
    return true;
  }
  if (length_ <= kMathEpsilon || other_segment.length() <= kMathEpsilon)
  {
    return false;
  }
  const double cc1 = common::math::CrossProd(start_, end_, other_segment.start());
  const double cc2 = common::math::CrossProd(start_, end_, other_segment.end());
  if (cc1 * cc2 >= -kMathEpsilon)
  {
    return false;
  }
  const double cc3 = common::math::CrossProd(other_segment.start(), other_segment.end(), start_);
  const double cc4 = common::math::CrossProd(other_segment.start(), other_segment.end(), end_);
  if (cc3 * cc4 >= -kMathEpsilon)
  {
    return false;
  }
  const double ratio = cc4 / (cc4 - cc3);
  *point = Vec2d(start_.x() * ratio + end_.x() * (1.0 - ratio), start_.y() * ratio + end_.y() * (1.0 - ratio));
  return true;
}

// return distance with perpendicular foot point.
double LineSegment2d::GetPerpendicularFoot(const Vec2d& point, Vec2d* const foot_point) const
{
  //   CHECK_NOTNULL(foot_point);
  if (length_ <= kMathEpsilon)
  {
    *foot_point = start_;
    return point.DistanceTo(start_);
  }
  const double x0 = point.x() - start_.x();
  const double y0 = point.y() - start_.y();
  const double proj = x0 * unit_direction_.x() + y0 * unit_direction_.y();
  *foot_point = start_ + unit_direction_ * proj;
  return std::abs(x0 * unit_direction_.y() - y0 * unit_direction_.x());
}

// 求线段与多边形的交点
// std::pair<Vec2d, Vec2d> LineSegment2d::GetIntersections(
//   const Vec2d& fixed_point, 
//   const Vec2d& direction, 
//   const std::vector<LineSegment2d>& polygon, 
//   double extension_length = 1000.0) const
// {
//   // 根据定点和方向构建线段
//   Vec2d end_point = fixed_point + direction * extension_length;
//   LineSegment2d line(fixed_point, end_point);

//   std::vector<Vec2d> intersections;
//   Vec2d intersection;

//   // 遍历多边形的每条边，求交点
//   for (const auto& edge : polygon) {
//       if (line.GetIntersect(edge, &intersection)) {
//           intersections.push_back(intersection);
//       }
//   }

//   Vec2d first_intersection;
//   Vec2d last_intersection;

//   if (!intersections.empty()) {
//     first_intersection = intersections.front();
//     last_intersection = intersections.back();
//   }

//   // 按交点到定点的投影距离排序
//   // std::sort(intersections.begin(), intersections.end(), [&line, &fixed_point](const Vec2d& a, const Vec2d& b) {
//   //     return line.ProjectOntoUnit(a) < line.ProjectOntoUnit(b);
//   // });

//   // double dist_to_first = 0.0;
//   // double dist_to_last = 0.0;

//   // if (!intersections.empty()) {
//   //     dist_to_first = fixed_point.DistanceTo(intersections.front());
//   //     dist_to_last = fixed_point.DistanceTo(intersections.back());
//   // }

//   return {first_intersection, last_intersection};
// }

// 求直线与线段的交点
std::optional<Vec2d> LineSegment2d::GetLineSegmentIntersection(
  const Vec2d& line_start, 
  const Vec2d& line_dir, 
  const LineSegment2d& segment) const
{
  Vec2d intersection;
  // 构建一条足够长的线段来表示直线
  Vec2d line_end = line_start + line_dir * 200.0;
  LineSegment2d line(line_start, line_end);
  if (line.GetIntersect(segment, &intersection)) {
      return intersection;
  }
  return std::nullopt;
}

// 分割多边形的函数
std::pair<std::vector<Vec2d>, std::vector<Vec2d>> LineSegment2d::SplitPolygonByLine(
  const std::vector<Vec2d>& polygon,
  const Vec2d& line_start,
  const Vec2d& line_dir) const
{
  std::vector<Vec2d> intersections;
  std::vector<size_t> intersection_indices;

  // 找出所有交点及其对应的边索引
  for (size_t i = 0; i < polygon.size(); ++i) {
      size_t next_i = (i + 1) % polygon.size();
      LineSegment2d edge(polygon[i], polygon[next_i]);
      if (auto intersection = GetLineSegmentIntersection(line_start, line_dir, edge)) {
          intersections.push_back(*intersection);
          intersection_indices.push_back(i);
      }
  }
  // std::cout << "交点个数:" << intersections.size() << std::endl;
  
  // 按投影距离排序交点
  std::sort(intersections.begin(), intersections.end(),
           [&line_start, &line_dir](const Vec2d& a, const Vec2d& b) {
               Vec2d vec_a = a - line_start;
               Vec2d vec_b = b - line_start;
               return vec_a.InnerProd(line_dir) < vec_b.InnerProd(line_dir);
           });

  // 确保有两个有效交点
  if (intersections.size() < 2) {
      return {{}, {}};
  }

  const Vec2d& first = intersections.front();
  const Vec2d& last = intersections.back();

  // 创建分割线段
  LineSegment2d split_line(first, last);
  // Vec2d split_vec = last - first;

  std::vector<Vec2d> polygon1, polygon2;
  // 添加首尾交点
  polygon1.push_back(first);
  polygon2.push_back(first);

  polygon1.push_back(last);
  polygon2.push_back(last);
  bool current_side = true; // 初始在分割线一侧
  
  for (size_t i = 0; i < polygon.size(); ++i) {
      const Vec2d& current = polygon[i];
      // const Vec2d& next = polygon[(i+1)%polygon.size()];
      
      // 判断顶点所在侧
      double cross = split_line.ProductOntoUnit(current);
      // bool side = cross > kMathEpsilon;
      bool side = split_line.ProductOntoUnit(current) > kMathEpsilon;
      
      if (current_side != side){
          // // 添加交点
          // if (current_side) {
          //     polygon1.push_back(split_line.end());
          //     polygon2.push_back(split_line.start());
          // } else {
          //     polygon1.push_back(split_line.start());
          //     polygon2.push_back(split_line.end());
          // }
          // current_side = side;
          polygon2.push_back(current);
      }
      else{
        polygon1.push_back(current);
      }
      
      // 添加顶点到对应多边形
      // (current_side ? polygon1 : polygon2).push_back(current);
      // polygon1.push_back(current);

  }
  // std::cout << "polygon.size():" << polygon.size() << "polygon1.size():" << polygon1.size() << "polygon2.size():" << polygon2.size() << std::endl;

  // // 确保有两个交点才能分割
  // if (intersections.size() < 2) {
  //     return {{}, {}};
  // }

  // std::vector<Vec2d> polygon1, polygon2;
  // size_t start_index = intersection_indices.front();
  // size_t end_index = intersection_indices.back();

  // // 构建第一个多边形
  // polygon1.push_back(intersections.front());
  // for (size_t i = (start_index + 1) % polygon.size(); ; i = (i + 1) % polygon.size()) {
  //     polygon1.push_back(polygon[i]);
  //     if (i == end_index) {
  //         polygon1.push_back(intersections.back());
  //         break;
  //     }
  // }


  // // 构建第二个多边形
  // polygon2.push_back(intersections.back());
  // for (size_t i = (end_index + 1) % polygon.size(); ; i = (i + 1) % polygon.size()) {
  //     polygon2.push_back(polygon[i]);
  //     if (i == start_index) {
  //         polygon2.push_back(intersections.front());
  //         break;
  //     }
  // }

  return {polygon1, polygon2};
}

std::pair<std::vector<Vec2d>, std::vector<Vec2d>> LineSegment2d::SplitPolygonByLine(
  const std::vector<Vec2d>& polygon,
  const Vec2d& line_start,
  const bool& is_left,
  const Vec2d& front_line_dir,
  const Vec2d& back_line_dir) const
{
  // 交点查找函数，返回交点及其所在边的索引
  auto find_closest_intersection = [&](const Vec2d& dir) -> std::tuple<std::optional<Vec2d>, int, int> {
    double min_dist = std::numeric_limits<double>::max();
    Vec2d closest;
    int edge_start = -1, edge_end = -1;
    
    for (size_t i = 0; i < polygon.size(); ++i) {
      size_t next_i = (i + 1) % polygon.size();
      LineSegment2d edge(polygon[i], polygon[next_i]);
      if (auto intersection = GetLineSegmentIntersection(line_start, dir, edge)) {
        double dist = line_start.DistanceTo(*intersection);
        if (dist < min_dist) {
          min_dist = dist;
          closest = *intersection;
          edge_start = i;
          edge_end = next_i;
        }
      }
    }
    return {edge_start != -1 ? std::make_optional(closest) : std::nullopt, edge_start, edge_end};
  };

  // 获取交点及边信息
  auto [front_inter, fs, fe] = find_closest_intersection(front_line_dir);
  auto [back_inter, bs, be] = find_closest_intersection(back_line_dir);

  const int poly_size = static_cast<int>(polygon.size());
  if (fs < 0 || fe < 0 || bs < 0 || be < 0 ||   // 无效索引检查
      fs >= poly_size || fe >= poly_size ||     // 索引范围检查
      bs >= poly_size || be >= poly_size) {  // 索引范围检查
    return {{}, {}};
  }
  
  if (!front_inter || !back_inter) return {{}, {}};

  // 根据边索引收集顶点
  auto collect_vertices = [&](int start_edge, int end_edge, bool start_front) {
    std::vector<Vec2d> result;
    if (start_edge < 0 || start_edge >= poly_size || 
      end_edge < 0 || end_edge >= poly_size) {
      return result;
    }
    int current = start_edge;
    if (is_left)
    {
      if (start_front){
        result.push_back(*front_inter);
      }else{
        result.push_back(*back_inter);
      }
      while (true) {
        if (current == end_edge) 
        {
          result.push_back(polygon[current]);
          if (start_front){
            result.push_back(*back_inter);
          }else{
            result.push_back(*front_inter);
          }
          break;
        }
        result.push_back(polygon[current]);
        current = (current + 1) % polygon.size();
      }
    }else{
      if (start_front){
        result.push_back(*back_inter);
      }else{
        result.push_back(*front_inter);
      }
      while (true) {
        if (current == end_edge)
        {
          result.push_back(polygon[current]);
          if (start_front){
            result.push_back(*front_inter);
          }else{
            result.push_back(*back_inter);
          }
          break;
        }
        result.push_back(polygon[current]);
        current = (current + 1) % polygon.size();
      }
    }
    return result;
  };

  // 构建两个多边形
  std::vector<Vec2d> polygon1 = collect_vertices(fe, bs, true);
  std::vector<Vec2d> polygon2 = collect_vertices(be, fs, false);

  return {polygon1, polygon2};
}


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
#include <iostream>
#include <vector>
#include "CubicSpline2D.h"
#include "vec2d.h"
#include "reference_point.h"
#include "path_points.h"
#include "FrenetPath.h"
#include "auxiliary_function.h"
#include "angle.h"
#include "box2d.h"

#include "cartesian_frenet_conversion.h"

//参考线
class PathMatcher
{
public:
  PathMatcher() = default;
  ~PathMatcher() = default;
  static ReferencePoint MatchToPath(const double s, const std::vector<ReferencePoint> &reference_points);

  static ReferencePoint MatchToPath(const std::vector<ReferencePoint> &reference_points,
                                    const double x, const double y,const bool is_consider_heading = false,const double theta = 0);
                                    
  /*!
   * @brief 规划起点在全局参考线上快速匹配；回写 cur_index 为匹配下标（供切局部参考窗）
   * @note 从 cur_index 起搜最近点，要求航向差 < 60°；cur_index 输出一般为 index_min-1
   */
  static ReferencePoint MatchToPath_Fast(const std::vector<ReferencePoint> &reference_points,
                                         const double x, const double y,const double theta,  int &cur_index);

  static PathPoint MatchToPath(const std::vector<PathPoint> &reference_line,
                               const double s);

  /*!
   * @brief XY → SL（含端点外推）：线内顶点按投影垂距；投影被钳到首/末点时沿端点切线外推：
   *          s = 端点 s + 切线方向投影（起点之前为负 / 终点之后为正）
   *          l = 相对端点切线的垂直距离（左正右负）
   *        避免参考线首尾外顶点把纵向分量混进 l（旧实现 l = 到端点的弦长）。
   */
  static std::pair<double, double> GetPathFrenetCoordinate(const std::vector<ReferencePoint> &reference_points, const double x,
                                                           const double y);

  /// @brief GetPathFrenetCoordinate 的显式别名（语义相同，用于强调允许超出参考线首尾）
  static std::pair<double, double> GetPathFrenetCoordinateExtended(const std::vector<ReferencePoint> &reference_points,
                                                                   const double x, const double y);

  static ReferencePoint FindProjectionPoint(const ReferencePoint &p0,
                                            const ReferencePoint &p1, const double x,
                                            const double y);

  static bool ComputePathProfile(const std::vector<std::pair<double, double>> &xy_points, std::vector<double> *headings,
                                 std::vector<double> *accumulated_s, std::vector<double> *kappas,
                                 std::vector<double> *dkappas);
  static void RemoveDuplicates(std::vector<ReferencePoint> *points);

  static ReferencePoint InterpolateUsingLinearApproximation(const ReferencePoint &p0, const ReferencePoint &p1,
                                                            const double s);
                                                            
  static PathPoint InterpolateUsingLinearApproximation(const PathPoint &p0,
                                                       const PathPoint &p1,
                                                       const double s);

private:
  const double kDuplicatedPointsEpsilon = 1e-7;
  std::shared_ptr<Auxiliary> aux;

  static bool isEnd_;
  static double end_s_;
};

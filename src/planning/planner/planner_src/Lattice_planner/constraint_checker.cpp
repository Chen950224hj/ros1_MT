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
  Modification: Modify the input of the constructor
**/

#include "constraint_checker.h"

namespace
{
  template <typename T>
  bool WithinRange(const T v, const T lower, const T upper)
  {
    return lower <= v && v <= upper;
  }
} // namespace

ConstraintChecker::Result ConstraintChecker::ValidTrajectory(const DiscretizedTrajectory &trajectory)
{
  double first_time ;
  if ( trajectory.size() > 0 )
  {
    first_time = trajectory[0].relative_time;

  }
  
  const double kMaxCheckRelativeTime = Config_.FLAGS_trajectory_time_length;
  for (const auto &p : trajectory)
  {

    double t = p.relative_time;
    if (t > first_time + 1.0)
    {
      break;
    }
    double lon_v = p.v;
    if (!WithinRange(lon_v, Config_.FLAGS_speed_lower_bound, Config_.FLAGS_speed_upper_bound))
    {
      // std::cout << "Velocity at relative time " << t << " exceeds bound, value: " << lon_v << ", bound ["
      //           << Config_.FLAGS_speed_lower_bound << ", " << Config_.FLAGS_speed_upper_bound << "]."
      //           << "\n";
      return Result::LON_VELOCITY_OUT_OF_BOUND;
    }

    double lon_a = p.a;
    if (!WithinRange(lon_a, Config_.FLAGS_longitudinal_acceleration_lower_bound, Config_.FLAGS_longitudinal_acceleration_upper_bound))
    {
      // std::cout << "Longitudinal acceleration at relative time " << t << " exceeds bound, value: " << lon_a
      //           << ", bound [" << Config_.FLAGS_longitudinal_acceleration_lower_bound << ", "
      //           << Config_.FLAGS_longitudinal_acceleration_upper_bound << "]."
      //           << "\n";
      return Result::LON_ACCELERATION_OUT_OF_BOUND;
    }

    double kappa = p.kappa;
    if (Config_.FLAGS_cur_gear == true)
    {
      if (!WithinRange(kappa, -Config_.FLAGS_kappa_bound, Config_.FLAGS_kappa_bound + 0.06 ))
      {
        // std::cout << "Kappa at relative time " << t << " exceeds bound, value: " << kappa << ", bound ["
        //           << -Config_.FLAGS_kappa_bound << ", " << Config_.FLAGS_kappa_bound << "]."
        //           << "\n";
        return Result::CURVATURE_OUT_OF_BOUND;
      }
    }
    else
    {
      if (!WithinRange(kappa, -Config_.FLAGS_kappa_bound - 0.06, Config_.FLAGS_kappa_bound  ))
      {
        // std::cout << "Kappa at relative time " << t << " exceeds bound, value: " << kappa << ", bound ["
        //           << -Config_.FLAGS_kappa_bound << ", " << Config_.FLAGS_kappa_bound << "]."
        //           << "\n";
        return Result::CURVATURE_OUT_OF_BOUND;
      }      
    }

    // std::cout << "kappa---------------------------------------------:" << kappa  << std::endl;

  }

  for (size_t i = 1; i < trajectory.size(); ++i)
  {
    const auto &p0 = trajectory[static_cast<uint32_t>(i - 1)];
    const auto &p1 = trajectory[static_cast<uint32_t>(i)];

    if (p1.relative_time > first_time + 1.0)
    {
      break;
    }

    // lon_jerk和lat_a
    double t = p0.relative_time;

    double dt = p1.relative_time - p0.relative_time;
    double d_lon_a = p1.a - p0.a;
    double lon_jerk = d_lon_a / dt;
    if (!WithinRange(lon_jerk, Config_.FLAGS_longitudinal_jerk_lower_bound, Config_.FLAGS_longitudinal_jerk_upper_bound))
    {
      // std::cout << "Longitudinal jerk at relative time " << t << " exceeds bound, value: " << lon_jerk << ", bound ["
      //           << Config_.FLAGS_longitudinal_jerk_lower_bound << ", " << Config_.FLAGS_longitudinal_jerk_upper_bound << "].";
      return Result::LON_JERK_OUT_OF_BOUND;
    }
    double d_lat_a = p1.kappa - p0.kappa;
    double lat_jerk = d_lat_a / dt;
    if (!WithinRange(lat_jerk, -Config_.FLAGS_dkappa_bound, Config_.FLAGS_dkappa_bound))
    {
      return Result::LAT_JERK_OUT_OF_BOUND;
    }
    // double lat_a = p1.v * p1.v * p1.kappa;
    // if (!WithinRange(lat_a, -Config_.FLAGS_lateral_acceleration_bound, Config_.FLAGS_lateral_acceleration_bound))
    // {
    //   // std::cout << "Lateral acceleration at relative time " << t << " exceeds bound, value: " << lat_a << ",bound["
    //   //           << -FLAGS_lateral_acceleration_bound << ", " << FLAGS_lateral_acceleration_bound << "].";
    //   return Result::LAT_ACCELERATION_OUT_OF_BOUND;
    // }

    // due to low quality reference line.
    /*
        double d_lat_a = p1.v * p1.v * p1.kappa - p0.v * p0.v * p0.kappa;
        double lat_jerk = d_lat_a / dt;
        if (!WithinRange(lat_jerk, -FLAGS_lateral_jerk_bound, FLAGS_lateral_jerk_bound))
        {
          // std::cout << "Lateral jerk at relative time " << t << " exceeds bound, value: " << lat_jerk << ", bound
          ["
          //           << -FLAGS_lateral_jerk_bound << ", " << FLAGS_lateral_jerk_bound << "].";
          return Result::LAT_JERK_OUT_OF_BOUND;
        }
      */
  }

  return Result::VALID;
}
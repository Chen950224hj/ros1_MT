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
  Modification: Modify the input of the constructor
**/

#include "lateral_osqp_optimizer.h"

#include <cmath>
#include <iostream>
#include <string>
#include <utility>

extern PlannerResult global_result;

namespace
{

// 与下方横向 d'/d'' 约束保持一致。若初态已超出该范围，问题从一开始就是
// primal infeasible，继续求解只会得到不可信的残差解。
constexpr double kLateralDerivativeLimit = 2.0;
constexpr double kStateBoundTolerance = 1.0e-6;

bool RejectLateralSolution(const std::string &reason)
{
  std::cout << "[lateral_qp.fail] " << reason << std::endl;

  // 保留更具体的起点/障碍故障；其余横向求解失败统一上报 15。
  const int st = global_result.planner_status;
  if (st != PLANNER_START_TOO_FAR &&
      st != PLANNER_START_YAW_TOO_FAR &&
      st != PLANNER_OBSTACLE_STOP_NEED_DETOUR &&
      st != PLANNER_MQTT_OBSTACLE_STOP &&
      st != PLANNER_DETOUR_NOT_ENOUGH &&
      st != PLANNER_OVERTAKE_NOT_ENOUGH)
  {
    global_result.planner_status = PLANNER_LATERAL_NO_SOLUTION;
  }
  return false;
}

} // namespace

//--------------------------------osqps--------------------------------------//
bool LateralOSQPOptimizer::optimize(const std::array<double, 3> &d_state, const double delta_s,
                                    const std::vector<std::pair<double, double>> &d_bounds)
{
  opt_d_.clear();
  opt_d_prime_.clear();
  opt_d_pprime_.clear();

  if (d_bounds.size() < 2 || !std::isfinite(delta_s) || delta_s <= 0.0)
  {
    return RejectLateralSolution(
        "invalid bounds/delta_s: size=" + std::to_string(d_bounds.size()) +
        " delta_s=" + std::to_string(delta_s));
  }
  if (!std::isfinite(d_state[0]) || !std::isfinite(d_state[1]) ||
      !std::isfinite(d_state[2]))
  {
    return RejectLateralSolution(
        "non-finite initial state: d=" + std::to_string(d_state[0]) +
        " d'=" + std::to_string(d_state[1]) +
        " d''=" + std::to_string(d_state[2]));
  }

  // OSQP 同时固定初始 d/d'/d''，并要求所有点的 |d'|、|d''| <= 2。
  // 先做显式预检，避免把约束冲突交给求解器后复制一个不可信残差解。
  if (std::abs(d_state[1]) > kLateralDerivativeLimit ||
      std::abs(d_state[2]) > kLateralDerivativeLimit)
  {
    return RejectLateralSolution(
        "initial derivative exceeds QP limit: d'=" +
        std::to_string(d_state[1]) + " d''=" + std::to_string(d_state[2]) +
        " limit=" + std::to_string(kLateralDerivativeLimit));
  }
  if (d_state[0] < d_bounds.front().first - kStateBoundTolerance ||
      d_state[0] > d_bounds.front().second + kStateBoundTolerance)
  {
    return RejectLateralSolution(
        "initial d outside corridor: d=" + std::to_string(d_state[0]) +
        " bounds=[" + std::to_string(d_bounds.front().first) + "," +
        std::to_string(d_bounds.front().second) + "]");
  }

  for (size_t i = 0; i < d_bounds.size(); ++i)
  {
    const auto &bound = d_bounds[i];
    if (!std::isfinite(bound.first) || !std::isfinite(bound.second) ||
        bound.first > bound.second)
    {
      return RejectLateralSolution(
          "invalid lateral bound at index " + std::to_string(i) +
          ": [" + std::to_string(bound.first) + "," +
          std::to_string(bound.second) + "]");
    }

    // [0,0] 是下游约定的“走廊关闭”哨兵，不能作为普通约束继续求解。
    if (bound.first == 0.0 && bound.second == 0.0)
    {
      if (Config_.FLAGS_enable_detour == false &&
          global_result.planner_status != PLANNER_DETOUR_NOT_ENOUGH &&
          global_result.planner_status != PLANNER_OVERTAKE_NOT_ENOUGH)
      {
        global_result.planner_status = PLANNER_OBSTACLE_STOP_NEED_DETOUR;
      }
      else
      {
        global_result.planner_status =
            global_result.detour_is_overtake ? PLANNER_OVERTAKE_NOT_ENOUGH
                                             : PLANNER_DETOUR_NOT_ENOUGH;
      }
      return RejectLateralSolution(
          "lateral corridor closed at index " + std::to_string(i));
    }
  }

  // 1.构造出P权重矩阵即代价函数
  std::vector<c_float> P_data;
  std::vector<c_int> P_indices;
  std::vector<c_int> P_indptr;
  //建立目标函数中的P矩阵，主要包括权重分配
  CalculateKernel(d_bounds, &P_data, &P_indices, &P_indptr);

  // 2.构造上下边界lower_bounds和upper_bounds
  delta_s_ = delta_s; // 1m
  const int num_var = static_cast<int>(d_bounds.size());
  const int kNumParam = 3 * static_cast<int>(d_bounds.size());
  const int kNumConstraint = kNumParam + 3 * (num_var - 1) + 3;
  c_float lower_bounds[kNumConstraint];
  c_float upper_bounds[kNumConstraint];

  const int prime_offset = num_var;
  const int pprime_offset = 2 * num_var;

  std::vector<std::vector<std::pair<c_int, c_float>>> columns;
  columns.resize(kNumParam);

  int constraint_index = 0;

  // 3.建立约束矩阵
  // constraint_index:0~2
  // d_i+1'' - d_i''
  for (int i = 0; i + 1 < num_var; ++i)
  {
    columns[pprime_offset + i].emplace_back(constraint_index, -1.0);
    columns[pprime_offset + i + 1].emplace_back(constraint_index, 1.0);
    // FLAGS_lateral_third_order_derivative_max=0.1
    lower_bounds[constraint_index] = -Config_.FLAGS_lateral_third_order_derivative_max * delta_s_;
    upper_bounds[constraint_index] = Config_.FLAGS_lateral_third_order_derivative_max * delta_s_;
    ++constraint_index;
  }

  // constraint_index:3~5
  // d_i+1' - d_i' - 0.5 * ds * (d_i'' + d_i+1'')
  for (int i = 0; i + 1 < num_var; ++i)
  {
    columns[prime_offset + i].emplace_back(constraint_index, -1.0);
    columns[prime_offset + i + 1].emplace_back(constraint_index, 1.0);
    columns[pprime_offset + i].emplace_back(constraint_index, -0.5 * delta_s_);
    columns[pprime_offset + i + 1].emplace_back(constraint_index, -0.5 * delta_s_);

    lower_bounds[constraint_index] = 0.0;
    upper_bounds[constraint_index] = 0.0;
    ++constraint_index;
  }

  // constraint_index:6~8
  // d_i+1 - d_i - d_i' * ds - 1/3 * d_i'' * ds^2 - 1/6 * d_i+1'' * ds^2
  for (int i = 0; i + 1 < num_var; ++i)
  {
    columns[i].emplace_back(constraint_index, -1.0);
    columns[i + 1].emplace_back(constraint_index, 1.0);
    columns[prime_offset + i].emplace_back(constraint_index, -delta_s_);
    columns[pprime_offset + i].emplace_back(constraint_index, -delta_s_ * delta_s_ / 3.0);
    columns[pprime_offset + i + 1].emplace_back(constraint_index, -delta_s_ * delta_s_ / 6.0);

    lower_bounds[constraint_index] = 0.0;
    upper_bounds[constraint_index] = 0.0;
    ++constraint_index;
  }

  columns[0].emplace_back(constraint_index, 1.0);
  lower_bounds[constraint_index] = d_state[0]; // d
  upper_bounds[constraint_index] = d_state[0];
  ++constraint_index;

  columns[prime_offset].emplace_back(constraint_index, 1.0);
  lower_bounds[constraint_index] = d_state[1]; // d'
  upper_bounds[constraint_index] = d_state[1];
  ++constraint_index;

  columns[pprime_offset].emplace_back(constraint_index, 1.0);
  lower_bounds[constraint_index] = d_state[2]; // d''
  upper_bounds[constraint_index] = d_state[2];
  ++constraint_index;

  //边界约束
  for (int i = 0; i < kNumParam; ++i)
  {
    columns[i].emplace_back(constraint_index, 1.0);
    if (i < num_var)
    {
      lower_bounds[constraint_index] = d_bounds[i].first;
      upper_bounds[constraint_index] = d_bounds[i].second;
    }
    else
    {
      lower_bounds[constraint_index] = -kLateralDerivativeLimit;
      upper_bounds[constraint_index] = kLateralDerivativeLimit;
    }
    ++constraint_index;
  }


  CHECK_EQ(constraint_index, kNumConstraint);

  // 4.约束矩阵的压缩CSC
  std::vector<c_float> A_data;
  std::vector<c_int> A_indices;
  std::vector<c_int> A_indptr;
  int ind_p = 0;
  for (int j = 0; j < kNumParam; ++j)
  {
    A_indptr.push_back(ind_p);
    for (const auto &row_data_pair : columns[j])
    {
      A_data.push_back(row_data_pair.second);
      A_indices.push_back(row_data_pair.first);
      ++ind_p;
    }
  }
  A_indptr.push_back(ind_p);

  // 5.左右边界作为偏差项q用以控制轨迹和参考线的偏离程度
  double q[kNumParam];
  for (int i = 0; i < kNumParam; ++i)
  {
    if (i < num_var)
    {
      q[i] = -2.0 * Config_.FLAGS_weight_lateral_obstacle_distance * (d_bounds[i].first + d_bounds[i].second);
    }
    else
    {
      q[i] = 0.0;
    }
  }

  //调用osqp建立workspace，需要以csc矩阵形式传入求解器。

  // Problem settings
  OSQPSettings *settings = reinterpret_cast<OSQPSettings *>(c_malloc(sizeof(OSQPSettings)));

  // Define Solver settings as default
  osqp_set_default_settings(settings);
  settings->alpha = 1.0; // Change alpha parameter
  settings->eps_abs = 1.0e-05;
  settings->eps_rel = 1.0e-05;
  settings->max_iter = 5000;
  settings->polish = true; 
  settings->verbose = Config_.FLAGS_enable_osqp_debug;

  // Populate data
  OSQPData *data = reinterpret_cast<OSQPData *>(c_malloc(sizeof(OSQPData)));
  data->n = kNumParam;
  data->m = kNumConstraint;
  data->P = csc_matrix(data->n, data->n, P_data.size(), P_data.data(), P_indices.data(), P_indptr.data());
  data->q = q;
  data->A = csc_matrix(data->m, data->n, A_data.size(), A_data.data(), A_indices.data(), A_indptr.data());
  data->l = lower_bounds;
  data->u = upper_bounds;

  // Workspace
  OSQPWorkspace *work = nullptr;
  c_int setup_status = osqp_setup(&work, data, settings);

  auto cleanup_osqp = [&]() {
    if (work != nullptr)
    {
      osqp_cleanup(work);
      work = nullptr;
    }
    c_free(data->A);
    c_free(data->P);
    c_free(data);
    c_free(settings);
  };

  if (setup_status != 0 || work == nullptr)
  {
    cleanup_osqp();
    return RejectLateralSolution("osqp_setup returned null workspace");
  }

  // Solve Problem
  const c_int solve_status = osqp_solve(work);
  if (solve_status != 0 || work->info == nullptr ||
      work->solution == nullptr || work->info->status_val != OSQP_SOLVED)
  {
    const int status_val =
        (work->info != nullptr) ? static_cast<int>(work->info->status_val) : -999;
    const int iterations =
        (work->info != nullptr) ? static_cast<int>(work->info->iter) : -1;
    const std::string osqp_status =
        (work->info != nullptr && work->info->status != nullptr)
            ? work->info->status
            : "unknown";
    cleanup_osqp();
    return RejectLateralSolution(
        "osqp_solve failed: ret=" + std::to_string(solve_status) +
        " status=" + osqp_status +
        " status_val=" + std::to_string(status_val) +
        " iter=" + std::to_string(iterations));
  }

  // extract primal results
  // prime求导符号
  std::vector<double> solved_d;
  std::vector<double> solved_d_prime;
  std::vector<double> solved_d_pprime;
  solved_d.reserve(num_var);
  solved_d_prime.reserve(num_var);
  solved_d_pprime.reserve(num_var);
  for (int i = 0; i < num_var; ++i)
  {
    const double d = work->solution->x[i];
    const double d_prime = work->solution->x[i + num_var];
    const double d_pprime = work->solution->x[i + 2 * num_var];
    if (!std::isfinite(d) || !std::isfinite(d_prime) ||
        !std::isfinite(d_pprime) ||
        d < d_bounds[i].first - kStateBoundTolerance ||
        d > d_bounds[i].second + kStateBoundTolerance ||
        std::abs(d_prime) > kLateralDerivativeLimit + kStateBoundTolerance ||
        std::abs(d_pprime) > kLateralDerivativeLimit + kStateBoundTolerance)
    {
      cleanup_osqp();
      return RejectLateralSolution(
          "invalid OSQP solution at index " + std::to_string(i) +
          ": d=" + std::to_string(d) +
          " d'=" + std::to_string(d_prime) +
          " d''=" + std::to_string(d_pprime));
    }
    solved_d.push_back(d);
    solved_d_prime.push_back(d_prime);
    solved_d_pprime.push_back(d_pprime);
  }
  solved_d_prime.back() = 0.0;
  solved_d_pprime.back() = 0.0;

  opt_d_ = std::move(solved_d);
  opt_d_prime_ = std::move(solved_d_prime);
  opt_d_pprime_ = std::move(solved_d_pprime);

  // Cleanup
  cleanup_osqp();

  return true;
}

void LateralOSQPOptimizer::CalculateKernel(const std::vector<std::pair<double, double>> &d_bounds,
                                           std::vector<c_float> *P_data, std::vector<c_int> *P_indices,
                                           std::vector<c_int> *P_indptr)
{
  const int kNumParam = 3 * static_cast<int>(d_bounds.size());
  P_data->resize(kNumParam);
  P_indices->resize(kNumParam);
  P_indptr->resize(kNumParam + 1);

  for (int i = 0; i < kNumParam; ++i)
  {
    if (i < static_cast<int>(d_bounds.size()))
    {
      P_data->at(i) = 2.0 * Config_.FLAGS_weight_lateral_offset + 2.0 * Config_.FLAGS_weight_lateral_obstacle_distance;
    }
    else if (i < 2 * static_cast<int>(d_bounds.size()))
    {
      P_data->at(i) = 2.0 * Config_.FLAGS_weight_lateral_derivative;
    }
    else
    {
      P_data->at(i) = 2.0 * Config_.FLAGS_weight_lateral_second_order_derivative;
     // std::cout << "config:" <<  Config_.FLAGS_weight_lateral_second_order_derivative << std::endl;
    }
    P_indices->at(i) = i;
    P_indptr->at(i) = i;
  }
  P_indptr->at(kNumParam) = kNumParam;
  CHECK_EQ(P_data->size(), P_indices->size());
}

void LateralOSQPOptimizer::CHECK_EQ(int size1, int size2)
{
  if (size1 != size2)
  {
    ROS_INFO_STREAM("NO EQ");
  }
}

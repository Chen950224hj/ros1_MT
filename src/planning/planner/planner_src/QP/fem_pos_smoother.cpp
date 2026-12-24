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
#include "fem_pos_smoother.h"
//#include "fem_pos_deviation_ipopt_interface.h"
#include "fem_pos_deviation_osqp_interface.h"
#include "fem_pos_deviation_sqp_osqp_interface.h"
// #include "Configs.h"

//Param_Configs Config_;

FemPosDeviationSmoother::FemPosDeviationSmoother()
{
}

bool FemPosDeviationSmoother::Solve(const std::vector<std::pair<double, double>>& raw_point2d,
                                    const std::vector<double>& bounds, std::vector<double>* opt_x,
                                    std::vector<double>* opt_y)
{
 if (apply_curvature_constraint)
  // if (Config_.FLAGS_plan_mode)

  {
    if (use_sqp)
    // if (Config_.FLAGS_plan_mode)
    {
      std::cout << "use sqp " << std::endl;
      return SqpWithOsqp(raw_point2d, bounds, opt_x, opt_y);
    }
    else
    {
     // return NlpWithIpopt(raw_point2d, bounds, opt_x, opt_y);

    }
  }
  else
  {
    return QpWithOsqp(raw_point2d, bounds, opt_x, opt_y);
  }
  return true;
}

bool FemPosDeviationSmoother::QpWithOsqp(const std::vector<std::pair<double, double>>& raw_point2d,
                                         const std::vector<double>& bounds, std::vector<double>* opt_x,
                                         std::vector<double>* opt_y)
{
  if (opt_x == nullptr || opt_y == nullptr)
  {
    std::cout << "opt_x or opt_y is nullptr";
    return false;
  }

  FemPosDeviationOsqpInterface solver;

  double weight_fem_pos_deviation = 1.0e10;
  double weight_ref_deviation = 1.0;
  double weight_path_length = 1.0;

  
  // osqp settings
  int max_iter = 500;
  // time_limit set to be 0.0 meaning no time limit
  double time_limit = 0.0;
  bool verbose = false;
  bool scaled_termination = true;
  bool warm_start = true;

  solver.set_weight_fem_pos_deviation(weight_fem_pos_deviation);
  solver.set_weight_path_length(weight_path_length);
  solver.set_weight_ref_deviation(weight_ref_deviation);

  solver.set_max_iter(max_iter);
  solver.set_time_limit(time_limit);
  solver.set_verbose(verbose);
  solver.set_scaled_termination(scaled_termination);
  solver.set_warm_start(warm_start);

  solver.set_ref_points(raw_point2d);
  solver.set_bounds_around_refs(bounds);

  if (!solver.Solve())
  {
    return false;
  }

  *opt_x = solver.opt_x();
  *opt_y = solver.opt_y();
  return true;
}

bool FemPosDeviationSmoother::SqpWithOsqp(const std::vector<std::pair<double, double>>& raw_point2d,
                                          const std::vector<double>& bounds, std::vector<double>* opt_x,
                                          std::vector<double>* opt_y)
{
  // 确保输出参数不为nullptr
  if (opt_x == nullptr || opt_y == nullptr)
  {
    std::cout << "opt_x or opt_y is nullptr";
    return false; // 如果输出参数为nullptr，返回false
  }

  // 创建求解器对象
  FemPosDeviationSqpOsqpInterface solver;

  // 权重设置（主要影响优化目标函数的不同部分）
  double weight_fem_pos_deviation = 1.0e10; // 对 FEM 位置偏差的权重，较大表示重视此项
  double weight_ref_deviation = 1.0;         // 对参考点偏差的权重
  double weight_path_length = 1.0;           // 对路径长度的权重
  double weight_curvature_constraint_slack_var = 1.0e2; // 曲率约束的松弛变量权重，用于放宽约束

  // 曲率约束的最大值
  // tan(32°) / 5.275m，约等于 0.1185 1/m。
  double curvature_constraint = 0.1185;

  // 收敛容 tolerated，控制优化迭代的精度
  double sqp_ftol = 1e-4; // 精度容忍度
  double sqp_ctol = 1e-3; // 约束容忍度

  // 最大迭代次数
  int sqp_pen_max_iter = 10; // 非线性约束的最大迭代次数
  int sqp_sub_max_iter = 100; // 子问题的最大迭代次数

  // OSQP（Operator Splitting Quadratic Program）求解器的设置
  int max_iter = 500; // 最大迭代次数
  double time_limit = 0.0; // 设置为0.0表示没有时间限制
  bool verbose = false; // 设置为false以禁止详细输出
  bool scaled_termination = true; // 使用缩放终止条件
  bool warm_start = true; // 使用热启动功能（如果可用）

  // 设置求解器的各项参数
  solver.set_weight_fem_pos_deviation(weight_fem_pos_deviation);
  solver.set_weight_path_length(weight_path_length);
  solver.set_weight_ref_deviation(weight_ref_deviation);
  solver.set_weight_curvature_constraint_slack_var(weight_curvature_constraint_slack_var);

  // 设置曲率约束
  // 这里将约束条件传递给求解器，以确保求解过程中路径曲率不超过指定阈值
  solver.set_curvature_constraint(curvature_constraint);

  // 设置 SQP 相关的迭代参数
  solver.set_sqp_sub_max_iter(sqp_sub_max_iter);
  solver.set_sqp_ftol(sqp_ftol);
  solver.set_sqp_pen_max_iter(sqp_pen_max_iter);
  solver.set_sqp_ctol(sqp_ctol);

  // 设置 OSQP 求解器的参数
  solver.set_max_iter(max_iter);
  solver.set_time_limit(time_limit);
  solver.set_verbose(verbose);
  solver.set_scaled_termination(scaled_termination);
  solver.set_warm_start(warm_start);

  // 输入原始点和边界
  solver.set_ref_points(raw_point2d); // 设置参考2D点
  solver.set_bounds_around_refs(bounds); // 设置参考点周围的边界

  // 求解优化问题
  if (!solver.Solve())
  {
    return false; // 若求解失败，返回false
  }

  // 获取优化后的结果
  std::vector<std::pair<double, double>> opt_xy = solver.opt_xy();

  // 将优化结果赋值给输出参数，可能需要统一输出数据结构
  opt_x->resize(opt_xy.size());
  opt_y->resize(opt_xy.size());
  for (size_t i = 0; i < opt_xy.size(); ++i)
  {
    (*opt_x)[i] = opt_xy[i].first;  // 设置优化后的x值
    (*opt_y)[i] = opt_xy[i].second; // 设置优化后的y值
  }
  
  return true; // 优化成功，返回true
}


// bool FemPosDeviationSmoother::NlpWithIpopt(const std::vector<std::pair<double, double>>& raw_point2d,
//                                            const std::vector<double>& bounds, std::vector<double>* opt_x,
//                                            std::vector<double>* opt_y)
// {
//   if (opt_x == nullptr || opt_y == nullptr)
//   {
//     std::cout << "opt_x or opt_y is nullptr";
//     return false;
//   }

//   double weight_fem_pos_deviation = 1.0e10;
//   double weight_ref_deviation = 1.0;
//   double weight_path_length = 1.0;
//   double weight_curvature_constraint_slack_var = 1.0e2;
//   double curvature_constraint = 0.2;
//   // ipopt settings
//   int print_level = 0;
//   int max_num_of_iterations = 500;
//   int acceptable_num_of_iterations = 15;
//   double tol = 1e-8;
//   double acceptable_tol = 1e-1;

//   FemPosDeviationIpoptInterface* smoother = new FemPosDeviationIpoptInterface(raw_point2d, bounds);

//   smoother->set_weight_fem_pos_deviation(weight_fem_pos_deviation);
//   smoother->set_weight_path_length(weight_path_length);
//   smoother->set_weight_ref_deviation(weight_ref_deviation);
//   smoother->set_weight_curvature_constraint_slack_var(weight_curvature_constraint_slack_var);
//   smoother->set_curvature_constraint(curvature_constraint);

//   Ipopt::SmartPtr<Ipopt::TNLP> problem = smoother;

//   // Create an instance of the IpoptApplication
//   Ipopt::SmartPtr<Ipopt::IpoptApplication> app = IpoptApplicationFactory();

//   app->Options()->SetIntegerValue("print_level", static_cast<int>(print_level));
//   app->Options()->SetIntegerValue("max_iter", static_cast<int>(max_num_of_iterations));
//   app->Options()->SetIntegerValue("acceptable_iter", static_cast<int>(acceptable_num_of_iterations));
//   app->Options()->SetNumericValue("tol", tol);
//   app->Options()->SetNumericValue("acceptable_tol", acceptable_tol);

//   Ipopt::ApplicationReturnStatus status = app->Initialize();
//   if (status != Ipopt::Solve_Succeeded)
//   {
//     std::cout << "*** Error during initialization!";
//     return false;
//   }

//   status = app->OptimizeTNLP(problem);

//   if (status == Ipopt::Solve_Succeeded || status == Ipopt::Solved_To_Acceptable_Level)
//   {
//     // Retrieve some statistics about the solve
//     Ipopt::Index iter_count = app->Statistics()->IterationCount();
//     std::cout << "*** The problem solved in " << iter_count << " iterations!";
//   }
//   else
//   {
//     std::cout << "Solver fails with return code: " << static_cast<int>(status);
//     return false;
//   }
//   smoother->get_optimization_results(opt_x, opt_y);
//   return true;
// }

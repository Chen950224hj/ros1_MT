#include "smooth.h"

namespace SmoothMethod
{

  VectorVec4d Smoother::smoothPath(const VectorVec4d &raw_path,
                                   bool is_forward,
                                   double alpha, // 原始路径保真权重
                                   double beta,  // 平滑权重
                                   int max_iter)
  {
    if (raw_path.size() < 2)
      return raw_path;

    // 拷贝 x, y 到独立数组（便于优化）
    std::vector<double> x(raw_path.size());
    std::vector<double> y(raw_path.size());
    for (size_t i = 0; i < raw_path.size(); ++i)
    {
      x[i] = raw_path[i].x();
      y[i] = raw_path[i].y();
    }

    // 固定首尾点（通常需要）
    const double start_x = x.front(), start_y = y.front();
    const double end_x = x.back(), end_y = y.back();

    // 迭代优化
    for (int iter = 0; iter < max_iter; ++iter)
    {
      for (size_t i = 1; i < x.size() - 1; ++i)
      {
        // 梯度下降更新：保真项 + 平滑项（二阶差分）
        double dx = alpha * (raw_path[i].x() - x[i]) + beta * (x[i - 1] - 2 * x[i] + x[i + 1]);
        double dy = alpha * (raw_path[i].y() - y[i]) + beta * (y[i - 1] - 2 * y[i] + y[i + 1]);

        x[i] += dx;
        y[i] += dy;
      }
      // 锁定端点
      x[0] = start_x;
      y[0] = start_y;
      x.back() = end_x;
      y.back() = end_y;
    }

    // 构造结果：x, y 平滑，theta 重新计算，其余保留
    VectorVec4d smoothed = raw_path;
    for (size_t i = 0; i < smoothed.size(); ++i)
    {
      smoothed[i].x() = x[i];
      smoothed[i].y() = y[i];
      smoothed[i].w() = 0;

      // 重新计算 heading (theta)
      double theta;
      if (i == 0)
      {
        // 第一点：用前向差分
        theta = std::atan2(y[1] - y[0], x[1] - x[0]);
      }
      else if (i == smoothed.size() - 1)
      {
        // 最后一点：用后向差分
        theta = std::atan2(y[i] - y[i - 1], x[i] - x[i - 1]);
      }
      else
      {
        // 中间点：用中心差分（更平滑）
        theta = std::atan2(y[i + 1] - y[i - 1], x[i + 1] - x[i - 1]);
      }
      smoothed[i].z() = theta; // 假设第2维是theta
      // 第3维（如kappa）可选：留空或后续计算
      if (!is_forward)
      {
        smoothed[i].z() = (theta + 3.14159);
      }
    }

    return smoothed;
  }
} // namespace SmoothMethod

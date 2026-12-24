#include "smooth_speed_profile.h"

namespace zpollo
{
  namespace planning
  {

    std::vector<double> SmoothSpeedProfile::Generate(
        const SpeedConfig &config,
        const std::vector<double> &s,
        const std::vector<double> &kappas,
        const std::vector<double> &dkappas)
    {
      if (s.empty())
        return {};
      config_ = config;
      size_t N = s.size();
      std::vector<double> v_max(N);
      std::vector<double> v_forward(N);
      std::vector<double> v_backward(N);
      std::vector<double> v_profile(N);
      // 曲率限速锚点从 SpeedConfig 取（默认值与旧写死一致，可 yaml 化调参）
      double curvature_r_min = config_.curvature_r_min;  // m，最小转弯半径锚点
      double curvature_r_max = config_.curvature_r_max;  // m，最大转弯半径锚点
      double curvature_v_min = config_.curvature_v_min;  // m/s，R = r_min 时的限速
      double curvature_v_max = config_.curvature_v_max;  // m/s，R = r_max 时的限速


      // Step 1: 计算各点的物理+道路速度上限
      for (size_t i = 0; i < N; ++i)
      {

        double k = std::abs(kappas[i]);
        double dkappa = std::abs(dkappas[i]);

        double v1 = config_.road_speed_limit;
        // 1. 横摆角速度约束
        double v2 = std::numeric_limits<double>::max();
        if (k > config_.kappa_threshold)
        {
          const double r = 1.0 / k;
          if (r <= curvature_r_min)
          {
            v2 = curvature_v_min;
          }
          else if (r <= curvature_r_max)
          {
            const double ratio =
                (r - curvature_r_min) /
                (curvature_r_max - curvature_r_min);
            v2 = curvature_v_min +
                 ratio * (curvature_v_max - curvature_v_min);
          }
          // r > curvature_r_max：不限速，v2 保持最大值
        }
        v_max[i] = std::min(v1, v2);
        v_max[i] = std::max(0.01, v_max[i]); // 避免除零
      }

      // Step 2: Forward pass — 从起点加速
      v_forward[0] = config_.v_start;
      for (size_t i = 1; i < N; ++i)
      {
        double ds = s[i] - s[i - 1];
        if (ds <= 0)
        {
          v_forward[i] = v_forward[i - 1];
          continue;
        }
        // v^2 = v0^2 + 2*a*ds
        double v_from_acc = std::sqrt(v_forward[i - 1] * v_forward[i - 1] + 2.0 * config_.a_max * ds);
        v_forward[i] = std::min(v_max[i], v_from_acc);
      }

      // Step 3: Backward pass — 从终点减速
      v_backward[N - 1] = config_.v_end;
      for (size_t i = N - 1; i > 0; --i)
      {
        double ds = s[i] - s[i - 1];
        if (ds <= 0)
        {
          v_backward[i - 1] = v_backward[i];
          continue;
        }
        double v_from_dec = std::sqrt(v_backward[i] * v_backward[i] - 2.0 * config_.a_min * ds);
        // 注意：a_min 是负值，所以 -2*a_min*ds 是正的
        v_backward[i - 1] = std::min(v_max[i - 1], v_from_dec);
      }

      // Step 4: 取 forward 和 backward 的较小值（确保双向可行）
      for (size_t i = 0; i < N; ++i)
      {
        v_profile[i] = std::min(v_forward[i], v_backward[i]);
      }

      return v_profile;
    }

  }
}

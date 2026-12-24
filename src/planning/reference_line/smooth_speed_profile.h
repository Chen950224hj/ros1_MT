#pragma

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <vector>

// struct ReferencePoint {
//   double s;  // 弧长
//   double x, y;
//   double kappa;
// };

namespace zpollo {
namespace planning {

struct SpeedConfig {
  double v_start = 0.2;  // 起点速度 (m/s)
  double v_end = 0.0;     // 终点速度 (m/s)
  double a_max = 0.1;     // 最大加速度 (m/s^2)
  double a_min = -0.05;    // 最大减速度 (负值，m/s^2)
  double road_speed_limit = 2.8;
  // double mu = 0.5;
  // double g = 9.81;
  double kappa_threshold = 1e-4;
  double dkappa_threshold = 1e-6;
  double w = 0.3;              // 最大横摆角速度 (rad/s)
  // 曲率限速锚点（线性插值）：
  double curvature_r_min = 10.0;       // 半径 ≤ 该值 → 限 curvature_v_min (m)
  double curvature_r_max = 60.0;       // 半径 ≥ 该值 → 不再因曲率限速 (m)
  double curvature_v_min = 5.0 / 3.6;  // 最小半径锚点处限速 (m/s, 默认 5 km/h)
  double curvature_v_max = 10.0 / 3.6; // 最大半径锚点处限速 (m/s, 默认 10 km/h)
};


class SmoothSpeedProfile {
  public:
    // explicit SmoothSpeedProfile(const SpeedConfig& config) : config_(config) {}
    SmoothSpeedProfile() = default;

    // 主入口：生成平滑速度剖面 v(s)
    std::vector<double> Generate(const SpeedConfig& config,
                                 const std::vector<double>& s,
                                 const std::vector<double>& kappas,
                                 const std::vector<double>& dkappas);

  private:
    SpeedConfig config_;
};

}
}

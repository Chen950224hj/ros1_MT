#include "cartesian_frenet_conversion.h"
#include "math_utils.h"
#include <cmath>

void CartesianFrenetConverter::cartesian_to_frenet(const double rs, const double rx, const double ry,
                                                   const double rtheta, const double rkappa, const double rdkappa,
                                                   const double x, const double y, const double v, const double a,
                                                   const double theta, const double kappa,
                                                   std::array<double, 3>* const ptr_s_condition,
                                                   std::array<double, 3>* const ptr_d_condition)
{
  const double dx = x - rx;
  const double dy = y - ry;

  const double cos_theta_r = std::cos(rtheta);
  const double sin_theta_r = std::sin(rtheta);

  // l 取相对匹配点切线的垂直距离（左正右负），不再用"到匹配点的弦长"：
  // 匹配点被钳到参考线端点时，弦长会把纵向分量混进 l；线内时残差垂直于切线，
  // cross 与弦长等值，行为不变。
  const double cross_rd_nd = cos_theta_r * dy - sin_theta_r * dx;
  ptr_d_condition->at(0) = cross_rd_nd;

  const double delta_theta = theta - rtheta;
  const double tan_delta_theta = std::tan(delta_theta);
  const double cos_delta_theta = std::cos(delta_theta);

  const double one_minus_kappa_r_d = 1 - rkappa * ptr_d_condition->at(0);
  ptr_d_condition->at(1) = one_minus_kappa_r_d * tan_delta_theta;

  const double kappa_r_d_prime = rdkappa * ptr_d_condition->at(0) + rkappa * ptr_d_condition->at(1);

  ptr_d_condition->at(2) =
      -kappa_r_d_prime * tan_delta_theta + one_minus_kappa_r_d / cos_delta_theta / cos_delta_theta *
                                               (kappa * one_minus_kappa_r_d / cos_delta_theta - rkappa);

  ptr_s_condition->at(0) = rs + (sin_theta_r * dy + cos_theta_r * dx);
  // 纵向 s 取真实位置：匹配点被钳到参考线首/末点时沿切线外推
  // （起点之前为负 / 终点之后超出线尾），goal_dis、停距等下游才能反映真实距离。
  // 线内时残差垂直于切线，切线投影 ≈ 0，与 rs 等值，行为不变。

  ptr_s_condition->at(1) = v * cos_delta_theta / one_minus_kappa_r_d;

  const double delta_theta_prime = one_minus_kappa_r_d / cos_delta_theta * kappa - rkappa;
  ptr_s_condition->at(2) = (a * cos_delta_theta - ptr_s_condition->at(1) * ptr_s_condition->at(1) *
                                                      (ptr_d_condition->at(1) * delta_theta_prime - kappa_r_d_prime)) /
                           one_minus_kappa_r_d;
}

void CartesianFrenetConverter::cartesian_to_frenet(const double rs, const double rx, const double ry,
                                                   const double rtheta, const double x, const double y, double* ptr_s,
                                                   double* ptr_d)
{
  const double dx = x - rx;
  const double dy = y - ry;

  const double cos_theta_r = std::cos(rtheta);
  const double sin_theta_r = std::sin(rtheta);

  // 与 GetPathFrenetCoordinate 端点外推语义一致：l 取切线垂直距离，
  // s = rs + 切线方向投影（匹配点被钳到端点时 s 可超出参考线首尾）。
  const double cross_rd_nd = cos_theta_r * dy - sin_theta_r * dx;
  *ptr_d = cross_rd_nd;
  *ptr_s = rs + (sin_theta_r * dy + cos_theta_r * dx);
  return;
}

void CartesianFrenetConverter::frenet_to_cartesian(const double rs, const double rx, const double ry,
                                                   const double rtheta, const double rkappa, const double rdkappa,
                                                   const std::array<double, 3>& s_condition,
                                                   const std::array<double, 3>& d_condition, double* const ptr_x,
                                                   double* const ptr_y, double* const ptr_theta,
                                                   double* const ptr_kappa, double* const ptr_v, double* const ptr_a)
{
  // if (std::abs(rs - s_condition[0]) < 1.0e-6)
  // {
  //   std::cout << "The reference point s and s_condition[0] don't match" << std::endl;
  // }

  const double cos_theta_r = std::cos(rtheta);
  const double sin_theta_r = std::sin(rtheta);

  *ptr_x = rx - sin_theta_r * d_condition[0];
  *ptr_y = ry + cos_theta_r * d_condition[0];

  const double one_minus_kappa_r_d = 1 - rkappa * d_condition[0];

  const double tan_delta_theta = d_condition[1] / one_minus_kappa_r_d;
  const double delta_theta = std::atan2(d_condition[1], one_minus_kappa_r_d);
  const double cos_delta_theta = std::cos(delta_theta);

  *ptr_theta = common::math::NormalizeAngle(delta_theta + rtheta);

  const double kappa_r_d_prime = rdkappa * d_condition[0] + rkappa * d_condition[1];
  *ptr_kappa = (((d_condition[2] + kappa_r_d_prime * tan_delta_theta) * cos_delta_theta * cos_delta_theta) /
                    (one_minus_kappa_r_d) +
                rkappa) *
               cos_delta_theta / (one_minus_kappa_r_d);

  const double d_dot = d_condition[1] * s_condition[1];
  *ptr_v = std::sqrt(one_minus_kappa_r_d * one_minus_kappa_r_d * s_condition[1] * s_condition[1] + d_dot * d_dot);

  const double delta_theta_prime = one_minus_kappa_r_d / cos_delta_theta * (*ptr_kappa) - rkappa;

  *ptr_a = s_condition[2] * one_minus_kappa_r_d / cos_delta_theta +
           s_condition[1] * s_condition[1] / cos_delta_theta * (d_condition[1] * delta_theta_prime - kappa_r_d_prime);
}

double CartesianFrenetConverter::CalculateTheta(const double rtheta, const double rkappa, const double l,
                                                const double dl)
{
  return common::math::NormalizeAngle(rtheta + std::atan2(dl, 1 - l * rkappa));
}

double CartesianFrenetConverter::CalculateKappa(const double rkappa, const double rdkappa, const double l,
                                                const double dl, const double ddl)
{
  double denominator = (dl * dl + (1 - l * rkappa) * (1 - l * rkappa));
  if (std::fabs(denominator) < 1e-8)
  {
    return 0.0;
  }
  denominator = std::pow(denominator, 1.5);
  const double numerator = rkappa + ddl - 2 * l * rkappa * rkappa - l * ddl * rkappa +
                           l * l * rkappa * rkappa * rkappa + l * dl * rdkappa + 2 * dl * dl * rkappa;
  return numerator / denominator;
}

Vec2d CartesianFrenetConverter::CalculateCartesianPoint(const double rtheta, const Vec2d& rpoint, const double l)
{
  const double x = rpoint.x() - l * std::sin(rtheta);
  const double y = rpoint.y() + l * std::cos(rtheta);
  return Vec2d(x, y);
}

double CartesianFrenetConverter::CalculateLateralDerivative(const double rtheta, const double theta, const double l,
                                                            const double rkappa)
{
  return (1 - rkappa * l) * std::tan(theta - rtheta);
}

double CartesianFrenetConverter::CalculateSecondOrderLateralDerivative(const double rtheta, const double theta,
                                                                       const double rkappa, const double kappa,
                                                                       const double rdkappa, const double l)
{
  const double dl = CalculateLateralDerivative(rtheta, theta, l, rkappa);
  const double theta_diff = theta - rtheta;
  const double cos_theta_diff = std::cos(theta_diff);
  const double res =
      -(rdkappa * l + rkappa * dl) * std::tan(theta - rtheta) +
      (1 - rkappa * l) / (cos_theta_diff * cos_theta_diff) * (kappa * (1 - rkappa * l) / cos_theta_diff - rkappa);
  if (std::isinf(res))
  {
    std::cout << "result is inf when calculate second order lateral "
                 "derivative. input values are rtheta:"
              << rtheta << " theta: " << theta << ", rkappa: " << rkappa << ", kappa: " << kappa
              << ", rdkappa: " << rdkappa << ", l: " << l << std::endl;
  }
  return res;
}

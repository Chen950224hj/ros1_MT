#pragma once


namespace zoomlion_planning {
struct Control {
  double delta_s;

  double kappa;

  double sigma;
};

struct State {
  double x;

  double y;

  double theta;

  double kappa;

  //方向（-1，0，1）
  double d;

  State() = default;

  State(double x, double y, double theta, double kappa, double d)
      : x(x), y(y), theta(theta), kappa(kappa), d(d) {}
};
}
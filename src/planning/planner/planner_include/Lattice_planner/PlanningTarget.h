#ifndef PLANNINGTARGET_H
#define PLANNINGTARGET_H
#include <vector>
#include <iostream>
class PlanningTarget
{
public:
  PlanningTarget() = default;
  PlanningTarget(const double speed, const double stop_point, const std::vector<double> &reference_s);
  ~PlanningTarget();
  double cruise_speed() const;
  void set_cruise_speed (const double speed) ;
  bool has_stop_point() const;
  void set_stop_point(bool stop ,  double stop_s);
  double stop_point() const;
  bool enable_detour() const;
  void set_enable_detour(bool enable);

void set_accumulated_s(const std::vector<double> &reference_s);


private:
  std::vector<double> reference_s_;
  double speed_;
  double stop_point_;
  bool has;
  bool has_detour = false;
};
#endif
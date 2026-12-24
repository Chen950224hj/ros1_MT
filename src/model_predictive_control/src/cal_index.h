#ifndef CAL_INDEX_H
#define CAL_INDEX_H
#include <cmath>
#include <vector>
#include "control_data.h"
#include "vehicle_plan/TrajectoryPoint.h"

class cal_index
{
public:
    int Cal_index(const std::vector<vehicle_plan::TrajectoryPoint>& traj_points,double x,double y,double yaw,double v);
};


#endif // CAL_INDEX_H

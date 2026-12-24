#pragma once

#include "Obstacle.h"
#include "Obstacle/obs_math.h"
#include "common/TrajectoryPoint.h"
#include <fstream>
#include <iostream>
#include <sys/stat.h>  
#include <iomanip>  

class PathDetection
{
public:
    explicit PathDetection(const std::vector<common::TrajectoryPoint> &path,
                           const double width, const double rear_to_back,
                           const double rear_to_front, const double min_speed,
                           const double max_speed);

    ~PathDetection() = default;

    bool checkPathConflict(const  std::vector<Obstacle> &obstacles,
                           double time_interval) const;

private:
    std::vector<std::pair<double, double>> calculateArrivalTimes(
        const std::vector<common::TrajectoryPoint> &path,
        double time_interval) const;

private:
    std::vector<common::TrajectoryPoint> ego_path_;
    double ego_width_;
    double ego_rear_to_back_;
    double ego_rear_to_front_;
    double min_speed_;
    double max_speed_;
};
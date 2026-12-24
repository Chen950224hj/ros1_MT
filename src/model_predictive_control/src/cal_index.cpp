#include "cal_index.h"
#include "ros/ros.h"
#include <cmath>
#include <iostream>
#include<math.h>
//int cal_index::Cal_index(const std::vector<Point>& traj_points,double x,double y,double yaw,double v)
int cal_index::Cal_index(const std::vector<vehicle_plan::TrajectoryPoint>& traj_points,double x,double y,double yaw,double v)

{
    double min_dis = std::numeric_limits<double>::max();
    int max_index = traj_points.size();
    int ind = max_index - 1;
    int count = 0;
    //forward_index = static_cast<int>(std::round(v*T/0.2));
    //std::cout << "max_index:" << std::endl << max_index << std::endl;
    if(max_index == 0){
        ind =0;
    }
    for (int i = 0; i < max_index; i++) {
        // 航向匹配
        double deltax = traj_points[i].x - x;
        double deltay = traj_points[i].y - y;
        double tyaw = traj_points[i].yaw;
        double sum = deltax * cos(tyaw) + deltay * sin(tyaw);
        double traj_v = traj_points[i].speed;
        if (sum * traj_v < 0.0) continue;
        // 计算距离当前点的距离
        count++;
        double dis = (traj_points[i].x - x) * (traj_points[i].x - x) +
                                (traj_points[i].y - y) * (traj_points[i].y - y);
        if (dis < min_dis) {
            ind = i;
            min_dis = dis;
        }
        //std::cout << "ind:" << std::endl << ind << std::endl;
        //std::cout << "min_dis:" << std::endl << min_dis << std::endl;
        //std::cout << "dis:" << std::endl << dis << std::endl;
    }
    if(count == 0){
        std::cout << "index overflow" << std::endl;
    }
    //std::cout << "ind_out:" << std::endl << ind << std::endl;
    return ind;
}


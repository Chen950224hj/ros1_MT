#pragma once
// #ifndef PLANNER_H
// #define PLANNER_H
/**
 * @file planner.h
 * @brief 定义一个规划器基类。
 * @author syh
 * @date 2024-11-20
 * @version 1.0
 */


#include <vector>
// #include <nav_msgs/OccupancyGrid.h>
// #include "gpscom/Gpscom.h"
#include <queue>
#include <memory>




namespace zpollo
{
    namespace  PathPlan
    {
        // struct Point
        // {
        //     double x;         // x坐标
        //     double y;         // y坐标
        //     Point(double x = 0.0, double y = 0.0) : x(x), y(y) {}
        // };

        struct Point
        {
            double x;         // x坐标
            double y;         // y坐标
            double heading;         //航向角
            double curvature;
            Point(double x = 0.0, double y = 0.0, double heading = 0.0, double curvature = 0.0) 
                : x(x), y(y), heading(heading), curvature(curvature){}
            
        };
        

        struct TrajectoryPoint
        {
            Point point;
            double v;  // 速度
            double acc; // 加速度
            // double time;      // 时间

            TrajectoryPoint(const Point& point = Point(), double v = 0.0, double acc= 0.0)
                : point(point), v(v), acc(acc){}
        };

        // struct CompareCost {
        //     bool operator()(const std::pair<double, std::vector<Point>>& a, const std::pair<double, std::vector<Point>>& b) const {
        //         return a.first > b.first; // 比较代价值
        //     }
        // };

        struct PathState {
            std::vector<Point> path;
            double cost;
            double length;
            double max_curvature;
            Point end_point;
            int type;

            // 重载大于运算符，使 priority_queue 成为最小堆
            bool operator>(const PathState& other) const {
                return cost > other.cost;
            }
        };

        using PathQueue = std::priority_queue<PathState, std::vector<PathState>, std::greater<>>;

        // using PathQueue = std::priority_queue<std::pair<double, std::vector<Point>>, std::vector<std::pair<double, std::vector<Point>>>, CompareCost> ;
        // struct Trajectory
        // {
        //     std::vector<TrajectoryPoint> trajectory;

        // };

        // struct Path
        // {
        //     std::vector<Point> path;
        //     double curvature;
        // };
        

        class Planner{
        public:
            explicit Planner() : length_(0.0), cost_(0.0), max_curvature_(0.0) {};
            virtual ~Planner() = default;
            
             double getPathCost() const{
                return cost_;
            }                  //计算路径代价函数
            double  getPathLength()const{
                return length_;
            }                //计算路径长度

            double  getMaxCurvature() const{
                return max_curvature_;
            }                 //计算路径路径最大曲率

            // virtual bool plan(const nav_msgs::OccupancyGrid& msg,  
            //     const ::Gpscom& gps, Trajectory& tra_path) = 0;
            // virtual bool trajPlan(const std::vector<PathPlan::Point>& reference, std::vector<PathPlan::TrajectoryPoint>& trajectory) = 0;
            virtual bool pathPlan(const std::vector<PathPlan::Point>& reference) = 0;

        protected:
            double length_;                          //路径长度
            double cost_;                                //路径代价值
            double max_curvature_;               //路径最大曲率
            
            
        };
    
        

    } // namespace PathPlan
    
    
} // namespace zpollo
// #endif

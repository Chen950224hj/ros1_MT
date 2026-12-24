#pragma once

// #include <ros/time.h>
#include <cmath>
#include <vector>
#include "../../planner/planner_include/common/vec2d.h"
#include <algorithm>
// #include "common/VehiclePose.h"

// namespace common {
// // ✅ 正确的前置声明
// template <class ContainerAllocator> struct VehiclePose_;
// typedef VehiclePose_<std::allocator<void> > VehiclePose;
// }

struct PPose
{
    double x; // 坐标点x坐标
    double y; // 坐标点y坐标
    double heading;
    PPose(double _x, double _y, double _heading) : x(_x), y(_y), heading(_heading) {};
    PPose() : x(0), y(0), heading(0) {};
    PPose(const PPose &other) : x(other.x), y(other.y), heading(other.heading) {};
    const PPose operator=(const PPose &p)
    {
        x = p.x;
        y = p.y;
        heading = p.heading;
        return *this;
    }
    bool operator==(const PPose &p)
    {
        return (std::abs(x - p.x) < 0.0001 && std::abs(y - p.y) < 0.0001 && std::abs(heading - p.heading) < 0.0001);
    }
};

namespace Math
{

    class GeometricMethod
    {
    public:
        GeometricMethod() = delete;

        static PPose calCenterPoint(const double rear_x, const double rear_y, const double heading,
                                    const double L, const double front_to_rear, const bool is_forword = true);

        // static void CalculateCarBoundaryPoint(double car_length, double car_width, PPose &center,
        //                                       PPose &front_left, PPose &back_left, PPose &back_right,
        //                                       PPose &front_right);

        // 基于中心点生成车辆轮廓（返回 Vec2d 向量）
        static std::vector<Vec2d> calVehicleBox(const double car_length, const double car_width,
                                                const PPose& center);

        // 基于后轴中心生成车辆轮廓
        static std::vector<Vec2d> calVehicleBox(const PPose& vehicle_point,
                                                const double rear_to_back, const double rear_to_front, const double width);

        // 检测两个矩形轮廓是否碰撞
        static bool checkBoxCollision(const std::vector<Vec2d>& outline1,
                                    const std::vector<Vec2d>& outline2);

        // 点到点距离
        static double distanceBetweenPoints(const PPose& point1, const PPose& point2);

        static bool isPointInPolygon(const PPose &point, const std::vector<Vec2d> &polygon);

        static double normalizeYawToRadian(double yaw);
    
        
    };

    class CoordinateMethod
    {

    public:
        CoordinateMethod() = delete;

        static PPose vehicle2Cartesian(const PPose &cur_pose, const PPose &v_pose);

        static PPose cartesian2Vehicle(const PPose &cur_pose, const PPose &global_pose);
    };

}
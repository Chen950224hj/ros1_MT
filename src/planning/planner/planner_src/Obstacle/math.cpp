#include "Obstacle/obs_math.h"

namespace Math
{

    PPose GeometricMethod::calCenterPoint(const double rear_x, const double rear_y, const double heading,
                                         const double L, const double back_to_rear, const bool is_forward)
    {

        PPose center_v(L / 2 - back_to_rear, 0, 0);
        //后退则back_to_rear代表后轴中心到车头的距离
        if(!is_forward){
            center_v.x = back_to_rear - L / 2;
        }
        PPose cur_pose(rear_x, rear_y, heading);
        PPose center_pose = CoordinateMethod::vehicle2Cartesian(cur_pose, center_v);
        return center_pose;
    }


    //  PPose GeometricMethod::calCenterPoint(const double rear_x, const double rear_y, const double heading,
    //                                      const double L, const double back_to_rear)
    // {
    //     PPose center_v(L / 2 - back_to_rear, 0, 0);
    //     PPose cur_pose(rear_x, rear_y, heading);
    //     PPose center_pose = CoordinateMethod::vehicle2Cartesian(cur_pose, center_v);
    //     return center_pose;
    // }

    std::vector<Vec2d> GeometricMethod::calVehicleBox(const double car_length, const double car_width,
                                                  const PPose& center)
{
    std::vector<Vec2d> vehicle_corners;
    const double dx1 = cos(center.heading) * car_length / 2.0;
    const double dy1 = sin(center.heading) * car_length / 2.0;
    const double dx2 = sin(center.heading) * car_width / 2.0;
    const double dy2 = -cos(center.heading) * car_width / 2.0;

    vehicle_corners.emplace_back(center.x + dx1 + dx2, center.y + dy1 + dy2); // FL
    vehicle_corners.emplace_back(center.x + dx1 - dx2, center.y + dy1 - dy2); // FR
    vehicle_corners.emplace_back(center.x - dx1 - dx2, center.y - dy1 - dy2); // BR
    vehicle_corners.emplace_back(center.x - dx1 + dx2, center.y - dy1 + dy2); // BL

    return vehicle_corners;
}

std::vector<Vec2d> GeometricMethod::calVehicleBox(const PPose& vehicle_point,
                                                  const double rear_to_back, const double rear_to_front, const double width)
{
    std::vector<Vec2d> outline(4);
    double theta = vehicle_point.heading;
    double half_width = width / 2.0;
    outline[0].set_x( vehicle_point.x - rear_to_back * cos(theta) - half_width * sin(theta));
    outline[0].set_y( vehicle_point.y - rear_to_back * sin(theta) + half_width * cos(theta));

    outline[1].set_x(  vehicle_point.x - rear_to_back * cos(theta) + half_width * sin(theta));
    outline[1].set_y( vehicle_point.y - rear_to_back * sin(theta) - half_width * cos(theta));

    outline[2].set_x( vehicle_point.x + rear_to_front * cos(theta) + half_width * sin(theta));
    outline[2].set_y( vehicle_point.y + rear_to_front * sin(theta) - half_width * cos(theta));

    outline[3].set_x( vehicle_point.x + rear_to_front * cos(theta) - half_width * sin(theta));
    outline[3].set_y( vehicle_point.y + rear_to_front * sin(theta) + half_width * cos(theta));


    return outline;
}

// bool GeometricMethod::checkBoxCollision(const std::vector<Vec2d>& outline1,
//                                         const std::vector<Vec2d>& outline2)
// {
//     // 提取 bounding box
//     auto [min1_x, max1_x] = std::minmax({outline1[0].x(), outline1[1].x(), outline1[2].x(), outline1[3].x()});
//     auto [min1_y, max1_y] = std::minmax({outline1[0].y(), outline1[1].y(), outline1[2].y(), outline1[3].y()});

//     auto [min2_x, max2_x] = std::minmax({outline2[0].x(), outline2[1].x(), outline2[2].x(), outline2[3].x()});
//     auto [min2_y, max2_y] = std::minmax({outline2[0].y(), outline2[1].y(), outline2[2].y(), outline2[3].y()});

//     return !(max1_x < min2_x || min1_x > max2_x || max1_y < min2_y || min1_y > max2_y);
// }

bool GeometricMethod::checkBoxCollision(const std::vector<Vec2d>& outline1,
                                        const std::vector<Vec2d>& outline2)
{
    // 提取 outline1 的 x 和 y 坐标
    std::vector<double> x1_coords = {outline1[0].x(), outline1[1].x(), outline1[2].x(), outline1[3].x()};
    std::vector<double> y1_coords = {outline1[0].y(), outline1[1].y(), outline1[2].y(), outline1[3].y()};

    double min1_x = *std::min_element(x1_coords.begin(), x1_coords.end());
    double max1_x = *std::max_element(x1_coords.begin(), x1_coords.end());
    double min1_y = *std::min_element(y1_coords.begin(), y1_coords.end());
    double max1_y = *std::max_element(y1_coords.begin(), y1_coords.end());

    // 提取 outline2 的 x 和 y 坐标
    std::vector<double> x2_coords = {outline2[0].x(), outline2[1].x(), outline2[2].x(), outline2[3].x()};
    std::vector<double> y2_coords = {outline2[0].y(), outline2[1].y(), outline2[2].y(), outline2[3].y()};

    double min2_x = *std::min_element(x2_coords.begin(), x2_coords.end());
    double max2_x = *std::max_element(x2_coords.begin(), x2_coords.end());
    double min2_y = *std::min_element(y2_coords.begin(), y2_coords.end());
    double max2_y = *std::max_element(y2_coords.begin(), y2_coords.end());

    // 检查是否无重叠（无碰撞）
    if (max1_x < min2_x || max2_x < min1_x) return false; // x 方向无重叠
    if (max1_y < min2_y || max2_y < min1_y) return false; // y 方向无重叠

    return true; // 有重叠，发生碰撞
}

double GeometricMethod::distanceBetweenPoints(const PPose& point1, const PPose& point2)
{
    double dx = point2.x - point1.x;
    double dy = point2.y - point1.y;
    return std::sqrt(dx * dx + dy * dy);
}

double GeometricMethod::normalizeYawToRadian(double yaw)
{
    double radian = yaw * M_PI / 180.0;
    while (radian > M_PI)
    {
        radian -= 2 * M_PI;
    }
    while (radian < -M_PI)
    {
        radian += 2 * M_PI;
    }
    return radian;
}

    // void GeometricMethod::CalculateCarBoundaryPoint(double car_length, double car_width, PPose &center,
    //                                                PPose &front_left, PPose &back_left, PPose &back_right,
    //                                                PPose &front_right)
    // {
    //     // 角度为负值，错误输入，返回
    //     if (center.heading < 0)
    //         return;
    //     // double X1, Y1, X2, Y2, X3, Y3, X4, Y4;
    //     // 以(x,y)为中心点，不旋转的情况下四个顶点的坐标
    //     PPose front_left_tmp((center.x + car_length / 2), (center.y + car_width / 2), 0);
    //     PPose back_left_tmp((center.x - car_length / 2), (center.y + car_width / 2), 0);
    //     PPose back_right_tmp((center.x - car_length / 2), (center.y - car_width / 2), 0);
    //     PPose front_right_tmp((center.x + car_length / 2), (center.y - car_width / 2), 0);

    //     front_left = CoordinateMethod::vehicle2Cartesian(center, front_left_tmp);
    //     back_left = CoordinateMethod::vehicle2Cartesian(center, back_left_tmp);
    //     back_right = CoordinateMethod::vehicle2Cartesian(center, back_right_tmp);
    //     front_right = CoordinateMethod::vehicle2Cartesian(center, front_right_tmp);
    // }

    PPose CoordinateMethod::vehicle2Cartesian(const PPose &cur_pose, const PPose &v_pose)
    {
        PPose tmp_pose;
        double cos_heading = std::cos(cur_pose.heading);
        double sin_heading = std::sin(cur_pose.heading);
        tmp_pose.x = cur_pose.x + v_pose.x * cos_heading - v_pose.y * sin_heading;
        tmp_pose.y = cur_pose.y + v_pose.x * sin_heading + v_pose.y * cos_heading;
        tmp_pose.heading = cur_pose.heading + v_pose.heading;
        return tmp_pose;
    }

    PPose CoordinateMethod::cartesian2Vehicle(const PPose &cur_pose, const PPose &global_pose)
    {
        PPose tmp_pose;
        double cos_heading = std::cos(cur_pose.heading);
        double sin_heading = std::sin(cur_pose.heading);
        tmp_pose.x = (global_pose.x - cur_pose.x) * cos_heading + (global_pose.y - cur_pose.y) * sin_heading;
        tmp_pose.y = -(global_pose.x - cur_pose.x) * sin_heading + (global_pose.y - cur_pose.y) * cos_heading;
        tmp_pose.heading = global_pose.heading - cur_pose.heading;
        return tmp_pose;
    }


    bool GeometricMethod::isPointInPolygon(const PPose &point, const std::vector<Vec2d> &polygon)
        {
            if (polygon.size() < 3)
                return false;

            bool inside = false;
            for (size_t i = 0, j = polygon.size() - 1; i < polygon.size(); j = i++)
            {
                const Vec2d &p1 = polygon[j];
                const Vec2d &p2 = polygon[i];

                // 检查点是否在多边形顶点上
                if (point.x == p1.x() && point.y == p1.y())
                    return true;

                // 检查水平射线与边的交点
                bool y_in_range = (p1.y() > point.y) != (p2.y() > point.y);
                if (y_in_range)
                {
                    // 计算交点X坐标
                    double intersect_x = (p2.x() - p1.x()) * (point.y - p1.y()) / (p2.y() - p1.y()) + p1.x();

                    // 如果点在交点的左侧
                    if (point.x < intersect_x)
                    {
                        inside = !inside;
                    }
                }
            }
            return inside;
        }


} // namespace Math

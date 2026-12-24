/**
 * @file math_tool.h
 * @brief 定义一些数学计算函数接口
 * @author syh
 * @date 2024-11-23
 * @version 1.0
 */
#pragma once

#include <cmath>
#include "planner.h"


namespace zpollo{

    class MathTool
    {
    public:
        /**
         * @brief 将弧度转换为度数
         * @param rad 输入的弧度值
         * @return 转换后的度数值
         */
        static double rad2Deg(double rad);

        /**
         * @brief 将度数转换为弧度
         * @param deg 输入的度数值
         * @return 转换后的弧度值
         */
        static double deg2Rad(double deg);

        /**
         * @brief 将弧度值归一化到 [0, 2π) 范围内
         * @param rad 输入的弧度值
         * @return 归一化后的弧度值
         */
        static double modRad(double rad);

        /**
         * @brief 将车辆坐标系中的点转换为笛卡尔坐标系中的点
         * @param cur_pose 当前车辆的姿态
         * @param v_pose 车辆坐标系中的点
         * @return 转换后的笛卡尔坐标系中的点
         */
        static PathPlan::Point vehicle2Cartesian(const PathPlan::Point& cur_pose, const PathPlan::Point& v_pose);

        /**
         * @brief 将笛卡尔坐标系中的点转换为车辆坐标系中的点
         * @param cur_pose 当前车辆的姿态
         * @param global_pose 笛卡尔坐标系中的点
         * @return 转换后的车辆坐标系中的点
         */
        static PathPlan::Point cartesian2Vehicle(const PathPlan::Point& cur_pose, const PathPlan::Point& global_pose);

        /**
         * @brief 模板函数：将车辆坐标系中的点转换为笛卡尔坐标系中的点
         * @param cur_pose 当前车辆的姿态
         * @param target_pose 车辆坐标系中的点
         * @return 转换后的笛卡尔坐标系中的点
         * @note 如果需要支持不同的数据类型，可以取消注释并使用此模板函数
         */
        // template <typename T>
        // static T vehicleToCartesian(const T& cur_pose, const T& target_pose) {
        //     T tmp_pose;
        //     tmp_pose.x = cur_pose.x + target_pose.x * std::cos(cur_pose.heading) - target_pose.y * std::sin(cur_pose.heading);
        //     tmp_pose.y = cur_pose.y + target_pose.x * std::sPathin(cur_pose.heading) + target_pose.y * std::cos(cur_pose.heading);
        //     tmp_pose.heading = cur_pose.heading + target_pose.heading;
        //     return tmp_pose;
        // }
        /**
         * @brief ：将车辆坐标系下的路径转换到笛卡尔坐标系下
         * @param start_pose 车辆当前位姿
         * @param path_v 车辆坐标系下的路径
         * @return 转换后的笛卡尔坐标系下的路径
         */
        static std::vector<PathPlan::Point>  path2Global(const PathPlan::Point& start_pose, const std::vector<PathPlan::Point>& path_v);

        /**
         * @brief ：寻找路径上最近的点
         * @param reference 路径
         * @param cur_pose 当前位置
         * @return 路径上最近点下标
         */
        static int findClosePoint(const std::vector<PathPlan::Point>& reference, const PathPlan::Point&  cur_pose);

        //归一化处理函数
        //计算数值范围
        static double min(const std::vector<double>& data);

        static double max(const std::vector<double>& data);

        static double normalize(double value, double min_value, double max_value);

        static double calDistance(const PathPlan::Point& point_1, const PathPlan::Point& point_2);


    };


    class Polynomial
    {
    public:
        // 
        /**
         * @brief 三次多项式曲线构造
         * @param start 起点
         * @param end 车辆坐标系下的目标终点
         * @param resolution 路径分辨率
         */
        explicit Polynomial(const PathPlan::Point& start, const PathPlan::Point& end, const double& resolution);

        /**
         * @brief 不考虑速度的五次多项式曲线构造
         * @param start 起点
         * @param end 车辆坐标系下的目标终点
         * @param start_angle 起点转角
         * @param end_angle 起点转角
         * @param resolution 路径分辨率
         */
        explicit Polynomial(const PathPlan::Point& start, const PathPlan::Point& end, 
                        const double& start_angle, const double& end_angle, const double& resolution);

        Polynomial() = default;
        // 考虑速度的五次构造
        // explicit Polynomial(const PathPlan::TrajectoryPoint& start, const PathPlan::TrajectoryPoint& end, const double& resolution){};

        ~Polynomial() = default;


        std::vector<double> getCubicCoeff() const {
            return cubic_coeff_;
        }

        std::vector<double> getQuinticCoeff_XY() const {
            return xy_quintic_coeff_;
        }

        // bool getPolynomialPath(std::vector<PathPlan::Point>& path){
        //     if(path.empty()){
        //         return false
        //     }else{
        //         path = path_;
        //         return true;
        //     }
        // }

        std::vector<PathPlan::Point> getPolynomialPath()const{
            return path_;
        }

    private:

        void calculateCubicCoeff(const PathPlan::Point& start, const PathPlan::Point& end);

        void calculateQuinticCoeff_XY(const PathPlan::Point& start, const PathPlan::Point& end,  
                        const double& start_angle, const double& end_angle, const double& resolution);


        //五次多项式方法
        // void calculateQuinticCoeff(const PathPlan::TrajectoryPoint& start, const PathPlan::TrajectoryPoint& end){};

        //三次多项式路径计算方法
        double cubicHeading(const double x);

        double cubicCurvature(const double x);

        double cubicCalculateY(const double x);

        void cubicPolynomial();

        //不考虑速度的五次多项式路径计算方法
        double quinticHeading_XY(const double x);

        double quinticCurvature_XY(const double x);

        double quinticCalculateY_XY(const double x);

        void quinticPolynomial_XY();

    private:



    std::vector<double> cubic_coeff_;
    std::vector<double> xy_quintic_coeff_;
    std::vector<PathPlan::Point> path_;
    PathPlan::Point cubic_start_;
    PathPlan::Point cubic_end_;
    PathPlan::Point xy_quintic_start_;
    PathPlan::Point xy_quintic_end_;


    //五次多项式曲线规划
    // PathPlan::TrajectoryPoint quintic_start_;
    // PathPlan::TrajectoryPoint quintic_end_;

    double resolution_;             //路径分辨率


    };
    

}
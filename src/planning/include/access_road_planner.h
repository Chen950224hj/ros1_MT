#pragma once

#include "planner.h"
#include <nav_msgs/OccupancyGrid.h>
#include "costmap.h"
#include "gpscom/Gpscom.h"
#include "math_tool.h"
#include <algorithm>
#include "setting.h"


/**
 * @file access_road_planner.h
 * @brief 定义一个入线规划器类,用于偏离路网时的入线规划
 * @author syh
 * @date 2024-11-20
 * @version 1.0
 */

namespace zpollo{
    namespace PathPlan{
        class AccessRoadPlanner :public Planner{

        public:

           /**
         * @brief 入线规划器构造
         * @param costmap 地图信息
         * @param gps 定位信息
         */
            explicit AccessRoadPlanner(std::shared_ptr<zpollo::CostMap> costmap, std::shared_ptr<gpscom::Gpscom> gps);

            ~AccessRoadPlanner() = default;

            // double calPathCost(const std::vector<PathPlan::Point>& path);

            // double calPathLength(const std::vector<PathPlan::Point>& path);

            // double calMaxCurvature(const std::vector<PathPlan::Point>& path);

            // bool trajPlan(const std::vector<PathPlan::Point>& reference, std::vector<PathPlan::TrajectoryPoint>& trajectory) override;


             /**
         * @brief 入线规划主函数
         * @param reference 参考线路径
         * @param best_path 入线规划结果
         * @return 规划状态：成功or失败
         */
            bool pathPlan(const std::vector<PathPlan::Point>& reference) override;

            // int findClosePoint(const std::vector<PathPlan::Point>& reference, const PathPlan::Point&  cur_pose);

            // bool collisionDetection(const std::vector<PathPlan::Point>& path);   

            bool calPathState(const std::vector<PathPlan::Point>& path, int& type);   

            double calPathCost(double norm_len, double norm_cur, double len_Weight, double cur_Weight){
                return norm_len * len_Weight + norm_cur * cur_Weight;
            }

            // std::vector<zpollo::PathPlan::Point> path2Global(const std::vector<PathPlan::Point>& path);

            std::vector<zpollo::PathPlan::Point> getPathVehicle() const{
                return best_path_vehicle_;
            }

            std::vector<zpollo::PathPlan::Point> getPathGlobal() const{
                return best_path_global_;
            }

            zpollo::PathPlan::Point getPlanEndPoint()const{
                return end_point_;
            }

            zpollo::PathPlan::Point getPlanStartPoint()const{
                return start_pose_;
            }

            int getErrorType() const{
                return failure_type_;
            }

            std::vector<int> getAllPathType() const{
                std::vector<int> path_type;
                for(int i = 0; i < path_list_all_.size(); i++){
                    path_type.emplace_back(path_list_all_[i].type);
                }
                return path_type;
            }

            std::vector<double> getAllCost() const{
                std::vector<double> path_cost;
                for(int i = 0; i < path_list_candi_.size(); i++){
                    path_cost.emplace_back(path_list_candi_[i].cost);
                }
                return path_cost;
            }



        private:

        std::shared_ptr<zpollo::CostMap> costmap_;
        // nav_msgs::OccupancyGrid costmap_msg_;
        std::shared_ptr< gpscom::Gpscom>  gps_;
        std::shared_ptr< zpollo::path::Settings>  config_;


        // std::vector<PathPlan::TrajectoryPoint> trajectory_;

        std::shared_ptr<zpollo::Polynomial> polynomial_;
        double resolution_;                     //路径点的间隔
        int sampling_r_;            //采样分辨率
        PathPlan::Point start_pose_;
        std::vector<PathPlan::Point>  best_path_vehicle_;        //最优路径：车辆坐标系
        std::vector<PathPlan::Point>  best_path_global_;            //最优路径：全局坐标系
        PathPlan::Point end_point_;         //规划终点信息（全局坐标系）
        int failure_type_;                   //规划失败类型代码
        std::vector<PathPlan::PathState> path_list_candi_;       //存储所有候选路径；
        std::vector<PathPlan::PathState> path_list_all_;             //存储所有路径；

        // std::vector<double> coeff_;

        };

    }
}


/**
 * @file smoother.h
 * @brief 用于将路径进行平滑处理的类
 *
 */

#ifndef SMOOTHER_H
#define SMOOTHER_H

#include <cmath>
#include <memory>
#include <vector>
// #include <nav_msgs/Path.h>
// #include <ros/ros.h>

#include "dynamicvoronoi.h"
#include "state_node.h"
namespace SMOOTHER
{
   /*!
      \brief This class takes a path object and smoothes the nodes of the path.

      It also uses the Voronoi diagram as well as the configuration space.
   */
   class Smoother
   {
   public:
      Smoother() {}
      void init(float kappaMax_, float obsDMax_, float vorObsDMax_);
      //   void initNh(ros::NodeHandle& nh);
      /*!
         \brief This function takes a path consisting of nodes and attempts to iteratively smooth the
         same using gradient descent. 核心函数，将由节点组成的路径采用梯度下降方法进行平滑 During the
         different interations the following cost are being calculated
         不同的迭代阶段采用计算下面的代价值作为指标
         obstacleCost：障碍物代价
         curvatureCost：曲率代价
         smoothnessCost：平滑代价
         voronoiCost: Voronoi代价 (实际计算时没有这一项)
      */
      void smoothPath(const bool is_forward);

      /*!
         \brief Given a node pointer the path to the root node will be traced recursively
         \param node a 3D node, usually the goal node
         \param i a parameter for counting the number of nodes
         给定一个点的指针，递归地跟踪该点到根节点的路径，其中：
         参数node：为一个3D节点类，通常是一个目标节点
         参数i：对节点进行计数的参数
      */
      void tracePath(const VectorVec4d &pathIn);

      /// returns the path of the smoother object：返回平滑后的路径
      VectorVec4d getPath() { return path; }

      /// obstacleCost - pushes the path away from obstacles
      Vec2d_Eigen obstacleTerm(const Vec2d_Eigen &xi); // 障碍物项，用于约束路径远离障碍物

      /// curvatureCost - forces a maximum curvature of 1/R along the path ensuring drivability
      Vec2d_Eigen curvatureTerm(const Vec2d_Eigen &xi0, const Vec2d_Eigen &xi1,
                                const Vec2d_Eigen &xi2); // 曲率项，用于保证可转弯性及通行性

      /// smoothnessCost - attempts to spread nodes equidistantly and with the same orientation
      // 平滑项，用于将节点等距分布并尽量保持同一个方向
      Vec2d_Eigen smoothnessTerm(const Vec2d_Eigen &xim2, const Vec2d_Eigen &xim1, const Vec2d_Eigen &xi, const Vec2d_Eigen &xip1,
                                 const Vec2d_Eigen &xip2);

      /// voronoiCost - trade off between path length and closeness to obstaclesg
      //   Vec2d_Eigen voronoiTerm(Vec2d_Eigen xi);

      /// a boolean test, whether vector is on the grid or not
      bool isOnGrid(const Vec2d_Eigen &vec)
      {
         if (vec.x() >= 0 && vec.x() < width && vec.y() >= 0 && vec.y() < height)
         {
            return true;
         }
         return false;
      }
      void setVoronoi(std::unique_ptr<DVORONOI::DynamicVoronoi> v) { voronoi_ = std::move(v); }

   private:
      /// 这几个量从外面给
      /// maximum possible curvature of the non-holonomic vehicle
      float kappaMax; // = 1.f / (Constants::r * 1.1);
      /// maximum distance to obstacles that is penalized
      float obsDMax; // = Constants::minRoadWidth;
      /// maximum distance for obstacles to influence the voronoi field
      float vorObsDMax; // = Constants::minRoadWidth;

      // 权重系数
      /// falloff rate for the voronoi field
      float alpha = 0.15; // 0.1
      /// weight for the obstacle term
      float wObstacle = 0.1; // 0.2
      /// weight for the voronoi term
      float wVoronoi = 0; // 0.0
      /// weight for the curvature term
      float wCurvature = 0.2; // 0.0
      /// weight for the smoothness term
      float wSmoothness = 0.3; // 0.2

      // 描述地图中拓扑结构的voronoi diagram
      /// voronoi diagram describing the topology of the map
      //   DVORONOI::DynamicVoronoi voronoi;
      std::unique_ptr<DVORONOI::DynamicVoronoi> voronoi_;

      // 地图宽度与高度
      /// width of the map
      int width;
      /// height of the map
      int height;

      // 待平滑的路径
      /// path to be smoothed
      VectorVec4d path;
   };
} // namespace SMOOTHER
#endif // SMOOTHER_H

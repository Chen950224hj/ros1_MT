/* cluster_track.h
 *
 * Ported from lidar_obstacle_detector-main (Copyright (C) 2021 SS47816):
 *   - include/lidar_obstacle_detector/box.hpp
 *   - include/lidar_obstacle_detector/obstacle_detector.hpp
 *
 * 只移植了「聚类 + 包围盒 + 跟踪」三个模块:
 *   - EuclideanClusterExtraction 聚类
 *   - axisAlignedBoundingBox / pcaBoundingBox 包围盒
 *   - obstacleTracking 基于匈牙利算法的 ID 关联跟踪
 *
 * 适配点:
 *   - 移除 ROS dynamic_reconfigure / tf2 / autoware_msgs 依赖,纯 PCL + Eigen 实现
 *   - 模板化为支持 pcl::PointXYZI(本工程主流点类型)
 *   - 命名空间从 lidar_obstacle_detector 改为 cluster_track,避免与三方包冲突
 *   - Box 沿用 Eigen::Vector3f + Quaternionf,与 jsk_recognition_msgs/BoundingBox
 *     的 (pose.position / pose.orientation / dimensions) 字段可直接互转
 */

#ifndef CLUSTER_TRACK_H
#define CLUSTER_TRACK_H

#include <pcl/common/common.h>
#include <pcl/common/pca.h>
#include <pcl/common/transforms.h>
#include <pcl/filters/crop_box.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/kdtree/kdtree.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/segmentation/sac_segmentation.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <ctime>
#include <iostream>
#include <limits>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace cluster_track {

// =========================== Box 结构体 ===========================
struct Box {
 public:
  int id;
  Eigen::Vector3f position;
  Eigen::Vector3f dimension;
  Eigen::Quaternionf quaternion;
  // 可选:目标速度矢量(与 position 同坐标系)及可信标志,仅用于新航迹初始化。
  // has_velocity=false 时跟踪器忽略该字段,行为与不携带速度时完全一致。
  Eigen::Vector3f velocity = Eigen::Vector3f::Zero();
  bool has_velocity = false;
//初始化
  Box()
      : id(-1),
        position(Eigen::Vector3f::Zero()),
        dimension(Eigen::Vector3f::Zero()),
        quaternion(Eigen::Quaternionf(1, 0, 0, 0)) {}

  Box(int id, Eigen::Vector3f position, Eigen::Vector3f dimension)
      : id(id),
        position(position),
        dimension(dimension),
        quaternion(Eigen::Quaternionf(1, 0, 0, 0)) {}

  Box(int id, Eigen::Vector3f position, Eigen::Vector3f dimension,
      Eigen::Quaternionf quaternion)
      : id(id),
        position(position),
        dimension(dimension),
        quaternion(quaternion) {}
};

// =========================== 椭圆分割相关结构 ===========================
// EllipseSegConfig:椭圆分割的配置参数(椭圆形状 + 网格步长 + 簇大小阈值)。
// 设计为与欧氏聚类并列的另一种 segmentation 入口,二者均输出
// std::vector<pcl::PointCloud<PointT>::Ptr>,后续 box / tracking 流程可共用。
struct EllipseSegConfig {
  // 椭圆形状(轴对齐,x 为长轴方向)
  float a = 0.5f;             // 长半轴 (m), x 方向;默认 0.5
  float b = 0.5f;             // 短半轴 (m), y 方向;默认与 a 相等即圆形
  // 椭圆网格步长:椭圆中心在 x/y 上以 step_x/step_y 排布
  // 推荐 step_x <= 2*a, step_y <= 2*b,等于 (a,b) 时椭圆刚好相切
  float step_x = 0.5f;        // 椭圆中心 x 步长 (m)
  float step_y = 0.5f;        // 椭圆中心 y 步长 (m)
  // 网格原点锚定:为空时使用输入点云的 (min_x, min_y),保证每帧网格对齐
  // 可在 yaml 中设置 anchor_x/anchor_y 锚到 ROI 边界,以保证多帧 grid 一致
  bool use_anchor = false;
  float anchor_x = 0.0f;      // 锚定 x 原点 (m)
  float anchor_y = 0.0f;      // 锚定 y 原点 (m)
  // 簇大小阈值
  int min_size = 5;           // 椭圆内至少多少点才保留
  int max_size = 5000;        // 椭圆内最多点数(防止单 cell 内点数爆炸)
  // 椭圆内点判定:true=严格椭圆判定((dx/a)^2+(dy/b)^2<=1),
  //              false=仅用 cell 分桶(等价于把椭圆视作其外接矩形)
  bool strict_ellipse = true;
};

// EllipseInfo:记录每个椭圆段的几何信息,便于后续生成固定尺寸 box / 可视化 / 跨帧关联
struct EllipseInfo {
  Eigen::Vector2i cell = Eigen::Vector2i(-1, -1);  // 对应网格索引 (i, j)
  Eigen::Vector3f center = Eigen::Vector3f::Zero();// 椭圆中心 (cx, cy, 0)
  Eigen::Vector3f dimension = Eigen::Vector3f::Zero();  // 椭圆外接尺寸 (2a,2b,0)
  Eigen::Quaternionf quaternion = Eigen::Quaternionf(1, 0, 0, 0); // 朝向
};

// =========================== ClusterTracker 模板类 ===========================
template <typename PointT>
class ClusterTracker {
 public:
  ClusterTracker() {}
  virtual ~ClusterTracker() {}

  // ****************** Detection ***********************

  // 体素下采样 + ROI 裁剪 + 车顶剔除(完全移植原 filterCloud)
  typename pcl::PointCloud<PointT>::Ptr filterCloud(
      const typename pcl::PointCloud<PointT>::ConstPtr &cloud,
      const float filter_res, const Eigen::Vector4f &min_pt,
      const Eigen::Vector4f &max_pt);

  // 欧氏聚类(完全移植原 clustering)
  std::vector<typename pcl::PointCloud<PointT>::Ptr> clustering(
      const typename pcl::PointCloud<PointT>::ConstPtr &cloud,
      const float cluster_tolerance, const int min_size, const int max_size);

  // 固定大小椭圆分割:把点云按 (a,b,step_x,step_y) 描述的椭圆 grid 切成
  // 若干固定尺寸的椭圆 segment。与 clustering 的区别在于本方法不依赖密度/
  // 距离连通性,而是规则的几何划分。每个返回簇对应一个椭圆,椭圆大小/朝向
  // 固定,适合"以固定尺寸观察窗"扫描点云。ellipses_out 非空时同步写出每
  // 个椭圆的几何信息(中心 / 尺寸 / 朝向 / cell 索引)。
  std::vector<typename pcl::PointCloud<PointT>::Ptr> ellipseSegmentation(
      const typename pcl::PointCloud<PointT>::ConstPtr &cloud,
      std::vector<EllipseInfo> *ellipses_out,
      const EllipseSegConfig &cfg);

  // AABB 包围盒
  Box axisAlignedBoundingBox(
      const typename pcl::PointCloud<PointT>::ConstPtr &cluster, const int id);

  // PCA 最小包围盒
  Box pcaBoundingBox(const typename pcl::PointCloud<PointT>::Ptr &cluster,
                     const int id);

  // ****************** Tracking ***********************
  // 根据位移 + 尺寸变化进行关联,使用匈牙利算法做最优匹配
  void obstacleTracking(const std::vector<Box> &prev_boxes,
                        std::vector<Box> *curr_boxes,
                        const float displacement_thresh,
                        const float iou_thresh);

  // 获取自增 id
  int nextObstacleId() {
    int cur = next_id_;
    next_id_ = (next_id_ < INT32_MAX) ? (next_id_ + 1) : 0;
    return cur;
  }

  // 重置 id 计数器(例如每段上电时调用)
  void resetObstacleId(const int start_id = 0) { next_id_ = start_id; }

 private:
  int next_id_ = 0;

  // Tracking 辅助
  bool compareBoxes(const Box &a, const Box &b, const float displacement_thresh,
                    const float iou_thresh);

  std::vector<std::vector<int>> associateBoxes(
      const std::vector<Box> &prev_boxes, const std::vector<Box> &curr_boxes,
      const float displacement_thresh, const float iou_thresh);

  // KdTree 加速版关联:对 prev_boxes 位置建 kd-tree,只对距离 < max_dis 的
  // 候选跑 compareBoxes。典型障碍数(<100) 时比 O(N·M) 全连接快很多。
  std::vector<std::vector<int>> associateBoxesNN(
      const std::vector<Box> &prev_boxes, const std::vector<Box> &curr_boxes,
      const float displacement_thresh, const float iou_thresh);

  std::vector<std::vector<int>> connectionMatrix(
      const std::vector<std::vector<int>> &connection_pairs,
      std::vector<int> *left, std::vector<int> *right);

  bool hungarianFind(const int i,
                     const std::vector<std::vector<int>> &connection_matrix,
                     std::vector<bool> *right_connected,
                     std::vector<int> *right_pair);

  std::vector<int> hungarian(
      const std::vector<std::vector<int>> &connection_matrix);

  int searchBoxIndex(const std::vector<Box> &boxes, const int id);
};

// ======================= Implementation =======================

template <typename PointT>
typename pcl::PointCloud<PointT>::Ptr ClusterTracker<PointT>::filterCloud(
    const typename pcl::PointCloud<PointT>::ConstPtr &cloud,
    const float filter_res, const Eigen::Vector4f &min_pt,
    const Eigen::Vector4f &max_pt) {
  // 体素下采样
  pcl::VoxelGrid<PointT> vg;
  typename pcl::PointCloud<PointT>::Ptr cloud_filtered(
      new pcl::PointCloud<PointT>);
  vg.setInputCloud(cloud);
  vg.setLeafSize(filter_res, filter_res, filter_res);
  vg.filter(*cloud_filtered);

  // ROI 裁剪
  typename pcl::PointCloud<PointT>::Ptr cloud_roi(new pcl::PointCloud<PointT>);
  pcl::CropBox<PointT> region(true);
  region.setMin(min_pt);
  region.setMax(max_pt);
  region.setInputCloud(cloud_filtered);
  region.filter(*cloud_roi);

  // 车顶剔除(原 obstacle_detector 默认值,可按需调整)
  std::vector<int> indices;
  pcl::CropBox<PointT> roof(true);
  roof.setMin(Eigen::Vector4f(-1.5, -1.7, -1, 1));
  roof.setMax(Eigen::Vector4f(2.6, 1.7, -0.4, 1));
  roof.setInputCloud(cloud_roi);
  roof.filter(indices);

  pcl::PointIndices::Ptr inliers(new pcl::PointIndices);
  for (auto &point : indices) inliers->indices.push_back(point);

  pcl::ExtractIndices<PointT> extract;
  extract.setInputCloud(cloud_roi);
  extract.setIndices(inliers);
  extract.setNegative(true);
  extract.filter(*cloud_roi);

  return cloud_roi;
}

template <typename PointT>
std::vector<typename pcl::PointCloud<PointT>::Ptr>
ClusterTracker<PointT>::clustering(
    const typename pcl::PointCloud<PointT>::ConstPtr &cloud,
    const float cluster_tolerance, const int min_size, const int max_size) {
  std::vector<typename pcl::PointCloud<PointT>::Ptr> clusters;

  if (cloud->empty()) return clusters;

  typename pcl::search::KdTree<PointT>::Ptr tree(
      new pcl::search::KdTree<PointT>);
  tree->setInputCloud(cloud);

  std::vector<pcl::PointIndices> cluster_indices;
  pcl::EuclideanClusterExtraction<PointT> ec;
  ec.setClusterTolerance(cluster_tolerance);
  ec.setMinClusterSize(min_size);
  ec.setMaxClusterSize(max_size);
  ec.setSearchMethod(tree);
  ec.setInputCloud(cloud);
  ec.extract(cluster_indices);

  for (auto &getIndices : cluster_indices) {
    typename pcl::PointCloud<PointT>::Ptr cluster(
        new pcl::PointCloud<PointT>);

    for (auto &index : getIndices.indices)
      cluster->points.push_back(cloud->points[index]);

    cluster->width = cluster->points.size();
    cluster->height = 1;
    cluster->is_dense = true;

    clusters.push_back(cluster);
  }

  return clusters;
}

template <typename PointT>
std::vector<typename pcl::PointCloud<PointT>::Ptr>
ClusterTracker<PointT>::ellipseSegmentation(
    const typename pcl::PointCloud<PointT>::ConstPtr &cloud,
    std::vector<EllipseInfo> *ellipses_out,
    const EllipseSegConfig &cfg) {
  std::vector<typename pcl::PointCloud<PointT>::Ptr> clusters;
  if (ellipses_out) ellipses_out->clear();
  if (!cloud || cloud->empty()) return clusters;

  // 防御:步长/半轴非法直接返回空集
  if (cfg.a <= 1e-3f || cfg.b <= 1e-3f || cfg.step_x <= 1e-3f ||
      cfg.step_y <= 1e-3f) {
    return clusters;
  }

  // 1) 计算网格原点:若设置了 anchor 则使用锚定,否则使用点云的 (min_x, min_y)
  float origin_x = cfg.anchor_x;
  float origin_y = cfg.anchor_y;
  if (!cfg.use_anchor) {
    float x_min = std::numeric_limits<float>::max();
    float y_min = std::numeric_limits<float>::max();
    for (const auto &pt : cloud->points) {
      if (!std::isfinite(pt.x) || !std::isfinite(pt.y)) continue;
      x_min = std::min(x_min, pt.x);
      y_min = std::min(y_min, pt.y);
    }
    if (!std::isfinite(x_min) || !std::isfinite(y_min)) return clusters;
    origin_x = x_min;
    origin_y = y_min;
  }
  // 让 cell 中心与 (i+0.5)*step 对齐,因此 origin 减去 0.5*step
  origin_x -= 0.5f * cfg.step_x;
  origin_y -= 0.5f * cfg.step_y;

  const float inv_step_x = 1.0f / cfg.step_x;
  const float inv_step_y = 1.0f / cfg.step_y;
  const float inv_a_sq = 1.0f / (cfg.a * cfg.a);
  const float inv_b_sq = 1.0f / (cfg.b * cfg.b);

  // 2) 按 (i, j) 分桶,可选严格椭圆判定
  // 用 long long 作哈希 key,效率高于嵌套 unordered_map
  std::unordered_map<long long, std::vector<int>> buckets;
  buckets.reserve(cloud->size() / 4 + 16);

  auto cell_key = [](int i, int j) -> long long {
    return (static_cast<long long>(i) << 32) |
           (static_cast<long long>(j) & 0xFFFFFFFFLL);
  };

  for (int idx = 0; idx < static_cast<int>(cloud->size()); ++idx) {
    const auto &pt = cloud->points[idx];
    if (!std::isfinite(pt.x) || !std::isfinite(pt.y)) continue;

    const int i = static_cast<int>(
        std::floor((pt.x - origin_x) * inv_step_x));
    const int j = static_cast<int>(
        std::floor((pt.y - origin_y) * inv_step_y));

    // 严格椭圆判定:点必须在以 cell 中心为心的椭圆内
    if (cfg.strict_ellipse) {
      const float cx = origin_x + (i + 0.5f) * cfg.step_x;
      const float cy = origin_y + (j + 0.5f) * cfg.step_y;
      const float dx = pt.x - cx;
      const float dy = pt.y - cy;
      if (dx * dx * inv_a_sq + dy * dy * inv_b_sq > 1.0f) continue;
    }

    buckets[cell_key(i, j)].push_back(idx);
  }

  // 3) 筛选满足点数阈值的 cell,按 (i, j) 排序输出,保证帧间稳定
  std::vector<std::pair<int, int>> valid_cells;
  valid_cells.reserve(buckets.size());
  for (auto &kv : buckets) {
    const int n = static_cast<int>(kv.second.size());
    if (n < cfg.min_size || n > cfg.max_size) continue;
    const int i = static_cast<int>(kv.first >> 32);
    const int j = static_cast<int>(kv.first & 0xFFFFFFFFLL);
    valid_cells.emplace_back(i, j);
  }
  std::sort(valid_cells.begin(), valid_cells.end(),
            [](const std::pair<int, int> &a, const std::pair<int, int> &b) {
              if (a.first != b.first) return a.first < b.first;
              return a.second < b.second;
            });

  clusters.reserve(valid_cells.size());
  if (ellipses_out) ellipses_out->reserve(valid_cells.size());
  for (const auto &cell : valid_cells) {
    const auto &indices = buckets[cell_key(cell.first, cell.second)];
    typename pcl::PointCloud<PointT>::Ptr cluster(new pcl::PointCloud<PointT>);
    cluster->points.reserve(indices.size());
    for (int idx : indices) cluster->points.push_back(cloud->points[idx]);
    cluster->width = cluster->points.size();
    cluster->height = 1;
    cluster->is_dense = true;
    clusters.push_back(cluster);

    if (ellipses_out) {
      EllipseInfo info;
      info.cell = Eigen::Vector2i(cell.first, cell.second);
      info.center = Eigen::Vector3f(
          origin_x + (cell.first + 0.5f) * cfg.step_x,
          origin_y + (cell.second + 0.5f) * cfg.step_y, 0.0f);
      // 椭圆外接尺寸(轴对齐,2a x 2b),z 维在 box 生成时按簇内 z 范围填充
      info.dimension = Eigen::Vector3f(2.0f * cfg.a, 2.0f * cfg.b, 0.0f);
      info.quaternion = Eigen::Quaternionf(1, 0, 0, 0);
      ellipses_out->push_back(info);
    }
  }

  return clusters;
}

template <typename PointT>
Box ClusterTracker<PointT>::axisAlignedBoundingBox(
    const typename pcl::PointCloud<PointT>::ConstPtr &cluster, const int id) {
  PointT min_pt, max_pt;
  pcl::getMinMax3D(*cluster, min_pt, max_pt);

  const Eigen::Vector3f position((max_pt.x + min_pt.x) / 2,
                                 (max_pt.y + min_pt.y) / 2,
                                 (max_pt.z + min_pt.z) / 2);
  const Eigen::Vector3f dimension((max_pt.x - min_pt.x),
                                  (max_pt.y - min_pt.y),
                                  (max_pt.z - min_pt.z));

  return Box(id, position, dimension);
}

template <typename PointT>
Box ClusterTracker<PointT>::pcaBoundingBox(
    const typename pcl::PointCloud<PointT>::Ptr &cluster, const int id) {
  PointT min_pt, max_pt;
  pcl::getMinMax3D(*cluster, min_pt, max_pt);
  const float box_height = max_pt.z - min_pt.z;

  Eigen::Vector4f pca_centroid;
  pcl::compute3DCentroid(*cluster, pca_centroid);

  // Squash the cluster to x-y plane with z = centroid z(避免竖直方向主导 PCA)
  for (size_t i = 0; i < cluster->size(); ++i) {
    cluster->points[i].z = pca_centroid(2);
  }

  typename pcl::PointCloud<PointT>::Ptr pca_projected_cloud(
      new pcl::PointCloud<PointT>);
  pcl::PCA<PointT> pca;
  pca.setInputCloud(cluster);
  pca.project(*cluster, *pca_projected_cloud);

  const auto eigen_vectors = pca.getEigenVectors();

  pcl::getMinMax3D(*pca_projected_cloud, min_pt, max_pt);
  const Eigen::Vector3f meanDiagonal =
      0.5f * (max_pt.getVector3fMap() + min_pt.getVector3fMap());

  const Eigen::Quaternionf quaternion(eigen_vectors);
  const Eigen::Vector3f position =
      eigen_vectors * meanDiagonal + pca_centroid.head<3>();
  const Eigen::Vector3f dimension((max_pt.x - min_pt.x),
                                  (max_pt.y - min_pt.y), box_height);

  return Box(id, position, dimension, quaternion);
}


// ************************* Tracking ***************************
template <typename PointT>
void ClusterTracker<PointT>::obstacleTracking(
    const std::vector<Box> &prev_boxes, std::vector<Box> *curr_boxes,
    const float displacement_thresh, const float iou_thresh) {
  if (curr_boxes->empty() || prev_boxes.empty()) {
    return;
  }

  std::vector<int> pre_ids;
  std::vector<int> cur_ids;
  std::vector<int> matches;

  auto connection_pairs = associateBoxesNN(prev_boxes, *curr_boxes,
                                           displacement_thresh, iou_thresh);
  if (connection_pairs.empty()) return;

  auto connection_matrix =
      connectionMatrix(connection_pairs, &pre_ids, &cur_ids);

  matches = hungarian(connection_matrix);

  for (int j = 0; j < matches.size(); ++j) {
    // 未匹配的 curr box: hungarian 对无连接的 right 节点返回 -1,
    // 必须跳过,否则 pre_ids[-1] 越界读(UB)会把垃圾 id(实测为 0)
    // 赋给本框,导致一帧内大量 box 共享 id=0、绕过航迹确认造成堆叠。
    if (matches[j] < 0) continue;
    const auto pre_id = pre_ids[matches[j]];
    const auto pre_index = searchBoxIndex(prev_boxes, pre_id);

    const auto cur_id = cur_ids[j];
    const auto cur_index = searchBoxIndex(*curr_boxes, cur_id);

    if (pre_index > -1 && cur_index > -1) {
      // 把当前框的 id 改成上一帧对应框的 id,实现跨帧稳定 id
      (*curr_boxes)[cur_index].id = prev_boxes[pre_index].id;
    }
  }
}

template <typename PointT>
bool ClusterTracker<PointT>::compareBoxes(const Box &a, const Box &b,
                                          const float displacement_thresh,
                                          const float iou_thresh) {
  // 各轴尺寸相对变化(早退:任一轴变化过大直接 false,无需算距离)
  const float x_dim =
      2 * (a.dimension[0] - b.dimension[0]) / (a.dimension[0] + b.dimension[0]);
  if (x_dim > iou_thresh) return false;
  const float y_dim =
      2 * (a.dimension[1] - b.dimension[1]) / (a.dimension[1] + b.dimension[1]);
  if (y_dim > iou_thresh) return false;
  const float z_dim =
      2 * (a.dimension[2] - b.dimension[2]) / (a.dimension[2] + b.dimension[2]);
  if (z_dim > iou_thresh) return false;

  // 中心点距离 / 最小尺寸(归一化位移)。先算平方距离避免 sqrt 早退
  const float a_max_dim =
      std::max(a.dimension[0], std::max(a.dimension[1], a.dimension[2]));
  const float b_max_dim =
      std::max(b.dimension[0], std::max(b.dimension[1], b.dimension[2]));
  const float min_dim = std::min(a_max_dim, b_max_dim);
  if (min_dim < 1e-3f) return false;  // 防御退化 box
  const float max_dis = displacement_thresh * min_dim;

  const float dx = a.position[0] - b.position[0];
  const float dy = a.position[1] - b.position[1];
  const float dz = a.position[2] - b.position[2];
  if (dx > max_dis || dx < -max_dis) return false;
  if (dy > max_dis || dy < -max_dis) return false;
  if (dz > max_dis || dz < -max_dis) return false;

  const float dis_sq = dx * dx + dy * dy + dz * dz;
  return dis_sq <= max_dis * max_dis;
}

template <typename PointT>
std::vector<std::vector<int>> ClusterTracker<PointT>::associateBoxes(
    const std::vector<Box> &prev_boxes, const std::vector<Box> &curr_boxes,
    const float displacement_thresh, const float iou_thresh) {
  std::vector<std::vector<int>> connection_pairs;

  for (auto &prev_box : prev_boxes) {
    for (auto &cur_box : curr_boxes) {
      if (this->compareBoxes(cur_box, prev_box, displacement_thresh,
                             iou_thresh)) {
        connection_pairs.push_back({prev_box.id, cur_box.id});
      }
    }
  }

  return connection_pairs;
}

template <typename PointT>
std::vector<std::vector<int>> ClusterTracker<PointT>::associateBoxesNN(
    const std::vector<Box> &prev_boxes, const std::vector<Box> &curr_boxes,
    const float displacement_thresh, const float iou_thresh) {
  std::vector<std::vector<int>> connection_pairs;

  if (prev_boxes.empty() || curr_boxes.empty()) return connection_pairs;

  // 1) 把 prev_boxes 中心塞进 PointXYZ,建 KdTreeFLANN
  pcl::PointCloud<pcl::PointXYZ>::Ptr prev_cloud(
      new pcl::PointCloud<pcl::PointXYZ>);
  prev_cloud->reserve(prev_boxes.size());
  for (const auto &box : prev_boxes) {
    pcl::PointXYZ pt;
    pt.x = box.position[0];
    pt.y = box.position[1];
    pt.z = box.position[2];
    prev_cloud->push_back(pt);
  }
  pcl::KdTreeFLANN<pcl::PointXYZ> kdtree;
  kdtree.setInputCloud(prev_cloud);

  // 2) 对每个 cur_box,以"较大包围盒尺寸 × threshold"为搜索半径
  std::vector<int> idx;
  std::vector<float> dist_sq;
  idx.reserve(8);
  dist_sq.reserve(8);

  for (const auto &cur_box : curr_boxes) {
    const float max_dim = std::max(
        cur_box.dimension[0],
        std::max(cur_box.dimension[1], cur_box.dimension[2]));
    const float radius = std::max(displacement_thresh * max_dim, 0.5f);

    pcl::PointXYZ query;
    query.x = cur_box.position[0];
    query.y = cur_box.position[1];
    query.z = cur_box.position[2];
    if (kdtree.radiusSearch(query, radius, idx, dist_sq) > 0) {
      for (int i : idx) {
        if (this->compareBoxes(cur_box, prev_boxes[i], displacement_thresh,
                               iou_thresh)) {
          connection_pairs.push_back({prev_boxes[i].id, cur_box.id});
        }
      }
    }
  }
  return connection_pairs;
}

template <typename PointT>
std::vector<std::vector<int>> ClusterTracker<PointT>::connectionMatrix(
    const std::vector<std::vector<int>> &connection_pairs,
    std::vector<int> *left, std::vector<int> *right) {
  for (auto &pair : connection_pairs) {
    const bool left_found = std::any_of(
        left->begin(), left->end(), [pair](int i) { return i == pair[0]; });
    if (!left_found) left->push_back(pair[0]);
    const bool right_found = std::any_of(
        right->begin(), right->end(), [pair](int j) { return j == pair[1]; });
    if (!right_found) right->push_back(pair[1]);
  }

  std::vector<std::vector<int>> connection_matrix(
      left->size(), std::vector<int>(right->size(), 0));

  for (auto &pair : connection_pairs) {
    int left_index = -1;
    for (int i = 0; i < left->size(); ++i) {
      if ((*left)[i] == pair[0]) left_index = i;
    }

    int right_index = -1;
    for (int i = 0; i < right->size(); ++i) {
      if ((*right)[i] == pair[1]) right_index = i;
    }

    if (left_index != -1 && right_index != -1)
      connection_matrix[left_index][right_index] = 1;
  }
  return connection_matrix;
}

template <typename PointT>
bool ClusterTracker<PointT>::hungarianFind(
    const int i, const std::vector<std::vector<int>> &connection_matrix,
    std::vector<bool> *right_connected, std::vector<int> *right_pair) {
  for (int j = 0; j < connection_matrix[0].size(); ++j) {
    if (connection_matrix[i][j] == 1 && (*right_connected)[j] == false) {
      (*right_connected)[j] = true;
      if ((*right_pair)[j] == -1 ||
          hungarianFind((*right_pair)[j], connection_matrix, right_connected,
                        right_pair)) {
        (*right_pair)[j] = i;
        return true;
      }
    }
  }
  return false;
}

template <typename PointT>
std::vector<int> ClusterTracker<PointT>::hungarian(
    const std::vector<std::vector<int>> &connection_matrix) {
  std::vector<bool> right_connected(connection_matrix[0].size(), false);
  std::vector<int> right_pair(connection_matrix[0].size(), -1);

  int count = 0;
  for (int i = 0; i < connection_matrix.size(); ++i) {
    if (hungarianFind(i, connection_matrix, &right_connected, &right_pair))
      count++;
  }

  return right_pair;
}

template <typename PointT>
int ClusterTracker<PointT>::searchBoxIndex(const std::vector<Box> &boxes,
                                           const int id) {
  for (int i = 0; i < boxes.size(); i++) {
    if (boxes[i].id == id) return i;
  }
  return -1;
}

}  // namespace cluster_track

#endif  // CLUSTER_TRACK_H
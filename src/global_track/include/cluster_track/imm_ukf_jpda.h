/* imm_ukf_jpda.h
 *
 * Ported from 3D-LIDAR-Multi-Object-Tracking-main/object_tracking:
 *   - include/imm_ukf_jpda.h
 *   - tracking/imm_ukf_jpda.cpp
 *
 * IMM-UKF-JPDAF 多目标跟踪模块:
 *   - IMM (Interacting Multiple Model): CV / CTRV / RM 三模型交互  针对目标
 *   - UKF (Unscented Kalman Filter): 非线性状态估计
 *   - JPDAF (Joint Probabilistic Data Association): 软关联多量测  联合概率
 *   - 静/动目标分类
 *   - 包围盒关联与更新
 *
 * 本层只负责状态估计与数据关联, 不再包含确认/滑行/消亡的 track_num 状态机:
 *   - 航迹的诞生、确认、丢失容忍与删除统一由外部航迹管理器
 *     (cluster_track::TrackLifecycleManager) 决定;
 *   - 本层仅保留算法失效导致的立即移除(UKF 发散、二次初始化失败、
 *     过分割重复),以及供生命周期判断的"本帧是否被量测观测到"标志。
 * 适配点:
 *   - 将原始 free function + 全局变量封装为 ImmUkfJpdafTracker 类
 *   - 输入接受 cluster_track::Box (position/dimension/quaternion),
 *     内部自动转换为中心点量测 + 4 角点用于包围盒关联
 *   - 移除 ROS / tf / pcl_ros 依赖,纯 Eigen + PCL
 *   - 增加自车运动补偿 (compensateEgoMotion),支持在本车坐标系下跟踪:
 *       预测后将状态从上一帧自车系变换到当前帧自车系,再做量测更新    一帧过程中车辆位置 状态 都发生了改变
 *   - 移除 getOriginPoints (全局坐标系累积),改为由调用方提供逐帧自车位移
 *   - header-only,与 cluster_track.h / ukf.h 风格一致
 *
 * 典型用法:
 *   cluster_track::ImmUkfJpdafTracker tracker;
 *   // 每帧:
 *   tracker.process(boxes, timestamp, ego_dx, ego_dy, ego_dyaw);
 *   for (const auto &t : tracker.getActiveTracks()) {
 *     if (!t.observed) continue;   // 本帧没有被量测更新(纯预测)
 *     // 把 t.id 作为"本帧观测"交给 TrackLifecycleManager 判断生命周期
 *   }
 *
 * 自车运动补偿说明:
 *   ego_dx, ego_dy: 自车在上一帧自车坐标系下的位移 (m)
 *   ego_dyaw:       自车航向角变化 (rad,逆时针为正)
 *   若跟踪在全局坐标系 (调用方已把 boxes 转到全局系),传 (0,0,0) 即可。
 */

#ifndef CLUSTER_TRACK_IMM_UKF_JPDA_H
#define CLUSTER_TRACK_IMM_UKF_JPDA_H

#include "cluster_track/ukf.h"

#include <Eigen/Dense>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <vector>

#include "cluster_track/cluster_track.h"  // cluster_track::Box

namespace cluster_track {

// =========================== 跟踪输出结构 ===========================
struct TrackState {
  int id = -1;               // 航迹稳定 id (与 targets_ 下标的生命周期解耦,航迹回收后仍不变)
  double x = 0;              // 估计位置 x (与输入坐标系一致)
  double y = 0;              // 估计位置 y
  double v = 0;              // 速度大小 (m/s)
  double yaw = 0;            // 航向角 (rad)
  double yaw_rate = 0;       // 偏航角速度 (rad/s)
  bool observed = false;     // 本帧是否被量测关联/更新(否则为纯预测滑行)
  bool is_static = false;    // 是否分类为静态
  int matched_box_idx = -1;  // 本帧匹配到的原始 box 下标 (匈牙利/PDA 共同决定, -1 未关联)
  bool has_bbox = false;     // 是否有可用包围盒
  pcl::PointCloud<pcl::PointXYZ> bbox;  // 包围盒角点 (4 底 + 4 顶)
  double bbox_yaw = 0;       // 包围盒朝向
};

// =========================== IMM-UKF-JPDAF 跟踪器 ===========================
class ImmUkfJpdafTracker {
 public:
  // 输入量测: 由 Box 转换而来的中心点 + 4 角点
  struct MeasInput {
    double cx, cy;
    double corner_x[4];
    double corner_y[4];
    // 可选的速度矢量(与中心点同坐标系),仅用于二次初始化;has_velocity=false 时忽略
    double vx = 0.0;
    double vy = 0.0;
    bool has_velocity = false;
    // 来自原始 boxes 数组的下标,用于匈牙利匹配后直接关联语义类型
    // (避免事后用航迹估计位置再做一遍 NN 造成关联不一致)
    int orig_idx = -1;
  };

  // =========================== 算法参数 ===========================
  // 所有门限/噪声/阈值集中于此, 由 ROS 参数注入(见 global_track.yaml)。
  // 默认值与移植前的硬编码值保持一致。
  struct TrackerConfig {
    // ---- JPDA ----
    double gamma_g = 9.22;   // 波门卡方门限 (2 自由度 99%)
    double p_d = 0.9;        // 检测概率
    double p_g = 0.99;       // 门概率
    // ---- 包围盒关联 ----
    double bbox_distance_thres = 5.0;  // 航迹与包围盒中心最大关联距离 (m)
    int bbox_lifetime_thres = 3;       // 启用包围盒关联的最小存活帧数
    double bb_yaw_change_thres = 0.2;  // 包围盒朝向变化阈值 (rad)
    double bb_area_change_thres = 0.5; // 包围盒面积变化阈值
    // ---- UKF 过程噪声: 加速度标准差 ----
    double std_a_cv = 2.0;
    double std_a_ctrv = 2.0;
    double std_a_rm = 3.0;
    // ---- UKF 过程噪声: 偏航角加速度标准差 ----
    double std_yawdd_cv = 2.0;
    double std_yawdd_ctrv = 2.0;
    double std_yawdd_rm = 3.0;
    // ---- UKF 激光位置量测噪声 (m) ----
    double std_laspx = 0.15;
    double std_laspy = 0.15;
    // ---- 速度可信区间 (m/s): 区间外不喂入速度量测 ----
    double vel_min = 0.2;
    double vel_max = 40.0;
    // ---- 静/动分类阈值 ----
    double static_early_dist = 1.0;    // 提前静态启发距离 (跳过速度更新)
    double static_fast_dist = 0.5;     // 快速路径: v≈0 + 位置稳定
    double static_slow_dist = 1.0;     // 慢速路径: RM 主导 + 位置稳定
    double static_unlock_vel = 0.25;   // 静态解锁速度阈值
    double static_unlock_dist = 1.0;   // 静态解锁离原点距离阈值
    double static_p_var = 0.5;         // 判静态时收紧的方差
    // ---- 航迹失效保护 ----
    double max_p_det = 10.0;   // 合并协方差 P_merge 行列式上限
    double max_p_vv = 1000.0;  // P(4,4) (yaw_rate 方差) 上限
    double max_s_det = 10.0;   // 预门限 S 行列式上限
  };

  ImmUkfJpdafTracker() = default;
  ~ImmUkfJpdafTracker() = default;

  // --------------------------- 参数配置 ---------------------------
  // JPDA 门限 (chi-square)。默认 9.22 对应 99% (2 自由度)。
  void setGammaG(double v) { cfg_.gamma_g = v; }
  // 检测概率 / 门概率
  void setPD(double v) { cfg_.p_d = v; }
  void setPG(double v) { cfg_.p_g = v; }
  // 包围盒关联距离阈值 (m)。默认 5。
  void setBBoxDistanceThres(double v) { cfg_.bbox_distance_thres = v; }
  // 包围盒关联启用的航迹生命周期阈值(帧)
  void setLifeTimeThres(int v) { cfg_.bbox_lifetime_thres = v; }
  // 包围盒朝向/面积变化阈值
  void setBBYawChangeThres(double v) { cfg_.bb_yaw_change_thres = v; }
  void setBBAreaChangeThres(double v) { cfg_.bb_area_change_thres = v; }
  // 数据关联方式开关:    生成不同的新息向量
  //   false(默认) = 波门 + PDA/JPDA 软关联(一个量测可影响多条航迹)
  //   true        = 波门 + 匈牙利一对一硬关联(一个量测只分配给一条航迹)
  void setUseHungarian(bool v) { use_hungarian_ = v; }
  bool useHungarian() const { return use_hungarian_; }

  // 一次性注入全部算法参数; 应在开始处理前调用(此后新建的航迹会继承该配置)。
  void setConfig(const TrackerConfig &cfg) { cfg_ = cfg; }
  const TrackerConfig &config() const { return cfg_; }

  // --------------------------- 主处理函数 ---------------------------
  // 每帧调用一次。
  //   boxes:     本帧检测到的包围盒 (在任意一致坐标系即可)
  //   timestamp: 当前时间戳 (us)。首帧用于初始化,后续帧计算 dt。
  //   ego_dx:    自车在上一帧自车系下的 x 位移 (m)。全局系跟踪时传 0。
  //   ego_dy:    自车在上一帧自车系下的 y 位移 (m)。全局系跟踪时传 0。
  //   ego_dyaw:  自车航向角变化 (rad)。全局系跟踪时传 0。
  void process(const std::vector<Box> &boxes, double timestamp,
               double ego_dx, double ego_dy, double ego_dyaw) {
    // 0) 将 Box 转换为中心点 + 4 角点
    std::vector<MeasInput> track_points = convertBoxes(boxes);
    // 1) 初始化  首帧初始化
    if (!init_) {
      firstFrameInit(track_points, timestamp);
      return;
    }

    double dt = (timestamp - timestamp_) / 1000000.0;
    timestamp_ = timestamp;

    // 量测匹配标记: 0=未匹配, 1=已匹配
    std::vector<int> matching_vec(track_points.size(), 0);

    // ====== 阶段 1: 预测 + 自车补偿 + 量测更新准备 ======
    // 本层不再维护 track_num 状态机: 只标记本帧是否被量测观测,
    // 确认/丢失容忍/删除由外部 TrackLifecycleManager 决定。
    const size_t n_tracks = targets_.size();
    std::vector<Eigen::VectorXd> max_det_z_vec(n_tracks);
    std::vector<Eigen::MatrixXd> max_det_s_vec(n_tracks);
    for (size_t i = 0; i < n_tracks; i++) {
      targets_[i].isVisBB_ = false;
      observed_vec_[i] = 0;

      if (dead_vec_[i]) continue;

      // 防止 UKF 爆炸
      if (targets_[i].P_merge_.determinant() > cfg_.max_p_det ||
          targets_[i].P_merge_(4, 4) > cfg_.max_p_vv) {
        dead_vec_[i] = 1;
        continue;
      }

      // 预测
      targets_[i].predictIMM(dt);
      // 自车运动补偿 (将预测状态从上一帧自车系变换到当前帧自车系)
      targets_[i].compensateEgoMotion(ego_dx, ego_dy, ego_dyaw);
      // 更新 (生成 zPred / S / K)
      targets_[i].updateIMM();

      // pre-gating: 找最大 S
      Eigen::VectorXd max_det_z;
      Eigen::MatrixXd max_det_s;
      findMaxZandS(targets_[i], max_det_z, max_det_s);
      max_det_s = max_det_s * 4;
      double det_s = max_det_s.determinant();
      if (std::isnan(det_s) || det_s > cfg_.max_s_det) {
        dead_vec_[i] = 1;
        continue;
      }
      max_det_z_vec[i] = max_det_z;
      max_det_s_vec[i] = max_det_s;
    }

    // ====== 阶段 2: 数据关联 ======
    //   use_hungarian_ == true  : 匈牙利一对一硬关联
    //   use_hungarian_ == false : 波门 + PDA/JPDA 软关联(原行为)
    std::vector<std::vector<Eigen::VectorXd>> meas_vecs(n_tracks);
    std::vector<std::vector<Eigen::VectorXd>> bbox_vecs(n_tracks);
    // 每条航迹关联到的原始 box 下标 (-1 未关联), Hungarian/PDA 共同填充
    std::vector<int> matched_orig_idx_per_track(n_tracks, -1);
    if (use_hungarian_) {
      hungarianAssociation(track_points, max_det_z_vec, max_det_s_vec,
                           meas_vecs, bbox_vecs, matching_vec,
                           matched_orig_idx_per_track);
    } else {
      for (size_t i = 0; i < n_tracks; i++) {
        if (dead_vec_[i]) continue;
        measurementValidation(track_points, targets_[i], hits_vec_[i] == 0,
                              max_det_z_vec[i], max_det_s_vec[i],
                              meas_vecs[i], bbox_vecs[i], matching_vec,
                              matched_orig_idx_per_track[i]);
      }
    }

    // ====== 阶段 2.5: 把匹配到的 orig_idx 写回 targets_[i].matched_box_idx_ ======
    // hungarianAssociation / measurementValidation 都会把自己关联的
    //  track_points[c].orig_idx 填到 matched_orig_idx_per_track[i],
    //  这里统一转写到 targets_, 供 global_track.h 直接取用, 不再做事后 NN 重找。
    for (size_t i = 0; i < n_tracks; ++i) {
      if (dead_vec_[i]) continue;
      targets_[i].matched_box_idx_ = matched_orig_idx_per_track[i];
    }

    // ====== 阶段 3: 状态更新 ======
    for (size_t i = 0; i < n_tracks; i++) {
      if (dead_vec_[i]) continue;
      const bool second_init = (hits_vec_[i] == 0);
      std::vector<Eigen::VectorXd> &meas_vec = meas_vecs[i];

      // 包围盒关联(完成二次初始化后才启用)
      associateBB(hits_vec_[i] >= 2, bbox_vecs[i], targets_[i]);
      // 包围盒更新
      updateBB(targets_[i]);
      // 静态目标:yaw 不可观,统一置 0
      if (targets_[i].isStatic_) {
        targets_[i].x_merge_(3) = targets_[i].x_cv_(3) =
            targets_[i].x_ctrv_(3) = targets_[i].x_rm_(3) = 0.0;
      }

      // 二次初始化: 用前两帧量测估计初始速度和航向
      if (second_init) {
        if (meas_vec.empty()) {
          dead_vec_[i] = 1;  // 新生航迹未被量测确认,丢弃
          continue;
        }
        // 携带速度的量测优先用于初始化速率/航向
        const int mi = findMeasIndex(track_points, meas_vec[0]);
        secondInit(i, meas_vec[0], dt, mi >= 0 ? track_points[mi].vx : 0.0,
                   mi >= 0 ? track_points[mi].vy : 0.0,
                   mi >= 0 ? track_points[mi].has_velocity : false);
        hits_vec_[i] = 1;
        observed_vec_[i] = 1;
        continue;
      }

      // 匈牙利硬关联 → 标准 UKF 更新 (概率 1, 无 beta 权重);
      // PDA 软关联  → 概率加权更新
      std::vector<double> lambda_vec;
      if (use_hungarian_) {
        filterHardUpdate(targets_[i], meas_vec, lambda_vec);
      } else {
        filterPDA(targets_[i], meas_vec, lambda_vec);
      }
      targets_[i].PostProcessIMMUKF(lambda_vec);

      // 双阶段第 2 阶段: 直接用本帧"关联上该航迹"的量测自带的雷达速度做量测更新。
      // 语义:
      //   - 匈牙利硬关联(单量测) → 直接用该量测的 vx, vy
      //   - PDA/JPDA 软关联(多量测) → 所有关联量测等权平均(简化)
      // 速度量测与位置同坐标系(车身系时即雷达相对速度),
      // 纵向可信度高、横向可信度低,故协方差各向异性。
      // 注: 静止目标跳过速度量测 —— 雷达对静止目标会测出非零噪声(如 1~2 m/s),
      // 喂进 UKF 后 v 会被拉到虚假速度,且航向因静止不可观而乱漂。
      if (!meas_vec.empty()) {
        // 提前静态启发: classifyStatic() 在本帧末尾才做,这里先用
        // 位置稳定度 + 已存活帧数做近似判定,避免等 lifetime > 8 才生效。
        bool likely_static = targets_[i].isStatic_;
        if (!likely_static && hits_vec_[i] >= 1) {
          const double dx = targets_[i].x_merge_(0) - targets_[i].initMeas_(0);
          const double dy = targets_[i].x_merge_(1) - targets_[i].initMeas_(1);
          const double dist = std::sqrt(dx * dx + dy * dy);
          if (dist < cfg_.static_early_dist) likely_static = true;  // 提前启发: 软拦截,不写 isStatic_
        }
        if (!likely_static) {
          double vx_w = 0.0, vy_w = 0.0, w_sum = 0.0;
          for (size_t m = 0; m < meas_vec.size(); ++m) {
            const int mi = findMeasIndex(track_points, meas_vec[m]);
            if (mi < 0 || !track_points[mi].has_velocity) continue;
            vx_w += track_points[mi].vx;
            vy_w += track_points[mi].vy;
            w_sum += 1.0;
          }
          if (w_sum > 0.0) {
            vx_w /= w_sum; vy_w /= w_sum;
            const double sp = std::hypot(vx_w, vy_w);
            // 速度必须在可信区间内才喂进 UKF:
            //   低于 cfg_.vel_min → 静止目标的雷达噪声(常见 1~3 m/s),方向不可观;
            //   高于 cfg_.vel_max → 异常量测。
            if (sp >= cfg_.vel_min && sp <= cfg_.vel_max) {
              targets_[i].UpdateVelocityAll(vx_w, vy_w, 0.8, 2.5);
            }
          }
        }
      }

      // 航迹成熟度与本帧观测标志(供航迹管理器统计命中/丢失)
      observed_vec_[i] = meas_vec.empty() ? 0 : 1;
      if (observed_vec_[i]) ++hits_vec_[i];

      // 速度历史
      double target_velo = targets_[i].x_merge_(2);
      targets_[i].velo_history_.push_back(target_velo);
      if (targets_[i].velo_history_.size() == 4)
        targets_[i].velo_history_.erase(targets_[i].velo_history_.begin());
    }

    // 过分割合并
    mergeOverSegmentation();

    // 为未匹配量测创建新航迹
    createNewTracks(track_points, matching_vec, timestamp);

    // 静/动分类
    classifyStatic();

    // 回收已消亡航迹,避免长期运行 targets_ 无限增长
    pruneDeadTracks();

    // 更新上一帧自车航向
    ego_pre_yaw_ = ego_yaw_;
    ego_yaw_ += ego_dyaw;
  }

  // --------------------------- 获取所有航迹 ---------------------------
  std::vector<TrackState> getActiveTracks() const {
    std::vector<TrackState> result;
    result.reserve(targets_.size());
    for (size_t i = 0; i < targets_.size(); i++) {
      TrackState ts;
      ts.id = track_id_vec_[i];
      ts.x = targets_[i].x_merge_(0);
      ts.y = targets_[i].x_merge_(1);
      ts.v = targets_[i].x_merge_(2);
      ts.yaw = targets_[i].x_merge_(3);
      ts.yaw_rate = targets_[i].x_merge_(4);
      ts.observed = (observed_vec_[i] != 0);
      ts.is_static = targets_[i].isStatic_;
      ts.matched_box_idx = targets_[i].matched_box_idx_;  // 本帧关联的原始 box 下标
      ts.has_bbox = targets_[i].isVisBB_;
      ts.bbox = targets_[i].BBox_;
      ts.bbox_yaw = targets_[i].bb_yaw_;
      result.push_back(ts);
    }
    return result;
  }

  // --------------------------- 状态查询 ---------------------------
  bool isInitialized() const { return init_; }
  // 当前存活航迹数(每帧结束会回收已消亡航迹,因此不会随时间增长)
  size_t trackCount() const { return targets_.size(); }

  // 按稳定 id 删除航迹(由外部航迹管理器在判定生命周期结束后调用)
  void removeTracks(const std::vector<int> &ids) {
    if (ids.empty()) return;
    compactTracks(&ids);
  }

  // 重置 (重新上电/切换场景时调用)
  void reset() {
    init_ = false;
    timestamp_ = 0;
    ego_yaw_ = 0;
    ego_pre_yaw_ = 0;
    targets_.clear();
    hits_vec_.clear();
    observed_vec_.clear();
    dead_vec_.clear();
    track_id_vec_.clear();
    next_track_id_ = 0;
  }

 private:
  // ========================== 内部状态 ==========================
  bool init_ = false;
  double timestamp_ = 0;
  double ego_yaw_ = 0;
  double ego_pre_yaw_ = 0;

  std::vector<UKF> targets_;
  // 与 targets_ 一一对应的辅助数组
  //   hits_vec_:     成功量测更新次数(0 表示刚创建,尚需二次初始化)
  //   observed_vec_: 本帧是否被量测更新(1=是,0=纯预测)
  //   dead_vec_:     本帧算法失效待移除(1=移除,0=正常)
  std::vector<int> hits_vec_;
  std::vector<unsigned char> observed_vec_;
  std::vector<unsigned char> dead_vec_;
  // 与 targets_ 一一对应的稳定航迹 id(从 0 单调递增,航迹回收后不复用)
  std::vector<int> track_id_vec_;
  int next_track_id_ = 0;

  // 数据关联方式: false=PDA/JPDA 软关联, true=匈牙利一对一硬关联
  bool use_hungarian_ = false;

  // 算法参数(门限/噪声/阈值), 由 setConfig / ROS 参数注入
  TrackerConfig cfg_;

  // ========================== Box -> MeasInput 转换 ==========================
  static std::vector<MeasInput> convertBoxes(const std::vector<Box> &boxes) {
    std::vector<MeasInput> result;
    result.reserve(boxes.size());
    for (size_t i = 0; i < boxes.size(); ++i) {
      MeasInput m;
      m.orig_idx = static_cast<int>(i);
      m.cx = boxes[i].position.x();
      m.cy = boxes[i].position.y();
      m.vx = boxes[i].velocity.x();
      m.vy = boxes[i].velocity.y();
      m.has_velocity = boxes[i].has_velocity;

      // 从 Box 的 position + dimension + quaternion 生成 4 个底面角点
      // Box 中心 (cx, cy),半尺寸 (dx/2, dy/2),绕 z 轴旋转 yaw
      float half_dx = boxes[i].dimension.x() * 0.5f;
      float half_dy = boxes[i].dimension.y() * 0.5f;
      // 提取 yaw (绕 z 轴)
      Eigen::Vector3f euler = boxes[i].quaternion.toRotationMatrix().eulerAngles(0, 1, 2);
      float yaw = euler.z();

      // 4 个角点的局部坐标 (逆时针): (-hdx,-hdy), (hdx,-hdy), (hdx,hdy), (-hdx,hdy)
      float local_x[4] = {-half_dx, half_dx, half_dx, -half_dx};
      float local_y[4] = {-half_dy, -half_dy, half_dy, half_dy};
      float c = std::cos(yaw), s = std::sin(yaw);
      for (int k = 0; k < 4; k++) {
        m.corner_x[k] = m.cx + c * local_x[k] - s * local_y[k];
        m.corner_y[k] = m.cy + s * local_x[k] + c * local_y[k];
      }
      result.push_back(m);
    }
    return result;
  }

  // 定位与该 2 维量测同中心的下标;找不到返回 -1。
  // 二次初始化时每航迹只有一个候选量测,用它把速度信息带进 secondInit。
  static int findMeasIndex(const std::vector<MeasInput> &pts,
                           const Eigen::VectorXd &z) {
    if (z.size() < 2) return -1;
    for (size_t k = 0; k < pts.size(); ++k) {
      if (std::fabs(pts[k].cx - z(0)) < 1e-6 &&
          std::fabs(pts[k].cy - z(1)) < 1e-6)
        return static_cast<int>(k);
    }
    return -1;
  }

  // 把当前的噪声参数注入新建的 UKF 实例(UKF 构造时使用自身默认值)。
  void applyUKFConfig(UKF &u) const {
    u.std_a_cv_ = cfg_.std_a_cv;
    u.std_a_ctrv_ = cfg_.std_a_ctrv;
    u.std_a_rm_ = cfg_.std_a_rm;
    u.std_cv_yawdd_ = cfg_.std_yawdd_cv;
    u.std_ctrv_yawdd_ = cfg_.std_yawdd_ctrv;
    u.std_rm_yawdd_ = cfg_.std_yawdd_rm;
    u.std_laspx_ = cfg_.std_laspx;
    u.std_laspy_ = cfg_.std_laspy;
  }

  // ========================== 首帧初始化 ==========================
  void firstFrameInit(const std::vector<MeasInput> &track_points,
                      double timestamp) {
    for (size_t i = 0; i < track_points.size(); i++) {
      double px = track_points[i].cx;
      double py = track_points[i].cy;

      Eigen::VectorXd init_meas = Eigen::VectorXd(2);
      init_meas << px, py;

      UKF ukf;
      applyUKFConfig(ukf);
      ukf.Initialize(init_meas, timestamp);
      targets_.push_back(ukf);
      hits_vec_.push_back(0);
      observed_vec_.push_back(1);  // 由本帧量测诞生
      dead_vec_.push_back(0);
      track_id_vec_.push_back(next_track_id_++);
    }
    timestamp_ = timestamp;
    ego_pre_yaw_ = ego_yaw_;
    init_ = true;
  }

  // ========================== 找最大 S ==========================
  static void findMaxZandS(const UKF &target,
                           Eigen::VectorXd &max_det_z,
                           Eigen::MatrixXd &max_det_s) {
    double cv_det = target.lS_cv_.determinant();
    double ctrv_det = target.lS_ctrv_.determinant();
    double rm_det = target.lS_rm_.determinant();
    if (cv_det > ctrv_det) {
      if (cv_det > rm_det) {
        max_det_z = target.zPredCVl_;
        max_det_s = target.lS_cv_;
      } else {
        max_det_z = target.zPredRMl_;
        max_det_s = target.lS_rm_;
      }
    } else {
      if (ctrv_det > rm_det) {
        max_det_z = target.zPredCTRVl_;
        max_det_s = target.lS_ctrv_;
      } else {
        max_det_z = target.zPredRMl_;
        max_det_s = target.lS_rm_;
      }
    }
  }

  // ========================== 匈牙利一对一关联 ==========================
  // 匈牙利算法(最小代价指派),要求行数 <= 列数。
  // 返回 assign[row] = col,未分配为 -1。
  static std::vector<int> solveAssignment(
      const std::vector<std::vector<double>> &cost) {
    const int n = static_cast<int>(cost.size());
    if (n == 0) return {};
    const int m = static_cast<int>(cost[0].size());
    std::vector<double> u(n + 1, 0.0), v(m + 1, 0.0);
    std::vector<int> p(m + 1, 0), way(m + 1, 0);
    for (int i = 1; i <= n; ++i) {
      p[0] = i;
      int j0 = 0;
      std::vector<double> minv(m + 1, std::numeric_limits<double>::max());
      std::vector<char> used(m + 1, 0);
      do {
        used[j0] = 1;
        const int i0 = p[j0];
        int j1 = 0;
        double delta = std::numeric_limits<double>::max();
        for (int j = 1; j <= m; ++j) {
          if (used[j]) continue;
          const double cur = cost[i0 - 1][j - 1] - u[i0] - v[j];
          if (cur < minv[j]) {
            minv[j] = cur;
            way[j] = j0;
          }
          if (minv[j] < delta) {
            delta = minv[j];
            j1 = j;
          }
        }
        for (int j = 0; j <= m; ++j) {
          if (used[j]) {
            u[p[j]] += delta;
            v[j] -= delta;
          } else {
            minv[j] -= delta;
          }
        }
        j0 = j1;
      } while (p[j0] != 0);
      do {
        const int j1 = way[j0];
        p[j0] = p[j1];
        j0 = j1;
      } while (j0);
    }
    std::vector<int> assign(n, -1);
    for (int j = 1; j <= m; ++j)
      if (p[j] > 0 && p[j] <= n) assign[p[j] - 1] = j - 1;
    return assign;
  }

  static Eigen::VectorXd makeMeas(const MeasInput &pt) {
    Eigen::VectorXd meas(2);
    meas << pt.cx, pt.cy;
    return meas;
  }

  // 包围盒角点量测 (10 维: cx, cy, 4×corner_x, 4×corner_y)
  static Eigen::VectorXd makeBBoxMeas(const MeasInput &pt) {
    Eigen::VectorXd bbox(10);
    bbox << pt.cx, pt.cy,
        pt.corner_x[0], pt.corner_y[0],
        pt.corner_x[1], pt.corner_y[1],
        pt.corner_x[2], pt.corner_y[2],
        pt.corner_x[3], pt.corner_y[3];
    return bbox;
  }

  // 匈牙利数据关联: 以最大 S 模型的 NIS 构造代价阵。
  // 前置门限过滤: 每条航迹先筛出 NIS < cfg_.gamma_g 的候选量测,
  // 只有候选集非空的航迹才进入匈牙利算法。
  // 一个量测最多分配给一条航迹;未分配量测留给 createNewTracks 新建航迹。
  void hungarianAssociation(const std::vector<MeasInput> &points,
                            const std::vector<Eigen::VectorXd> &max_det_z_vec,
                            const std::vector<Eigen::MatrixXd> &max_det_s_vec,
                            std::vector<std::vector<Eigen::VectorXd>> &meas_vecs,
                            std::vector<std::vector<Eigen::VectorXd>> &bbox_vecs,
                            std::vector<int> &matching_vec,
                            std::vector<int> &matched_orig_idx_per_track) {
    // ====== Step 1: 前置门限过滤,同时构造稀疏代价矩阵 ======
    // rows: 有至少一个候选量测的活跃航迹索引
    // cand[r]: 第 r 条航迹的候选 (量测索引, NIS) 对
    std::vector<int> rows;
    struct Cand { int meas_idx; double nis; };
    std::vector<std::vector<Cand>> cand;
    rows.reserve(targets_.size());
    cand.reserve(targets_.size());

    const double kForbidden = 1e9;
    for (size_t i = 0; i < targets_.size(); ++i) {
      if (dead_vec_[i]) continue;
      const Eigen::MatrixXd s_inv = max_det_s_vec[i].inverse();
      std::vector<Cand> ci;
      for (size_t c = 0; c < points.size(); ++c) {
        const Eigen::VectorXd diff = makeMeas(points[c]) - max_det_z_vec[i];
        const double nis = diff.transpose() * s_inv * diff;
        if (nis < cfg_.gamma_g) ci.push_back({static_cast<int>(c), nis});
      }
      if (!ci.empty()) {
        rows.push_back(static_cast<int>(i));
        cand.push_back(std::move(ci));
      }
    }

    const int n = static_cast<int>(rows.size());
    const int m = static_cast<int>(points.size());
    if (n == 0 || m == 0) return;

    // ====== Step 2: 从候选集填代价矩阵 ======
    // 门内量测用真实 NIS,其余用 kForbidden 占位;
    // 补伪列使列数 >= 行数,分配到伪列即视为未匹配。
    const int m2 = std::max(n, m);
    std::vector<std::vector<double>> cost(n,
                                         std::vector<double>(m2, kForbidden));
    for (int r = 0; r < n; ++r) {
      for (const Cand &cc : cand[r]) {
        cost[r][cc.meas_idx] = cc.nis;
      }
    }

    const std::vector<int> assign = solveAssignment(cost);
    for (int r = 0; r < n; ++r) {
      const int c = assign[r];
      if (c < 0 || c >= m) continue;  // 未匹配或分配到伪列
      // 匈牙利必然给每行分配一列;候选集之间可能冲突,
      // 被其他行抢走的量测对应列会是 kForbidden,此处显式拒绝。
      if (cost[r][c] >= kForbidden) continue;
      const int ti = rows[r];
      meas_vecs[ti].push_back(makeMeas(points[c]));
      bbox_vecs[ti].push_back(makeBBoxMeas(points[c]));
      if (matching_vec[c] == 0) targets_[ti].lifetime_++;
      matching_vec[c] = 1;
      matched_orig_idx_per_track[ti] = points[c].orig_idx;  // 记录这条航迹关联了哪个 box
    }
  }

  // ========================== 量测门限与有效量测收集 ==========================
  void measurementValidation(const std::vector<MeasInput> &track_points,
                             UKF &target, bool second_init,
                             const Eigen::VectorXd &max_det_z,
                             const Eigen::MatrixXd &max_det_s,
                             std::vector<Eigen::VectorXd> &meas_vec,
                             std::vector<Eigen::VectorXd> &bbox_vec,
                             std::vector<int> &matching_vec,
                             int &matched_orig_idx) {
    double smallest_nis = 999;
    Eigen::VectorXd smallest_meas = Eigen::VectorXd(2);
    int smallest_idx = -1;  // second_init / 门内量测最小 NIS 的 box 原始下标
    bool second_init_done = false;

    for (size_t i = 0; i < track_points.size(); i++) {
      const Eigen::VectorXd meas = makeMeas(track_points[i]);
      const Eigen::VectorXd bbox = makeBBoxMeas(track_points[i]);

      Eigen::VectorXd diff = meas - max_det_z;
      double nis = diff.transpose() * max_det_s.inverse() * diff;

      if (nis < cfg_.gamma_g) {
        if (matching_vec[i] == 0) target.lifetime_++;

        if (second_init) {
          if (nis < smallest_nis) {
            smallest_nis = nis;
            smallest_meas = meas;
            smallest_idx = track_points[i].orig_idx;
            matching_vec[i] = 1;
            second_init_done = true;
          }
        } else {
          meas_vec.push_back(meas);
          bbox_vec.push_back(bbox);
          matching_vec[i] = 1;
          // 正常 PDA 模式: 门内可能多个量测,取第一个(或 NIS 最小)作为主匹配
          if (smallest_idx < 0 || nis < smallest_nis) {
            smallest_nis = nis;
            smallest_idx = track_points[i].orig_idx;
          }
        }
      }
    }
    if (second_init_done) meas_vec.push_back(smallest_meas);
    matched_orig_idx = smallest_idx;  // 这条航迹的"主匹配" box 下标
  }

  // ========================== 匈牙利硬关联下的标准 UKF 更新 ==========================
  // 匈牙利一对一关联意味着: 若 meas_vec 非空, 该量测即真实目标 (概率 = 1),
  // 直接做标准 KF 更新 x += K*(z - z_pred), P -= K*S*Kᵀ;
  // 若 meas_vec 为空, 则本帧无量测, x 不变, P 保持预测值 (不额外 beta_zero 膨胀).
  // lambda 取三个模型各自的真实高斯似然 p(z|model), IMM 据此调整模型概率。
  void filterHardUpdate(UKF &target, const std::vector<Eigen::VectorXd> &meas_vec,
                        std::vector<double> &lambda_vec) {
    const bool has_meas = !meas_vec.empty();

    // 各模型新息 diff (无量测时 diff 保持零向量, 不参与更新)
    Eigen::VectorXd diff_cv = Eigen::VectorXd::Zero(2);
    Eigen::VectorXd diff_ctrv = Eigen::VectorXd::Zero(2);
    Eigen::VectorXd diff_rm = Eigen::VectorXd::Zero(2);
    if (has_meas) {
      diff_cv = meas_vec[0] - target.zPredCVl_;
      diff_ctrv = meas_vec[0] - target.zPredCTRVl_;
      diff_rm = meas_vec[0] - target.zPredRMl_;
    }

    // ====== 状态更新 ======
    if (has_meas) {
      target.x_cv_ = target.x_cv_ + target.K_cv_ * diff_cv;
      target.x_ctrv_ = target.x_ctrv_ + target.K_ctrv_ * diff_ctrv;
      target.x_rm_ = target.x_rm_ + target.K_rm_ * diff_rm;
      while (target.x_cv_(3) > M_PI) target.x_cv_(3) -= 2. * M_PI;
      while (target.x_cv_(3) < -M_PI) target.x_cv_(3) += 2. * M_PI;
      while (target.x_ctrv_(3) > M_PI) target.x_ctrv_(3) -= 2. * M_PI;
      while (target.x_ctrv_(3) < -M_PI) target.x_ctrv_(3) += 2. * M_PI;
      while (target.x_rm_(3) > M_PI) target.x_rm_(3) -= 2. * M_PI;
      while (target.x_rm_(3) < -M_PI) target.x_rm_(3) += 2. * M_PI;
    }

    // ====== 协方差更新 ======
    if (has_meas) {
      // 标准 KF: P_post = P_pre - K·S·Kᵀ
      target.P_cv_ = target.P_cv_ - target.K_cv_ * target.lS_cv_ * target.K_cv_.transpose();
      target.P_ctrv_ = target.P_ctrv_ - target.K_ctrv_ * target.lS_ctrv_ * target.K_ctrv_.transpose();
      target.P_rm_ = target.P_rm_ - target.K_rm_ * target.lS_rm_ * target.K_rm_.transpose();
    }
    // 无量测: P 保持预测值 (上一帧 predictIMM 已经膨胀过, 这里不再改)

    // ====== 似然 ======
    double lambda_cv, lambda_ctrv, lambda_rm;
    if (has_meas) {
      // 真实高斯似然 p(z|x) = 1/√(2π|S|) · exp(-0.5 * diffᵀS⁻¹diff)
      const double e_cv    = std::exp(-0.5 * diff_cv.transpose()    * target.lS_cv_.inverse()    * diff_cv);
      const double e_ctrv  = std::exp(-0.5 * diff_ctrv.transpose()  * target.lS_ctrv_.inverse()  * diff_ctrv);
      const double e_rm    = std::exp(-0.5 * diff_rm.transpose()    * target.lS_rm_.inverse()    * diff_rm);
      lambda_cv   = e_cv   / std::sqrt(2. * M_PI * target.lS_cv_.determinant());
      lambda_ctrv = e_ctrv / std::sqrt(2. * M_PI * target.lS_ctrv_.determinant());
      lambda_rm   = e_rm   / std::sqrt(2. * M_PI * target.lS_rm_.determinant());
    } else {
      // 无量测: 给三个模型相同的常数似然, IMM 概率在本轮内保持不变
      lambda_cv = lambda_ctrv = lambda_rm = 1.0;
    }
    lambda_vec.push_back(lambda_cv);
    lambda_vec.push_back(lambda_ctrv);
    lambda_vec.push_back(lambda_rm);
  }

  // ========================== PDA 滤波 ==========================
  void filterPDA(UKF &target, const std::vector<Eigen::VectorXd> &meas_vec,
                 std::vector<double> &lambda_vec) {
    double num_meas = meas_vec.size();
    double b = 2 * num_meas * (1 - cfg_.p_d * cfg_.p_g) / (cfg_.gamma_g * cfg_.p_d);

    double e_cv_sum = 0, e_ctrv_sum = 0, e_rm_sum = 0;
    std::vector<double> e_cv_vec, e_ctrv_vec, e_rm_vec;
    std::vector<Eigen::VectorXd> diff_cv_vec, diff_ctrv_vec, diff_rm_vec;

    for (int i = 0; i < num_meas; i++) {
      Eigen::VectorXd diff_cv = meas_vec[i] - target.zPredCVl_;
      Eigen::VectorXd diff_ctrv = meas_vec[i] - target.zPredCTRVl_;
      Eigen::VectorXd diff_rm = meas_vec[i] - target.zPredRMl_;
      diff_cv_vec.push_back(diff_cv);
      diff_ctrv_vec.push_back(diff_ctrv);
      diff_rm_vec.push_back(diff_rm);

      double e_cv = std::exp(-0.5 * diff_cv.transpose() * target.lS_cv_.inverse() * diff_cv);
      double e_ctrv = std::exp(-0.5 * diff_ctrv.transpose() * target.lS_ctrv_.inverse() * diff_ctrv);
      double e_rm = std::exp(-0.5 * diff_rm.transpose() * target.lS_rm_.inverse() * diff_rm);
      e_cv_vec.push_back(e_cv);
      e_ctrv_vec.push_back(e_ctrv);
      e_rm_vec.push_back(e_rm);
      e_cv_sum += e_cv;
      e_ctrv_sum += e_ctrv;
      e_rm_sum += e_rm;
    }

    double beta_cv_zero = b / (b + e_cv_sum);
    double beta_ctrv_zero = b / (b + e_ctrv_sum);
    double beta_rm_zero = b / (b + e_rm_sum);

    std::vector<double> beta_cv, beta_ctrv, beta_rm;
    for (int i = 0; i < num_meas; i++) {
      beta_cv.push_back(e_cv_vec[i] / (b + e_cv_sum));
      beta_ctrv.push_back(e_ctrv_vec[i] / (b + e_ctrv_sum));
      beta_rm.push_back(e_rm_vec[i] / (b + e_rm_sum));
    }

    Eigen::VectorXd sigma_x_cv = Eigen::VectorXd::Zero(2);
    Eigen::VectorXd sigma_x_ctrv = Eigen::VectorXd::Zero(2);
    Eigen::VectorXd sigma_x_rm = Eigen::VectorXd::Zero(2);
    for (int i = 0; i < num_meas; i++) {
      sigma_x_cv += beta_cv[i] * diff_cv_vec[i];
      sigma_x_ctrv += beta_ctrv[i] * diff_ctrv_vec[i];
      sigma_x_rm += beta_rm[i] * diff_rm_vec[i];
    }

    Eigen::MatrixXd sigma_p_cv = Eigen::MatrixXd::Zero(2, 2);
    Eigen::MatrixXd sigma_p_ctrv = Eigen::MatrixXd::Zero(2, 2);
    Eigen::MatrixXd sigma_p_rm = Eigen::MatrixXd::Zero(2, 2);
    for (int i = 0; i < num_meas; i++) {
      sigma_p_cv += beta_cv[i] * diff_cv_vec[i] * diff_cv_vec[i].transpose() - sigma_x_cv * sigma_x_cv.transpose();
      sigma_p_ctrv += beta_ctrv[i] * diff_ctrv_vec[i] * diff_ctrv_vec[i].transpose() - sigma_x_ctrv * sigma_x_ctrv.transpose();
      sigma_p_rm += beta_rm[i] * diff_rm_vec[i] * diff_rm_vec[i].transpose() - sigma_x_rm * sigma_x_rm.transpose();
    }

    // 更新状态
    target.x_cv_ = target.x_cv_ + target.K_cv_ * sigma_x_cv;
    target.x_ctrv_ = target.x_ctrv_ + target.K_ctrv_ * sigma_x_ctrv;
    target.x_rm_ = target.x_rm_ + target.K_rm_ * sigma_x_rm;
    while (target.x_cv_(3) > M_PI) target.x_cv_(3) -= 2. * M_PI;
    while (target.x_cv_(3) < -M_PI) target.x_cv_(3) += 2. * M_PI;
    while (target.x_ctrv_(3) > M_PI) target.x_ctrv_(3) -= 2. * M_PI;
    while (target.x_ctrv_(3) < -M_PI) target.x_ctrv_(3) += 2. * M_PI;
    while (target.x_rm_(3) > M_PI) target.x_rm_(3) -= 2. * M_PI;
    while (target.x_rm_(3) < -M_PI) target.x_rm_(3) += 2. * M_PI;

    // 更新协方差
    if (num_meas != 0) {
      target.P_cv_ = beta_cv_zero * target.P_cv_ +
                     (1 - beta_cv_zero) * (target.P_cv_ - target.K_cv_ * target.lS_cv_ * target.K_cv_.transpose()) +
                     target.K_cv_ * sigma_p_cv * target.K_cv_.transpose();
      target.P_ctrv_ = beta_ctrv_zero * target.P_ctrv_ +
                       (1 - beta_ctrv_zero) * (target.P_ctrv_ - target.K_ctrv_ * target.lS_ctrv_ * target.K_ctrv_.transpose()) +
                       target.K_ctrv_ * sigma_p_ctrv * target.K_ctrv_.transpose();
      target.P_rm_ = beta_rm_zero * target.P_rm_ +
                     (1 - beta_rm_zero) * (target.P_rm_ - target.K_rm_ * target.lS_rm_ * target.K_rm_.transpose()) +
                     target.K_rm_ * sigma_p_rm * target.K_rm_.transpose();
    } else {
      // 无量测: 没有新信息, P 保持预测值 (与 filterHardUpdate 行为一致)
    }

    // 计算 lambda (似然)
    Eigen::VectorXd max_det_z;
    Eigen::MatrixXd max_det_s;
    findMaxZandS(target, max_det_z, max_det_s);
    double vk = M_PI * std::sqrt(cfg_.gamma_g * max_det_s.determinant());

    double lambda_cv, lambda_ctrv, lambda_rm;
    if (num_meas != 0) {
      lambda_cv = (1 - cfg_.p_g * cfg_.p_d) / std::pow(vk, num_meas) +
                  cfg_.p_d * std::pow(vk, 1 - num_meas) * e_cv_sum /
                      (num_meas * std::sqrt(2 * M_PI * target.lS_cv_.determinant()));
      lambda_ctrv = (1 - cfg_.p_g * cfg_.p_d) / std::pow(vk, num_meas) +
                    cfg_.p_d * std::pow(vk, 1 - num_meas) * e_ctrv_sum /
                        (num_meas * std::sqrt(2 * M_PI * target.lS_ctrv_.determinant()));
      lambda_rm = (1 - cfg_.p_g * cfg_.p_d) / std::pow(vk, num_meas) +
                  cfg_.p_d * std::pow(vk, 1 - num_meas) * e_rm_sum /
                      (num_meas * std::sqrt(2 * M_PI * target.lS_rm_.determinant()));
    } else {
      lambda_cv = (1 - cfg_.p_g * cfg_.p_d) / std::pow(vk, num_meas);
      lambda_ctrv = (1 - cfg_.p_g * cfg_.p_d) / std::pow(vk, num_meas);
      lambda_rm = (1 - cfg_.p_g * cfg_.p_d) / std::pow(vk, num_meas);
    }
    lambda_vec.push_back(lambda_cv);
    lambda_vec.push_back(lambda_ctrv);
    lambda_vec.push_back(lambda_rm);
  }

  // ========================== 二次初始化 ==========================
  // 完全取消两帧位移定航向,统一用量测自带的速度矢量初始化:
  //   - 速度在 [V_MIN, 40] 区间 → 直接用 (vx, vy) 定速率和航向;
  //   - 速度低于 V_MIN(静止或雷达噪声) → 速度置零,航向给默认垂直航向 π/2;
  //   - 无速度或超上限 → 同上静止处理,避免位移方向产生伪航向。
  // 静止目标默认占位航向(无物理意义, 后续由包围盒朝向覆盖)
  static constexpr double kStaticYawDefault = 0.0;

  void secondInit(size_t idx, const Eigen::VectorXd &meas, double dt,
                  double vx, double vy, bool has_velocity) {
    UKF &target = targets_[idx];
    target.initMeas_ << target.x_merge_(0), target.x_merge_(1);

    double target_x = meas(0);
    double target_y = meas(1);
    double target_v = 0.0;
    double target_yaw = kStaticYawDefault;  // 静止默认垂直航向

    // 速度量测在合理区间内直接采信;否则按静止处理
    if (has_velocity) {
      const double speed = std::hypot(vx, vy);
      if (speed >= cfg_.vel_min && speed <= cfg_.vel_max) {
        target_v = speed;
        target_yaw = std::atan2(vy, vx);
      } else {
        target_v = 0.0;
        target_yaw = kStaticYawDefault;
      }
    }
    // has_velocity == false → 同样按静止默认

    while (target_yaw > M_PI) target_yaw -= 2. * M_PI;
    while (target_yaw < -M_PI) target_yaw += 2. * M_PI;

    target.x_merge_(0) = target.x_cv_(0) = target.x_ctrv_(0) = target.x_rm_(0) = target_x;
    target.x_merge_(1) = target.x_cv_(1) = target.x_ctrv_(1) = target.x_rm_(1) = target_y;
    target.x_merge_(2) = target.x_cv_(2) = target.x_ctrv_(2) = target.x_rm_(2) = target_v;
    target.x_merge_(3) = target.x_cv_(3) = target.x_ctrv_(3) = target.x_rm_(3) = target_yaw;

    // 成熟度由调用方 process() 维护,这里不再改状态机
  }

  // ========================== 包围盒关联 ==========================
  // established: 航迹是否已完成二次初始化(供生命周期阈值判断),不再是 track_num。
  void associateBB(bool established, const std::vector<Eigen::VectorXd> &bbox_vec,
                   UKF &target) {
    if (bbox_vec.empty()) return;

    // 静态目标放宽 lifetime 门槛:静止目标更依赖包围盒几何朝向来确定航向
    const int bb_lifetime_thres = target.isStatic_ ? 1 : cfg_.bbox_lifetime_thres;
    if (established && target.lifetime_ > bb_lifetime_thres) {
      std::vector<double> nearest_bbox;
      int min_dist = 999;
      getNearestEuclidBBox(target, bbox_vec, nearest_bbox, min_dist);
      if (min_dist < cfg_.bbox_distance_thres) {
        pcl::PointCloud<pcl::PointXYZ> bbox;
        pcl::PointXYZ o;
        for (int i = 0; i < 2; i++) {
          double height = (i == 0) ? -1.73 : 0;
          for (int j = 0; j < 4; j++) {
            o.x = nearest_bbox[2 + j * 2];
            o.y = nearest_bbox[3 + j * 2];
            o.z = height;
            bbox.push_back(o);
          }
        }
        target.isVisBB_ = true;
        target.BBox_ = bbox;
      }
    }
  }

  static void getNearestEuclidBBox(const UKF &target,
                                   const std::vector<Eigen::VectorXd> &bbox_vec,
                                   std::vector<double> &bbox_out,
                                   int &min_dist) {
    int min_ind = 0;
    double px = target.x_merge_(0);
    double py = target.x_merge_(1);
    for (size_t i = 0; i < bbox_vec.size(); i++) {
      double meas_x = bbox_vec[i](0);
      double meas_y = bbox_vec[i](1);
      double dist = std::sqrt((px - meas_x) * (px - meas_x) +
                              (py - meas_y) * (py - meas_y));
      if (dist < min_dist) {
        min_dist = static_cast<int>(dist);
        min_ind = i;
      }
    }
    for (int i = 0; i < 10; i++) {
      bbox_out.push_back(bbox_vec[min_ind](i));
    }
  }

  // ========================== 包围盒更新 ==========================
  void updateBB(UKF &target) {
    if (!target.isVisBB_) return;
    if (target.bestBBox_.empty()) {
      target.bestBBox_ = target.BBox_;
      target.bestYaw_ = getBBoxYaw(target);
      return;
    }

    Eigen::VectorXd cp = getCpFromBbox(target.BBox_);
    Eigen::VectorXd best_cp = getCpFromBbox(target.bestBBox_);
    Eigen::VectorXd dt_cp = cp - best_cp;
    double yaw = getBBoxYaw(target);

    double area = getBboxArea(target.BBox_);
    double best_area = getBboxArea(target.bestBBox_);
    double delta_area = area - best_area;

    if (delta_area < 0) {
      updateVisBoxArea(target, dt_cp);
    } else if (delta_area > 0) {
      target.bestBBox_ = target.BBox_;
    }

    double current_yaw = getBBoxYaw(target);
    double diff_yaw = yaw - current_yaw;

    if (std::fabs(diff_yaw) > cfg_.bb_yaw_change_thres) {
      // 偏航变化过大,保持上一帧朝向
    } else if (std::fabs(diff_yaw) < cfg_.bb_yaw_change_thres) {
      bool is_vis = true;
      updateBoxYaw(target, cp, diff_yaw, is_vis);
      is_vis = false;
      updateBoxYaw(target, cp, diff_yaw, is_vis);
      target.bestYaw_ = yaw;
    }
    target.bb_yaw_ = yaw;
  }

  // ---- 包围盒几何辅助 ----
  static Eigen::VectorXd getCpFromBbox(const pcl::PointCloud<pcl::PointXYZ> &bBox) {
    // 与原始实现一致: 用对角线 p2-p4 分割四边形为两个三角形,
    // 按三角形面积加权求重心
    pcl::PointXYZ p1 = bBox[0];
    pcl::PointXYZ p2 = bBox[1];
    pcl::PointXYZ p3 = bBox[2];
    pcl::PointXYZ p4 = bBox[3];
    double S1 = ((p4.x - p2.x) * (p1.y - p2.y) - (p4.y - p2.y) * (p1.x - p2.x)) / 2;
    double S2 = ((p4.x - p2.x) * (p2.y - p3.y) - (p4.y - p2.y) * (p2.x - p3.x)) / 2;
    double cx = p1.x + (p3.x - p1.x) * S1 / (S1 + S2);
    double cy = p1.y + (p3.y - p1.y) * S1 / (S1 + S2);
    Eigen::VectorXd cp(2);
    cp << cx, cy;
    return cp;
  }

  static double getBboxArea(const pcl::PointCloud<pcl::PointXYZ> &bBox) {
    pcl::PointXYZ p1 = bBox[0];
    pcl::PointXYZ p2 = bBox[1];
    pcl::PointXYZ p3 = bBox[2];
    pcl::PointXYZ p4 = bBox[3];
    double tri1 = 0.5 * std::fabs((p1.x - p3.x) * (p2.y - p3.y) - (p2.x - p3.x) * (p1.y - p3.y));
    double tri2 = 0.5 * std::fabs((p1.x - p4.x) * (p3.y - p4.y) - (p3.x - p4.x) * (p1.y - p4.y));
    return tri1 + tri2;
  }

  static double getBBoxYaw(const UKF &target) {
    pcl::PointCloud<pcl::PointXYZ> bBox = target.BBox_;
    pcl::PointXYZ p1 = bBox[0];
    pcl::PointXYZ p2 = bBox[1];
    pcl::PointXYZ p3 = bBox[2];
    double dist1 = std::sqrt((p1.x - p2.x) * (p1.x - p2.x) + (p1.y - p2.y) * (p1.y - p2.y));
    double dist2 = std::sqrt((p3.x - p2.x) * (p3.x - p2.x) + (p3.y - p2.y) * (p3.y - p2.y));
    double yaw;
    if (dist1 > dist2) {
      yaw = std::atan2(p1.y - p2.y, p1.x - p2.x);
    } else {
      yaw = std::atan2(p3.y - p2.y, p3.x - p2.x);
    }
    double ukf_yaw = target.x_merge_(3);
    double diff_yaw = std::fabs(yaw - ukf_yaw);
    if (diff_yaw < M_PI * 0.5) {
      return yaw;
    } else {
      yaw += M_PI;
      while (yaw > M_PI) yaw -= 2. * M_PI;
      while (yaw < -M_PI) yaw += 2. * M_PI;
      return yaw;
    }
  }

  static void updateVisBoxArea(UKF &target, const Eigen::VectorXd &dt_cp) {
    double area = getBboxArea(target.bestBBox_);
    for (size_t i = 0; i < target.BBox_.size(); i++) {
      target.BBox_[i].x = target.bestBBox_[i].x + dt_cp(0);
      target.BBox_[i].y = target.bestBBox_[i].y + dt_cp(1);
    }
    // (原实现有 assert,这里省略)
  }

  static void updateBoxYaw(UKF &target, const Eigen::VectorXd &cp,
                           double best_diff_yaw, bool is_vis) {
    for (size_t i = 0; i < target.BBox_.size(); i++) {
      if (is_vis) {
        double pre_x = target.BBox_[i].x;
        double pre_y = target.BBox_[i].y;
        target.BBox_[i].x = std::cos(best_diff_yaw) * (pre_x - cp(0)) - std::sin(best_diff_yaw) * (pre_y - cp(1)) + cp(0);
        target.BBox_[i].y = std::sin(best_diff_yaw) * (pre_x - cp(0)) + std::cos(best_diff_yaw) * (pre_y - cp(1)) + cp(1);
      } else {
        double pre_x = target.bestBBox_[i].x;
        double pre_y = target.bestBBox_[i].y;
        target.bestBBox_[i].x = std::cos(best_diff_yaw) * (pre_x - cp(0)) - std::sin(best_diff_yaw) * (pre_y - cp(1)) + cp(0);
        target.bestBBox_[i].y = std::sin(best_diff_yaw) * (pre_x - cp(0)) + std::cos(best_diff_yaw) * (pre_y - cp(1)) + cp(1);
      }
    }
  }

  // ========================== 过分割合并 ==========================
  void mergeOverSegmentation() {
    for (size_t i = 0; i < targets_.size(); i++) {
      if (dead_vec_[i] || !targets_[i].isVisBB_) continue;
      double vec1x = targets_[i].BBox_[0].x;
      double vec1y = targets_[i].BBox_[0].y;
      double vec2x = targets_[i].BBox_[1].x;
      double vec2y = targets_[i].BBox_[1].y;
      double vec3x = targets_[i].BBox_[2].x;
      double vec3y = targets_[i].BBox_[2].y;
      double vec4x = targets_[i].BBox_[3].x;
      double vec4y = targets_[i].BBox_[3].y;
      double cp1x = (vec1x + vec2x + vec3x) / 3;
      double cp1y = (vec1y + vec2y + vec3y) / 3;
      double cp2x = (vec1x + vec4x + vec3x) / 3;
      double cp2y = (vec1y + vec4y + vec3y) / 3;
      for (size_t j = 0; j < targets_.size(); j++) {
        if (i == j || dead_vec_[j]) continue;
        double px = targets_[j].x_merge_(0);
        double py = targets_[j].x_merge_(1);
        double cross1 = getIntersectCoef(vec1x, vec1y, vec2x, vec2y, px, py, cp1x, cp1y);
        double cross2 = getIntersectCoef(vec1x, vec1y, vec3x, vec3y, px, py, cp1x, cp1y);
        double cross3 = getIntersectCoef(vec3x, vec3y, vec2x, vec2y, px, py, cp1x, cp1y);
        double cross4 = getIntersectCoef(vec1x, vec1y, vec4x, vec4y, px, py, cp2x, cp2y);
        double cross5 = getIntersectCoef(vec1x, vec1y, vec3x, vec3y, px, py, cp2x, cp2y);
        double cross6 = getIntersectCoef(vec3x, vec3y, vec4x, vec4y, px, py, cp2x, cp2y);
        if ((cross1 > 0 && cross2 > 0 && cross3 > 0) ||
            (cross4 > 0 && cross5 > 0 && cross6 > 0)) {
          // 过分割产生重复框:保留 i,标记 j 待移除(生命周期会按丢失处理)
          dead_vec_[j] = 1;
        }
      }
    }
  }

  static double getIntersectCoef(double vec1x, double vec1y,
                                 double vec2x, double vec2y,
                                 double px, double py,
                                 double cpx, double cpy) {
    return (((vec1x - vec2x) * (py - vec1y) + (vec1y - vec2y) * (vec1x - px)) *
            ((vec1x - vec2x) * (cpy - vec1y) + (vec1y - vec2y) * (vec1x - cpx)));
  }

  // ========================== 创建新航迹 ==========================
  void createNewTracks(const std::vector<MeasInput> &track_points,
                       const std::vector<int> &matching_vec,
                       double timestamp) {
    for (size_t i = 0; i < track_points.size(); i++) {
      // matching_vec[i]==0 表示该量测未被任何已有航迹关联
      if (matching_vec[i] == 0) {
        double px = track_points[i].cx;
        double py = track_points[i].cy;
        Eigen::VectorXd init_meas = Eigen::VectorXd(2);
        init_meas << px, py;
        UKF ukf;
        applyUKFConfig(ukf);
        ukf.Initialize(init_meas, timestamp);
        targets_.push_back(ukf);
        hits_vec_.push_back(0);
        observed_vec_.push_back(1);  // 由本帧量测诞生
        dead_vec_.push_back(0);
        track_id_vec_.push_back(next_track_id_++);
      }
    }
  }

  // ========================== 航迹回收 ==========================
  // 移除 dead_vec_ 标记的航迹;extra_ids 非空时一并移除指定稳定 id。
  // 只移动存活项,航迹 id 保持稳定,不随数组压缩改变。
  void compactTracks(const std::vector<int> *extra_ids) {
    size_t write = 0;
    for (size_t read = 0; read < targets_.size(); ++read) {
      bool drop = (dead_vec_[read] != 0);
      if (!drop && extra_ids != nullptr) {
        drop = std::find(extra_ids->begin(), extra_ids->end(),
                         track_id_vec_[read]) != extra_ids->end();
      }
      if (drop) continue;

      if (write != read) {
        targets_[write] = targets_[read];
        hits_vec_[write] = hits_vec_[read];
        observed_vec_[write] = observed_vec_[read];
        dead_vec_[write] = dead_vec_[read];
        track_id_vec_[write] = track_id_vec_[read];
      }
      ++write;
    }
    targets_.resize(write);
    hits_vec_.resize(write);
    observed_vec_.resize(write);
    dead_vec_.resize(write);
    track_id_vec_.resize(write);
  }

  // 每帧调用一次,回收算法失效航迹,使内存/计算量只与存活航迹数相关。
  void pruneDeadTracks() { compactTracks(nullptr); }

  // ========================== 静/动分类 ==========================
  // 将 target 设为静态: 置 isStatic_, 清零 v/yaw/yaw_rate 均值,
  // 同步收紧 P 的 (v,yaw,yaw_rate) 方差, 使协方差与均值一致。
  void setStaticState(UKF &target) {
    target.isStatic_ = true;
    // 均值清零
    target.x_merge_(2) = target.x_cv_(2) = target.x_ctrv_(2) = target.x_rm_(2) = 0.0;
    target.x_merge_(3) = target.x_cv_(3) = target.x_ctrv_(3) = target.x_rm_(3) = 0.0;
    target.x_merge_(4) = target.x_cv_(4) = target.x_ctrv_(4) = target.x_rm_(4) = 0.0;
    // 协方差同步收紧 (与均值一致: 速度/航向/航向角速率的方差不应太大)
    auto tighten = [this](Eigen::MatrixXd &P) {
      P(2, 2) = cfg_.static_p_var;
      P(3, 3) = cfg_.static_p_var;
      P(4, 4) = cfg_.static_p_var;
    };
    tighten(target.P_merge_);
    tighten(target.P_cv_);
    tighten(target.P_ctrv_);
    tighten(target.P_rm_);
  }

  // 反向解锁: 已判静态的目标若明显移动, 清除 isStatic_ 标记, 让 UKF 自由演化。
  // 解锁条件: v > 解锁阈值 && 位置离开原地。
  bool tryUnlockStatic(UKF &target) {
    const double v = std::fabs(target.x_merge_(2));
    const double dx = target.x_merge_(0) - target.initMeas_(0);
    const double dy = target.x_merge_(1) - target.initMeas_(1);
    const double dist = std::sqrt(dx * dx + dy * dy);
    if (v > cfg_.static_unlock_vel && dist > cfg_.static_unlock_dist) {
      target.isStatic_ = false;
      return true;
    }
    return false;
  }

  void classifyStatic() {
    for (size_t i = 0; i < targets_.size(); i++) {
      if (dead_vec_[i]) continue;

      UKF &t = targets_[i];

      // ---- 反向解锁: 已判静态的目标如果明显移动, 解锁为动态 ----
      if (t.isStatic_) {
        tryUnlockStatic(t);
        continue;  // 已判静态的航迹不再进入以下锁定路径
      }

      // ---- 快速路径: v≈0 + 位置稳定 → 立即判静态 ----
      // secondInit 已把静止目标 v 置零, 完成二次初始化后即可生效, 不必等 lifetime。
      if (hits_vec_[i] >= 1) {
        const double v = std::fabs(t.x_merge_(2));
        const double dx = t.x_merge_(0) - t.initMeas_(0);
        const double dy = t.x_merge_(1) - t.initMeas_(1);
        const double dist = std::sqrt(dx * dx + dy * dy);
        if (v < cfg_.vel_min && dist < cfg_.static_fast_dist) {
          setStaticState(t);
          continue;
        }
      }

      // ---- 慢速路径: RM 概率主导 + 位置稳定 (存活足够久后) ----
      // OR 改 AND: RM 必须同时比 CV 和 CTRV 都大, 才说明随机噪声模型占主导,
      // 避免极低速移动目标因偶然条件概率波动被误判为静止。
      if (hits_vec_[i] >= 2 && t.lifetime_ > 4) {
        t.distFromInit_ = std::sqrt(
            (t.x_merge_(0) - t.initMeas_(0)) * (t.x_merge_(0) - t.initMeas_(0)) +
            (t.x_merge_(1) - t.initMeas_(1)) * (t.x_merge_(1) - t.initMeas_(1)));
        if (t.distFromInit_ < cfg_.static_slow_dist &&
            t.modeProbRM_ > t.modeProbCV_ && t.modeProbRM_ > t.modeProbCTRV_) {
          setStaticState(t);
        }
      }
    }
  }
};

}  // namespace cluster_track

#endif  // CLUSTER_TRACK_IMM_UKF_JPDA_H

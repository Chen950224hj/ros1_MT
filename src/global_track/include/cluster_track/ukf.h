/* ukf.h
 *
 * Ported from 3D-LIDAR-Multi-Object-Tracking-main/object_tracking:
 *   - include/ukf.h
 *   - tracking/ukf.cpp
 *
 * UKF (Unscented Kalman Filter) with IMM (Interacting Multiple Model):
 *   三种运动模型 CV / CTRV / RM,通过 IMM 框架交互融合。
 *   状态向量: [px, py, v, yaw, yaw_rate]
 *
 * 适配点:
 *   - 合并 .h/.cpp 为 header-only,与本工程 cluster_track 模块风格一致
 *   - 放入 cluster_track 命名空间
 *   - 移除 using namespace,改用限定名,避免头文件污染
 *   - 将 ProcessIMMUKF 拆分为 predictIMM + compensateEgoMotion + updateIMM,
 *     支持在本车坐标系下跟踪(预测后做自车运动补偿,再用本帧量测更新)
 *     原因：一帧过程中车辆状态发生改变  
 *   - 使用 <Eigen/Dense> 而非本地 "Eigen/Dense"
 */

#ifndef CLUSTER_TRACK_UKF_H
#define CLUSTER_TRACK_UKF_H

#include <Eigen/Dense>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <algorithm>
#include <cmath>
#include <vector>

namespace cluster_track {

class UKF {
 public:
  bool is_initialized_;

  bool use_laser_;
  bool use_radar_;

  // 状态向量: [pos_x pos_y vel_abs yaw yaw_rate]
  Eigen::MatrixXd x_merge_;  // 合并状态向量
  Eigen::MatrixXd x_cv_;   // CV 模型状态向量
  Eigen::MatrixXd x_ctrv_;  // CTRV 模型状态向量
  Eigen::MatrixXd x_rm_;    // RM 模型状态向量

  // 状态协方差矩阵
  Eigen::MatrixXd P_merge_;
  Eigen::MatrixXd P_cv_;
  Eigen::MatrixXd P_ctrv_;
  Eigen::MatrixXd P_rm_;

  // 预测 sigma 点矩阵
  Eigen::MatrixXd Xsig_pred_cv_;
  Eigen::MatrixXd Xsig_pred_ctrv_;
  Eigen::MatrixXd Xsig_pred_rm_;

  long long time_us_;

  // 过程噪声标准差
  double std_a_cv_;
  double std_a_ctrv_;
  double std_a_rm_;
  double std_ctrv_yawdd_;
  double std_cv_yawdd_;
  double std_rm_yawdd_;

  // 激光量测噪声标准差
  double std_laspx_;
  double std_laspy_;

  // 雷达量测噪声标准差
  double std_radr_;
  double std_radphi_;
  double std_radrd_;

  // sigma 点权重
  Eigen::VectorXd weights_;

  int n_x_;
  int n_aug_;
  double lambda_;
  double lambda_aug_;

  double NIS_radar_;
  double NIS_laser_;

  int count_;
  int count_empty_;

  // IMM 模式转移/匹配概率
  double modeMatchProbCV2CV_;
  double modeMatchProbCTRV2CV_;
  double modeMatchProbRM2CV_;
  double modeMatchProbCV2CTRV_;
  double modeMatchProbCTRV2CTRV_;
  double modeMatchProbRM2CTRV_;
  double modeMatchProbCV2RM_;
  double modeMatchProbCTRV2RM_;
  double modeMatchProbRM2RM_;

  double modeProbCV_;
  double modeProbCTRV_;
  double modeProbRM_;

  std::vector<double> ini_u_;
  std::vector<double> p1_;
  std::vector<double> p2_;
  std::vector<double> p3_;

  // 量测预测 (laser: 2D [px,py])
  Eigen::VectorXd zPredCVl_;
  Eigen::VectorXd zPredCTRVl_;
  Eigen::VectorXd zPredRMl_;
  // 量测预测 (radar: 3D [r,phi,rd])
  Eigen::VectorXd zPredCVr_;
  Eigen::VectorXd zPredCTRVr_;
  Eigen::VectorXd zPredRMr_;

  Eigen::MatrixXd lS_cv_;
  Eigen::MatrixXd lS_ctrv_;
  Eigen::MatrixXd lS_rm_;
  Eigen::MatrixXd rS_cv_;
  Eigen::MatrixXd rS_ctrv_;
  Eigen::MatrixXd rS_rm_;

  Eigen::MatrixXd K_cv_;
  Eigen::MatrixXd K_ctrv_;
  Eigen::MatrixXd K_rm_;

  // JPDA / PDA 参数
  double gammaG_;
  double pD_;
  double pG_;

  // 航迹管理
  int lifetime_;
  std::vector<double> velo_history_;
  bool isStatic_;
  // 本帧通过 Hungarian/PDA 匹配到的原始 box 下标 (由 ImmUkfJpdafTracker 写入, -1 表示未关联)
  int matched_box_idx_ = -1;

  // 包围盒参数
  bool isVisBB_;
  pcl::PointCloud<pcl::PointXYZ> BBox_;
  pcl::PointCloud<pcl::PointXYZ> bestBBox_;
  double bestYaw_;
  double bb_yaw_;
  double bb_area_;
  std::vector<double> bb_yaw_history_;
  std::vector<double> bb_vel_history_;
  std::vector<double> bb_area_history_;

  // 用于环境分类
  Eigen::VectorXd initMeas_;
  double distFromInit_;

  double x_merge_yaw_;

  UKF() { initUKF(); }
  virtual ~UKF() {}

  void initUKF() {
    use_laser_ = true;
    use_radar_ = true;

    x_merge_ = Eigen::MatrixXd(5, 1);
    x_cv_ = Eigen::MatrixXd(5, 1);
    x_ctrv_ = Eigen::MatrixXd(5, 1);
    x_rm_ = Eigen::MatrixXd(5, 1);
    P_merge_ = Eigen::MatrixXd(5, 5);
    P_cv_ = Eigen::MatrixXd(5, 5);
    P_ctrv_ = Eigen::MatrixXd(5, 5);
    P_rm_ = Eigen::MatrixXd(5, 5);

    std_a_cv_ = 2;
    std_a_ctrv_ = 2;
    std_a_rm_ = 3;
    std_ctrv_yawdd_ = 2;
    std_cv_yawdd_ = 2;
    std_rm_yawdd_ = 3;

    std_laspx_ = 0.15;
    std_laspy_ = 0.15;
    std_radr_ = 0.3;
    std_radphi_ = 0.03;
    std_radrd_ = 0.3;

    is_initialized_ = false;
    time_us_ = 0.0;
    n_x_ = 5;  // 状态向量维度
    n_aug_ = 7;  
    lambda_ = 3 - n_x_;  
    lambda_aug_ = 7;   
    lambda_ = 3 - n_x_;   
    lambda_aug_ = 3 - n_aug_;

    Xsig_pred_cv_ = Eigen::MatrixXd(n_x_, 2 * n_aug_ + 1);
    Xsig_pred_ctrv_ = Eigen::MatrixXd(n_x_, 2 * n_aug_ + 1);
    Xsig_pred_rm_ = Eigen::MatrixXd(n_x_, 2 * n_aug_ + 1);
    weights_ = Eigen::VectorXd(2 * n_aug_ + 1);

    NIS_radar_ = 0.0;
    NIS_laser_ = 0.0;
    count_ = 0;
    count_empty_ = 0;

    ini_u_.push_back(0.33);
    ini_u_.push_back(0.33);
    ini_u_.push_back(0.33);
    p1_.push_back(0.9);       
    p1_.push_back(0.05);     
    p1_.push_back(0.05);
    p2_.push_back(0.05);
    p2_.push_back(0.9);
    p2_.push_back(0.05);
    p3_.push_back(0.05);
    p3_.push_back(0.05);
    p3_.push_back(0.9);

    modeMatchProbCV2CV_ = 0;
    modeMatchProbCTRV2CV_ = 0;
    modeMatchProbRM2CV_ = 0;
    modeMatchProbCV2CTRV_ = 0;
    modeMatchProbCTRV2CTRV_ = 0;
    modeMatchProbRM2CTRV_ = 0;
    modeMatchProbCV2RM_ = 0;
    modeMatchProbCTRV2RM_ = 0;
    modeMatchProbRM2RM_ = 0;

    modeProbCV_ = 0.33;
    modeProbCTRV_ = 0.33;
    modeProbRM_ = 0.33;

    zPredCVl_ = Eigen::VectorXd(2);
    zPredCTRVl_ = Eigen::VectorXd(2);
    zPredRMl_ = Eigen::VectorXd(2);
    zPredCVr_ = Eigen::VectorXd(3);
    zPredCTRVr_ = Eigen::VectorXd(3);
    zPredRMr_ = Eigen::VectorXd(3);

    lS_cv_ = Eigen::MatrixXd(2, 2);
    lS_ctrv_ = Eigen::MatrixXd(2, 2);
    lS_rm_ = Eigen::MatrixXd(2, 2);
    rS_cv_ = Eigen::MatrixXd(3, 3);
    rS_ctrv_ = Eigen::MatrixXd(3, 3);
    rS_rm_ = Eigen::MatrixXd(3, 3);
    K_cv_ = Eigen::MatrixXd(2, 2);
    K_ctrv_ = Eigen::MatrixXd(2, 2);
    K_rm_ = Eigen::MatrixXd(2, 2);

    gammaG_ = 9.21;
    pD_ = 0.9;
    pG_ = 0.99;

    lifetime_ = 0;
    isStatic_ = false;
    matched_box_idx_ = -1;
    isVisBB_ = false;
    bestYaw_ = 0;
    bb_yaw_ = 0;
    bb_area_ = 0;
    initMeas_ = Eigen::VectorXd(2);
    distFromInit_ = 0;
    x_merge_yaw_ = 0;
  }

  void Initialize(Eigen::VectorXd z, double timestamp) {
   // x_merge_ << 1, 1, 0, 0, 0.1;
   x_merge_ << 1, 1, 0, 0, 0;
    P_merge_ << 0.5, 0, 0, 0, 0,
                0, 0.5, 0, 0, 0,
                0, 0, 3, 0, 0,
                0, 0, 0, 10, 0,
                0, 0, 0, 0, 1;

    double weight_0 = lambda_aug_ / (lambda_aug_ + n_aug_);
    weights_(0) = weight_0;
    for (int i = 1; i < 2 * n_aug_ + 1; i++) {
      weights_(i) = 0.5 / (n_aug_ + lambda_aug_);
    }

    time_us_ = timestamp;
    x_merge_(0) = z(0);
    x_merge_(1) = z(1);
    zPredCVl_(0) = z(0);
    zPredCVl_(1) = z(1);
    zPredCTRVl_(0) = z(0);
    zPredCTRVl_(1) = z(1);
    zPredRMl_(0) = z(0);
    zPredRMl_(1) = z(1);

    x_cv_ = x_ctrv_ = x_rm_ = x_merge_;
    P_cv_ = P_ctrv_ = P_rm_ = P_merge_;
    lS_cv_ << 1, 0, 0, 1;
    lS_ctrv_ << 1, 0, 0, 1;
    lS_rm_ << 1, 0, 0, 1;
  }

  void UpdateYawWithHighProb() {
    if (modeProbCV_ > modeProbCTRV_) {
      if (modeProbCV_ > modeProbRM_)
        x_merge_yaw_ = x_cv_(3);
      else
        x_merge_yaw_ = x_rm_(3);
    } else {
      if (modeProbCTRV_ > modeProbRM_)
        x_merge_yaw_ = x_ctrv_(3);
      else
        x_merge_yaw_ = x_rm_(3);
    }
    x_merge_(3) = x_merge_yaw_;
  }

  void MergeEstimationAndCovariance() {
    x_merge_ =
        modeProbCV_ * x_cv_ + modeProbCTRV_ * x_ctrv_ + modeProbRM_ * x_rm_;
    while (x_merge_(3) > M_PI) x_merge_(3) -= 2. * M_PI;
    while (x_merge_(3) < -M_PI) x_merge_(3) += 2. * M_PI;
    UpdateYawWithHighProb();
    P_merge_ =
        modeProbCV_ * (P_cv_ + (x_cv_ - x_merge_) * (x_cv_ - x_merge_).transpose()) +
        modeProbCTRV_ * (P_ctrv_ + (x_ctrv_ - x_merge_) * (x_ctrv_ - x_merge_).transpose()) +
        modeProbRM_ * (P_rm_ + (x_rm_ - x_merge_) * (x_rm_ - x_merge_).transpose());
  }

  void MixingProbability() {
    double sumProb1 = modeProbCV_ * p1_[0] + modeProbCTRV_ * p2_[0] + modeProbRM_ * p3_[0];
    double sumProb2 = modeProbCV_ * p1_[1] + modeProbCTRV_ * p2_[1] + modeProbRM_ * p3_[1];
    double sumProb3 = modeProbCV_ * p1_[2] + modeProbCTRV_ * p2_[2] + modeProbRM_ * p3_[2];
    modeMatchProbCV2CV_ = modeProbCV_ * p1_[0] / sumProb1;
    modeMatchProbCTRV2CV_ = modeProbCTRV_ * p2_[0] / sumProb1;
    modeMatchProbRM2CV_ = modeProbRM_ * p3_[0] / sumProb1;
    modeMatchProbCV2CTRV_ = modeProbCV_ * p1_[1] / sumProb2;
    modeMatchProbCTRV2CTRV_ = modeProbCTRV_ * p2_[1] / sumProb2;
    modeMatchProbRM2CTRV_ = modeProbRM_ * p3_[1] / sumProb2;
    modeMatchProbCV2RM_ = modeProbCV_ * p1_[2] / sumProb3;
    modeMatchProbCTRV2RM_ = modeProbCTRV_ * p2_[2] / sumProb3;
    modeMatchProbRM2RM_ = modeProbRM_ * p3_[2] / sumProb3;
  }

  void Interaction() {
    Eigen::MatrixXd x_pre_cv = x_cv_;
    Eigen::MatrixXd x_pre_ctrv = x_ctrv_;
    Eigen::MatrixXd x_pre_rm = x_rm_;
    Eigen::MatrixXd P_pre_cv = P_cv_;
    Eigen::MatrixXd P_pre_ctrv = P_ctrv_;
    Eigen::MatrixXd P_pre_rm = P_rm_;
    x_cv_ = modeMatchProbCV2CV_ * x_pre_cv + modeMatchProbCTRV2CV_ * x_pre_ctrv + modeMatchProbRM2CV_ * x_pre_rm;
    x_ctrv_ = modeMatchProbCV2CTRV_ * x_pre_cv + modeMatchProbCTRV2CTRV_ * x_pre_ctrv + modeMatchProbRM2CTRV_ * x_pre_rm;
    x_rm_ = modeMatchProbCV2RM_ * x_pre_cv + modeMatchProbCTRV2RM_ * x_pre_ctrv + modeMatchProbRM2RM_ * x_pre_rm;
    x_cv_(3) = x_pre_cv(3);
    x_ctrv_(3) = x_pre_ctrv(3);
    x_rm_(3) = x_pre_rm(3);
    while (x_cv_(3) > M_PI) x_cv_(3) -= 2. * M_PI;
    while (x_cv_(3) < -M_PI) x_cv_(3) += 2. * M_PI;
    while (x_ctrv_(3) > M_PI) x_ctrv_(3) -= 2. * M_PI;
    while (x_ctrv_(3) < -M_PI) x_ctrv_(3) += 2. * M_PI;
    while (x_rm_(3) > M_PI) x_rm_(3) -= 2. * M_PI;
    while (x_rm_(3) < -M_PI) x_rm_(3) += 2. * M_PI;

    P_cv_ = modeMatchProbCV2CV_ * (P_pre_cv + (x_pre_cv - x_cv_) * (x_pre_cv - x_cv_).transpose()) +
            modeMatchProbCTRV2CV_ * (P_pre_ctrv + (x_pre_ctrv - x_cv_) * (x_pre_ctrv - x_cv_).transpose()) +
            modeMatchProbRM2CV_ * (P_pre_rm + (x_pre_rm - x_cv_) * (x_pre_rm - x_cv_).transpose());
    P_ctrv_ = modeMatchProbCV2CTRV_ * (P_pre_cv + (x_pre_cv - x_ctrv_) * (x_pre_cv - x_ctrv_).transpose()) +
              modeMatchProbCTRV2CTRV_ * (P_pre_ctrv + (x_pre_ctrv - x_ctrv_) * (x_pre_ctrv - x_ctrv_).transpose()) +
              modeMatchProbRM2CTRV_ * (P_pre_rm + (x_pre_rm - x_ctrv_) * (x_pre_rm - x_ctrv_).transpose());
    P_rm_ = modeMatchProbCV2RM_ * (P_pre_cv + (x_pre_cv - x_rm_) * (x_pre_cv - x_rm_).transpose()) +
            modeMatchProbCTRV2RM_ * (P_pre_ctrv + (x_pre_ctrv - x_rm_) * (x_pre_ctrv - x_rm_).transpose()) +
            modeMatchProbRM2RM_ * (P_pre_rm + (x_pre_rm - x_rm_) * (x_pre_rm - x_rm_).transpose());
  }

  // ====== IMM 预测阶段: Mixing + Interaction + Prediction ======
  void predictIMM(double dt) {
    MixingProbability();
    Interaction();
    Prediction(dt, 0);
    Prediction(dt, 1);
    Prediction(dt, 2);
  }

  // ====== 自车运动补偿 ======
  // 在 predictIMM 之后、updateIMM 之前调用。
  // 将预测状态从上一帧自车坐标系变换到当前帧自车坐标系。
  //   dx, dy: 自车在上一帧自车坐标系下的位移 (m)
  //   dyaw:   自车航向角变化 (rad)
  void compensateEgoMotion(double dx, double dy, double dyaw) {
    // 无运动则跳过
    if (std::fabs(dx) < 1e-9 && std::fabs(dy) < 1e-9 && std::fabs(dyaw) < 1e-9)
      return;
    compensateModelEgoMotion(x_cv_, Xsig_pred_cv_, P_cv_, dx, dy, dyaw);
    compensateModelEgoMotion(x_ctrv_, Xsig_pred_ctrv_, P_ctrv_, dx, dy, dyaw);
    compensateModelEgoMotion(x_rm_, Xsig_pred_rm_, P_rm_, dx, dy, dyaw);
  }

  // ====== IMM 更新阶段: UpdateLidar (生成 zPred / S / K) ======
  void updateIMM() {
    UpdateLidar(0);
    UpdateLidar(1);
    UpdateLidar(2);
  }

  // 原始一步调用(无自车补偿,用于全局坐标系跟踪)    放弃使用
  void ProcessIMMUKF(double dt) {
    predictIMM(dt);
    updateIMM();
  }

  //  模型概率更新+融合
  void PostProcessIMMUKF(std::vector<double> lambdaVec) {
    UpdateModeProb(lambdaVec);
    MergeEstimationAndCovariance();
  }

  void UpdateModeProb(std::vector<double> lambdaVec) {
    double cvGauss = lambdaVec[0];
    double ctrvGauss = lambdaVec[1];
    double rmGauss = lambdaVec[2];
    double sumGauss = cvGauss * modeProbCV_ + ctrvGauss * modeProbCTRV_ + rmGauss * modeProbRM_;
    // 数值保护: 远距离/大新息时三个似然可能整体下溢为 0, 或出现 NaN,
    // 此时 sumGauss 为 0/NaN, 直接相除会把整条航迹的均值与协方差污染成 NaN。
    // 保持上一帧模式概率是安全且连续的退化策略。
    if (!std::isfinite(sumGauss) || sumGauss < 1e-12) return;

    modeProbCV_ = (cvGauss * modeProbCV_) / sumGauss;
    modeProbCTRV_ = (ctrvGauss * modeProbCTRV_) / sumGauss;
    modeProbRM_ = (rmGauss * modeProbRM_) / sumGauss;
    // 下限钳制后重新归一化, 保证三者之和为 1 (钳制会破坏归一化)。
    const double kProbFloor = 1e-4;
    modeProbCV_ = std::max(modeProbCV_, kProbFloor);
    modeProbCTRV_ = std::max(modeProbCTRV_, kProbFloor);
    modeProbRM_ = std::max(modeProbRM_, kProbFloor);
    const double prob_sum = modeProbCV_ + modeProbCTRV_ + modeProbRM_;
    if (prob_sum > 0.0 && std::isfinite(prob_sum)) {
      modeProbCV_ /= prob_sum;
      modeProbCTRV_ /= prob_sum;
      modeProbRM_ /= prob_sum;
    }
  }

  // ====== 运动模型 ======
  void Ctrv(double p_x, double p_y, double v, double yaw, double yawd,
            double nu_a, double nu_yawdd, double delta_t,
            std::vector<double> &state) {
    double px_p, py_p;
    if (std::fabs(yawd) > 0.001) {
      px_p = p_x + v / yawd * (std::sin(yaw + yawd * delta_t) - std::sin(yaw));
      py_p = p_y + v / yawd * (std::cos(yaw) - std::cos(yaw + yawd * delta_t));
    } else {
      px_p = p_x + v * delta_t * std::cos(yaw);
      py_p = p_y + v * delta_t * std::sin(yaw);
    }
    double v_p = v;
    double yaw_p = yaw + yawd * delta_t;
    double yawd_p = yawd;
    px_p = px_p + 0.5 * nu_a * delta_t * delta_t * std::cos(yaw);
    py_p = py_p + 0.5 * nu_a * delta_t * delta_t * std::sin(yaw);
    v_p = v_p + nu_a * delta_t;
    yaw_p = yaw_p + 0.5 * nu_yawdd * delta_t * delta_t;
    yawd_p = yawd_p + nu_yawdd * delta_t;
    state[0] = px_p;
    state[1] = py_p;
    state[2] = v_p;
    state[3] = yaw_p;
    state[4] = yawd_p;
  }

  void Cv(double p_x, double p_y, double v, double yaw, double yawd,
          double nu_a, double nu_yawdd, double delta_t,
          std::vector<double> &state) {
    double px_p = p_x + v * std::cos(yaw) * delta_t;
    double py_p = p_y + v * std::sin(yaw) * delta_t;
    double v_p = v;
    double yaw_p = yaw;
    double yawd_p = yawd;
    px_p = px_p + 0.5 * nu_a * delta_t * delta_t * std::cos(yaw);
    py_p = py_p + 0.5 * nu_a * delta_t * delta_t * std::sin(yaw);
    v_p = v_p + nu_a * delta_t;
    yaw_p = yaw_p + 0.5 * nu_yawdd * delta_t * delta_t;
    yawd_p = yawd_p + nu_yawdd * delta_t;
    state[0] = px_p;
    state[1] = py_p;
    state[2] = v_p;
    state[3] = yaw_p;
    state[4] = yawd_p;
  }

  void randomMotion(double p_x, double p_y, double v, double yaw, double yawd,
                    double nu_a, double nu_yawdd, double delta_t,
                    std::vector<double> &state) {
    state[0] = p_x;
    state[1] = p_y;
    state[2] = v;
    state[3] = yaw;
    state[4] = yawd;
  }

  // ====== Prediction ======
  void Prediction(double delta_t, int modelInd) {
    double std_yawdd, std_a;
    Eigen::MatrixXd x_(x_cv_.rows(), 1);
    Eigen::MatrixXd P_(P_cv_.rows(), P_cv_.cols());
    Eigen::MatrixXd Xsig_pred_(Xsig_pred_cv_.rows(), Xsig_pred_cv_.cols());
    if (modelInd == 0) {
      x_ = x_cv_.col(0);
      P_ = P_cv_;
      Xsig_pred_ = Xsig_pred_cv_;
      std_yawdd = std_cv_yawdd_;
      std_a = std_a_cv_;
    } else if (modelInd == 1) {
      x_ = x_ctrv_.col(0);
      P_ = P_ctrv_;
      Xsig_pred_ = Xsig_pred_ctrv_;
      std_yawdd = std_ctrv_yawdd_;
      std_a = std_a_ctrv_;
    } else {
      x_ = x_rm_.col(0);
      P_ = P_rm_;
      Xsig_pred_ = Xsig_pred_rm_;
      std_yawdd = std_rm_yawdd_;
      std_a = std_a_rm_;
    }

    // Augment sigma points
    Eigen::VectorXd x_aug = Eigen::VectorXd(n_aug_);
    Eigen::MatrixXd P_aug = Eigen::MatrixXd(n_aug_, n_aug_);
    Eigen::MatrixXd Xsig_aug = Eigen::MatrixXd(n_aug_, 2 * n_aug_ + 1);
    x_aug.head(5) = x_;
    x_aug(5) = 0;
    x_aug(6) = 0;
    P_aug.fill(0.0);
    P_aug.topLeftCorner(5, 5) = P_;
    P_aug(5, 5) = std_a * std_a;
    P_aug(6, 6) = std_yawdd * std_yawdd;
    Eigen::MatrixXd L = P_aug.llt().matrixL();
    Xsig_aug.col(0) = x_aug;
    for (int i = 0; i < n_aug_; i++) {
      Xsig_aug.col(i + 1) = x_aug + std::sqrt(lambda_aug_ + n_aug_) * L.col(i);
      Xsig_aug.col(i + 1 + n_aug_) = x_aug - std::sqrt(lambda_aug_ + n_aug_) * L.col(i);
    }

    // Predict sigma points
    for (int i = 0; i < 2 * n_aug_ + 1; i++) {
      double p_x = Xsig_aug(0, i);
      double p_y = Xsig_aug(1, i);
      double v = Xsig_aug(2, i);
      double yaw = Xsig_aug(3, i);
      double yawd = Xsig_aug(4, i);
      double nu_a = Xsig_aug(5, i);
      double nu_yawdd = Xsig_aug(6, i);
      std::vector<double> state(5);
      if (modelInd == 0)
        Cv(p_x, p_y, v, yaw, yawd, nu_a, nu_yawdd, delta_t, state);
      else if (modelInd == 1)
        Ctrv(p_x, p_y, v, yaw, yawd, nu_a, nu_yawdd, delta_t, state);
      else
        randomMotion(p_x, p_y, v, yaw, yawd, nu_a, nu_yawdd, delta_t, state);
      Xsig_pred_(0, i) = state[0];
      Xsig_pred_(1, i) = state[1];
      Xsig_pred_(2, i) = state[2];
      Xsig_pred_(3, i) = state[3];
      Xsig_pred_(4, i) = state[4];
    }

    // Predicted mean
    x_.fill(0.0);
    for (int i = 0; i < 2 * n_aug_ + 1; i++) {
      x_ = x_ + weights_(i) * Xsig_pred_.col(i);
    }
    while (x_(3) > M_PI) x_(3) -= 2. * M_PI;
    while (x_(3) < -M_PI) x_(3) += 2. * M_PI;

    // Predicted covariance
    P_.fill(0.0);
    for (int i = 0; i < 2 * n_aug_ + 1; i++) {
      Eigen::VectorXd x_diff = Xsig_pred_.col(i) - x_;
      while (x_diff(3) > M_PI) x_diff(3) -= 2. * M_PI;
      while (x_diff(3) < -M_PI) x_diff(3) += 2. * M_PI;
      P_ = P_ + weights_(i) * x_diff * x_diff.transpose();
    }

    if (modelInd == 0) {
      x_cv_.col(0) = x_;
      P_cv_ = P_;
      Xsig_pred_cv_ = Xsig_pred_;
    } else if (modelInd == 1) {
      x_ctrv_.col(0) = x_;
      P_ctrv_ = P_;
      Xsig_pred_ctrv_ = Xsig_pred_;
    } else {
      x_rm_.col(0) = x_;
      P_rm_ = P_;
      Xsig_pred_rm_ = Xsig_pred_;
    }
  }

  // ====== UpdateLidar ======
  void UpdateLidar(int modelInd) {
    Eigen::VectorXd x(x_cv_.rows());
    Eigen::MatrixXd P(P_cv_.rows(), P_cv_.cols());
    Eigen::MatrixXd Xsig_pred(Xsig_pred_cv_.rows(), Xsig_pred_cv_.cols());
    if (modelInd == 0) {
      x = x_cv_.col(0);
      P = P_cv_;
      Xsig_pred = Xsig_pred_cv_;
    } else if (modelInd == 1) {
      x = x_ctrv_.col(0);
      P = P_ctrv_;
      Xsig_pred = Xsig_pred_ctrv_;
    } else {
      x = x_rm_.col(0);
      P = P_rm_;
      Xsig_pred = Xsig_pred_rm_;
    }

    int n_z = 2;
    Eigen::MatrixXd Zsig = Eigen::MatrixXd(n_z, 2 * n_aug_ + 1);
    for (int i = 0; i < 2 * n_aug_ + 1; i++) {
      Zsig(0, i) = Xsig_pred(0, i);
      Zsig(1, i) = Xsig_pred(1, i);
    }

    Eigen::VectorXd z_pred = Eigen::VectorXd(n_z);
    z_pred.fill(0.0);
    for (int i = 0; i < 2 * n_aug_ + 1; i++) {
      z_pred = z_pred + weights_(i) * Zsig.col(i);
    }

    Eigen::MatrixXd S = Eigen::MatrixXd(n_z, n_z);
    S.fill(0.0);
    for (int i = 0; i < 2 * n_aug_ + 1; i++) {
      Eigen::VectorXd z_diff = Zsig.col(i) - z_pred;
      S = S + weights_(i) * z_diff * z_diff.transpose();
    }
    Eigen::MatrixXd R = Eigen::MatrixXd(n_z, n_z);
    R << std_laspx_ * std_laspx_, 0,
        0, std_laspy_ * std_laspy_;
    S = S + R;

    Eigen::MatrixXd Tc = Eigen::MatrixXd(n_x_, n_z);
    Tc.fill(0.0);
    for (int i = 0; i < 2 * n_aug_ + 1; i++) {
      Eigen::VectorXd z_diff = Zsig.col(i) - z_pred;
      Eigen::VectorXd x_diff = Xsig_pred.col(i) - x;
      Tc = Tc + weights_(i) * x_diff * z_diff.transpose();
    }
    Eigen::MatrixXd K = Tc * S.inverse();

    if (modelInd == 0) {
      x_cv_.col(0) = x;
      P_cv_ = P;
      Xsig_pred_cv_ = Xsig_pred;
      zPredCVl_ = z_pred;
      lS_cv_ = S;
      K_cv_ = K;
    } else if (modelInd == 1) {
      x_ctrv_.col(0) = x;
      P_ctrv_ = P;
      Xsig_pred_ctrv_ = Xsig_pred;
      zPredCTRVl_ = z_pred;
      lS_ctrv_ = S;
      K_ctrv_ = K;
    } else {
      x_rm_.col(0) = x;
      P_rm_ = P;
      Xsig_pred_rm_ = Xsig_pred;
      zPredRMl_ = z_pred;
      lS_rm_ = S;
      K_rm_ = K;
    }
  }

  // ====== UpdateVelocity ======
  // 速度量测更新 (双阶段中的第 2 阶段)。
  //   z_v = [vx, vy],与位置同坐标系 (车身系时即雷达相对速度)
  //   h(x) = [ v*cos(yaw), v*sin(yaw) ]
  // std_long / std_lat: 纵向 / 横向速度量测标准差 (m/s)
  void UpdateVelocity(int modelInd, double zx, double zy,
                      double std_long, double std_lat) {
    Eigen::VectorXd x(x_cv_.rows());
    Eigen::MatrixXd P(P_cv_.rows(), P_cv_.cols());
    Eigen::MatrixXd Xsig_pred(Xsig_pred_cv_.rows(), Xsig_pred_cv_.cols());
    if (modelInd == 0) {
      x = x_cv_.col(0);
      P = P_cv_;
      Xsig_pred = Xsig_pred_cv_;
    } else if (modelInd == 1) {
      x = x_ctrv_.col(0);
      P = P_ctrv_;
      Xsig_pred = Xsig_pred_ctrv_;
    } else {
      x = x_rm_.col(0);
      P = P_rm_;
      Xsig_pred = Xsig_pred_rm_;
    }

    const int n_z = 2;
    const int n_sig = 2 * n_aug_ + 1;
    Eigen::MatrixXd Zsig(n_z, n_sig);
    for (int i = 0; i < n_sig; i++) {
      const double v = Xsig_pred(2, i);
      const double yaw = Xsig_pred(3, i);
      Zsig(0, i) = v * std::cos(yaw);
      Zsig(1, i) = v * std::sin(yaw);
    }

    Eigen::VectorXd z_pred = Eigen::VectorXd::Zero(n_z);
    for (int i = 0; i < n_sig; i++) {
      z_pred = z_pred + weights_(i) * Zsig.col(i);
    }

    Eigen::MatrixXd S = Eigen::MatrixXd::Zero(n_z, n_z);
    for (int i = 0; i < n_sig; i++) {
      Eigen::VectorXd z_diff = Zsig.col(i) - z_pred;
      S = S + weights_(i) * z_diff * z_diff.transpose();
    }
    Eigen::MatrixXd R = Eigen::MatrixXd::Zero(n_z, n_z);
    R(0, 0) = std_long * std_long;
    R(1, 1) = std_lat * std_lat;
    S = S + R;

    Eigen::MatrixXd Tc = Eigen::MatrixXd::Zero(n_x_, n_z);
    for (int i = 0; i < n_sig; i++) {
      Eigen::VectorXd z_diff = Zsig.col(i) - z_pred;
      Eigen::VectorXd x_diff = Xsig_pred.col(i) - x;
      Tc = Tc + weights_(i) * x_diff * z_diff.transpose();
    }
    Eigen::MatrixXd K = Tc * S.inverse();

    Eigen::VectorXd z_v(n_z);
    z_v << zx, zy;
    x = x + K * (z_v - z_pred);
    while (x(3) > M_PI) x(3) -= 2. * M_PI;
    while (x(3) < -M_PI) x(3) += 2. * M_PI;
    P = P - K * S * K.transpose();

    if (modelInd == 0) {
      x_cv_.col(0) = x;
      P_cv_ = P;
    } else if (modelInd == 1) {
      x_ctrv_.col(0) = x;
      P_ctrv_ = P;
    } else {
      x_rm_.col(0) = x;
      P_rm_ = P;
    }
  }

  // 三个模型各做一次速度更新,然后重新融合
  void UpdateVelocityAll(double vx, double vy, double std_long, double std_lat) {
    UpdateVelocity(0, vx, vy, std_long, std_lat);
    UpdateVelocity(1, vx, vy, std_long, std_lat);
    UpdateVelocity(2, vx, vy, std_long, std_lat);
    MergeEstimationAndCovariance();
  }

 private:
  // 对单个模型的状态/sigma点/协方差做自车运动补偿
  void compensateModelEgoMotion(Eigen::MatrixXd &x,
                                Eigen::MatrixXd &Xsig_pred,
                                Eigen::MatrixXd &P,
                                double dx, double dy, double dyaw) {
    const double c = std::cos(dyaw);
    const double s = std::sin(dyaw);
    const int n_sigma = Xsig_pred.cols();

    // 变换状态均值: [px,py,v,yaw,yawd]
    double px = x(0), py = x(1), yaw = x(3);
    x(0) = c * (px - dx) + s * (py - dy);
    x(1) = -s * (px - dx) + c * (py - dy);
    x(3) = yaw - dyaw;
    while (x(3) > M_PI) x(3) -= 2. * M_PI;
    while (x(3) < -M_PI) x(3) += 2. * M_PI;

    // 变换每个 sigma 点
    for (int i = 0; i < n_sigma; ++i) {
      double spx = Xsig_pred(0, i);
      double spy = Xsig_pred(1, i);
      double syaw = Xsig_pred(3, i);
      Xsig_pred(0, i) = c * (spx - dx) + s * (spy - dy);
      Xsig_pred(1, i) = -s * (spx - dx) + c * (spy - dy);
      Xsig_pred(3, i) = syaw - dyaw;
      while (Xsig_pred(3, i) > M_PI) Xsig_pred(3, i) -= 2. * M_PI;
      while (Xsig_pred(3, i) < -M_PI) Xsig_pred(3, i) += 2. * M_PI;
    }

    // 从变换后的 sigma 点重新计算协方差
    P.fill(0.0);
    for (int i = 0; i < n_sigma; ++i) {
      Eigen::VectorXd x_diff = Xsig_pred.col(i) - x;
      while (x_diff(3) > M_PI) x_diff(3) -= 2. * M_PI;
      while (x_diff(3) < -M_PI) x_diff(3) += 2. * M_PI;
      P = P + weights_(i) * x_diff * x_diff.transpose();
    }
  }
};

}  // namespace cluster_track

#endif  // CLUSTER_TRACK_UKF_H

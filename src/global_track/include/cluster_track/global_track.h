/* global_track.h
 *
 * 全局(map)坐标系目标跟踪模块 —— 独立于本地(base_link)跟踪链路。
 *
 * 职责:
 *   - 接收"已经转换到 map 系"的目标框 (cluster_track::Box)
 *   - 内部运行 IMM-UKF-JPDAF 跟踪 (CV/CTRV/RM 交互 + UKF + PDA 软关联)
 *   - 用独立的 TrackLifecycleManager 管理全局航迹的
 *     TENTATIVE -> CONFIRMED -> DELETED 状态迁移
 *   - 航迹存活期间对其语义类型做平滑(指数衰减投票),避免类型逐帧跳变
 *   - 向调用方输出"经航迹管理确认"的全局航迹
 *
 * 与本地跟踪完全解耦:
 *   - 独立的跟踪器实例、独立的航迹周期管理器、独立的输出；
 *   - 量测本身已在 map 系,自车运动补偿恒为 (0,0,0)。
 *
 * 典型用法:
 *   cluster_track::GlobalTrackManager mgr;
 *   cluster_track::GlobalTrackConfig cfg;
 *   cfg.confirm_frames = 3;
 *   cfg.max_miss_frames = 3;
 *   mgr.setConfig(cfg);
 *
 *   // 每帧(GPS 已同步):
 *   mgr.update(global_boxes, global_types, timestamp_us);
 *   for (const auto &t : mgr.getConfirmedTracks()) {
 *     int type = mgr.smoothedType(t.id);   // 平滑后的语义类型
 *     publish(t, type);
 *   }
 *
 *   // GPS 未同步 / 无有效全局量测:
 *   mgr.updateWithoutMeasurement(timestamp_us);
 */

#ifndef CLUSTER_TRACK_GLOBAL_TRACK_H
#define CLUSTER_TRACK_GLOBAL_TRACK_H

#include "cluster_track/imm_ukf_jpda.h"
#include "cluster_track/track_lifecycle.h"

#include <vector>

namespace cluster_track {

// =========================== 全局跟踪配置 ===========================
struct GlobalTrackConfig {
  // 航迹周期管理(与本地链路共用同一组 yaml 参数,但状态各自独立维护)
  int confirm_frames = 3;    // 连续命中多少帧确认
  int max_miss_frames = 3;   // 连续丢失多少帧删除
  bool use_mn = false;       // 是否启用 M/N 滑窗判据
  int mn_m = 3;              // N 帧窗口内命中 M 帧即确认
  int mn_n = 5;              // 滑窗长度 N
  double type_decay = 0.8;   // 语义类型平滑的衰减系数 (0,1),越大越稳定
  // 数据关联方式: false=PDA/JPDA 软关联(默认), true=匈牙利一对一硬关联
  bool use_hungarian = false;
  // IMM-UKF-JPDA 算法参数(门限/噪声/阈值), 由 ROS 参数注入
  ImmUkfJpdafTracker::TrackerConfig tracker_cfg;
};

// =========================== 全局跟踪模块 ===========================
class GlobalTrackManager {
 public:
  GlobalTrackManager() = default;
  ~GlobalTrackManager() = default;

  // 配置航迹管理策略(应在开始处理前调用一次)
  void setConfig(const GlobalTrackConfig &cfg) {
    cfg_ = cfg;
    lifecycle_.setConfirmFrames(cfg_.confirm_frames);
    lifecycle_.setMaxMissFrames(cfg_.max_miss_frames);
    if (cfg_.use_mn) {
      lifecycle_.setMNLogic(cfg_.mn_m, cfg_.mn_n);
    } else {
      lifecycle_.disableMNLogic();
    }
    lifecycle_.setTypeDecay(cfg_.type_decay);
    tracker_.setConfig(cfg_.tracker_cfg);
    tracker_.setUseHungarian(cfg_.use_hungarian);
    // 确认/丢失/删除策略完全由航迹管理器决定,IMM 层不再维护状态机。
  }
  const GlobalTrackConfig &config() const { return cfg_; }

  // 每帧更新。
  //   boxes:   车辆(base_link)坐标系下的目标框;
  //   types:   与 boxes 一一对应的语义类型(可为空);
  //   timestamp_us: 微秒。
  //   ego_dx/y/dyaw: 自车在两帧间的运动增量(车辆系),用于跟踪器对
  //                  已航迹做自车运动补偿。该增量由外部(GPS/里程计)
  //                  计算提供,本模块不直接处理 GPS。
  // 航迹存活期间的类型做平滑处理,取最近的量测类型作为本帧类型观测。
  void update(const std::vector<Box> &boxes,
              const std::vector<int> &types,
              double timestamp_us,
              double ego_dx, double ego_dy, double ego_dyaw) {
    const double ts = sanitizeTimestamp(timestamp_us);
    // IMM-UKF-JPDAF:量测在车辆系,需要自车运动补偿
    tracker_.process(boxes, ts, ego_dx, ego_dy, ego_dyaw);

    // IMM 层只上报"本帧是否被量测更新",确认/丢失/删除全由航迹管理器裁决。
    std::vector<int> observed_ids;
    std::vector<int> observed_types;
    for (const auto &t : tracker_.getActiveTracks()) {
      if (!t.observed) continue;
      observed_ids.push_back(t.id);
      // 用 Hungarian/PDA 关联阶段直接产生的 matched_box_idx 取类型,
      // 不再用航迹估计位置做一次事后 NN 重找 —— 匈牙利关联的 box 是
      // 一对一锁定的,事后 NN 可能因航迹被 UKF 更新后位置偏移,
      // 关联到另一个 box 上,导致类型和位置不匹配。
      int type = -1;
      if (!types.empty() && t.matched_box_idx >= 0 &&
          t.matched_box_idx < static_cast<int>(types.size())) {
        type = types[t.matched_box_idx];
      }
      observed_types.push_back(type);
    }
    lifecycle_.update(observed_ids, observed_types);

    // 生命周期判定结束的航迹,同步从 IMM 层移除
    tracker_.removeTracks(lifecycle_.deletedIdsLastFrame());
  }

  // 无有效量测(GPS 未同步/目标为空):纯预测滑行 + 记一次丢失。
  // 无检测层融合结果输出时
  void updateWithoutMeasurement(double timestamp_us,
                               double ego_dx, double ego_dy,
                               double ego_dyaw) {
    const double ts = sanitizeTimestamp(timestamp_us);
    const std::vector<Box> empty_boxes;
    tracker_.process(empty_boxes, ts, ego_dx, ego_dy, ego_dyaw);
    lifecycle_.update(std::vector<int>());
    tracker_.removeTracks(lifecycle_.deletedIdsLastFrame());
  }

  // 经航迹管理确认、可对外发布的全局航迹。
  // 包含丢失未超限的滑行外推结果(是否滑行由 t.observed 反映)。
  std::vector<TrackState> getConfirmedTracks() const {
    std::vector<TrackState> result;
    for (const auto &t : tracker_.getActiveTracks()) {
      if (!lifecycle_.isConfirmed(t.id)) continue;    // 未通过确认策略
      result.push_back(t);
    }
    return result;
  }

  // --------------------------- 状态查询 ---------------------------
  size_t trackCount() const { return tracker_.trackCount(); }
  size_t confirmedCount() const { return lifecycle_.confirmedCount(); }
  size_t tentativeCount() const { return lifecycle_.tentativeCount(); }
  bool isConfirmed(int id) const { return lifecycle_.isConfirmed(id); }
  // 平滑后的语义类型;尚未收到带类型观测时返回 -1
  int smoothedType(int id) const { return lifecycle_.smoothedType(id); }

  // 重新上电/切换场景时清空全部全局航迹状态
  void reset() {
    tracker_.reset();
    lifecycle_.reset();
    last_timestamp_us_ = 0.0;
  }

 private:
  // 时间戳保护:dt<=0 会破坏 UKF 预测(负 dt 会反向积分,dt=0 可能触发除零)。
  //   - 明显回退(>1s):视为时钟/场景重置,清空航迹后按新时间重新开始;
  //   - 重复或轻微回退:按 1 ms 单调推进。
  double sanitizeTimestamp(double ts_us) {
    if (ts_us > last_timestamp_us_) {
      last_timestamp_us_ = ts_us;
      return ts_us;
    }
    if (ts_us < last_timestamp_us_ - 1e6) {
      tracker_.reset();
      lifecycle_.reset();
      last_timestamp_us_ = ts_us;
      return ts_us;
    }
    last_timestamp_us_ += 1000.0;
    return last_timestamp_us_;
  }

  // nearestBoxIndex 已移除。类型信息现在直接取自 Hungarian/PDA 关联阶段
  // 产生的 matched_box_idx,避免事后用航迹估计位置重走一遍 NN 导致
  // "类型和实际关联的 box 不一致"。

  GlobalTrackConfig cfg_;
  ImmUkfJpdafTracker tracker_;
  TrackLifecycleManager lifecycle_;
  double last_timestamp_us_ = 0.0;  // 上一帧时间戳(微秒),用于单调性保护
};

}  // namespace cluster_track

#endif  // CLUSTER_TRACK_GLOBAL_TRACK_H

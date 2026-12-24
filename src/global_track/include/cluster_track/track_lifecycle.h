/* track_lifecycle.h
 *
 * 航迹周期管理 (Track Lifecycle Management) 模块。
 *
 * 与 cluster_track.h 的分工:
 *   cluster_track.h  : 单帧聚类 + 包围盒 + 跨帧匈牙利关联,解决"当前帧的
 *                      box 与上一帧的哪个 box 是同一个目标"(数据关联/ID 重写)。
 *   track_lifecycle.h: 解决"一个目标 id 从诞生、确认到消亡的整个生命周期"
 *                      (本文件),即经典多目标跟踪里的 track management /
 *                      M-N 逻辑,负责命中/丢失计数与航迹状态迁移。
 *
 * 状态机:
 *
 *             命中数达到 confirm_frames(或满足 M/N 判据)
 *   TENTATIVE ───────────────────────────────────────▶ CONFIRMED
 *       │                                                  │
 *       │ 连续丢失达到 max_miss_frames                       │ 连续丢失达到 max_miss_frames
 *       ▼                                                  ▼
 *   DELETED   ◀────────────────────────────────────────────┘
 *
 *   - TENTATIVE(试探):目标已出现,但尚未满足确认条件,不对外发布;
 *   - CONFIRMED(确认):满足确认条件,可对外发布 box/点云;
 *   - DELETED(删除)  :连续丢失超限,航迹终止。
 *
 * 与原"两帧确认"实现的区别:
 *   旧实现只在调用侧记录"上一帧 id 集合",表达力仅限于"这一帧与上一帧都存在";
 *   本模块显式维护每条航迹的 hits/misses/age,因此天然支持"连续 N 帧确认"
 *   (默认 N=3 即三帧确认)与"连续 M 帧丢失删除",并可扩展 M/N 滑窗判据。
 *
 * 典型用法(每帧调用一次 update):
 *   cluster_track::TrackLifecycleManager mgr;
 *   mgr.setConfirmFrames(3);   // 连续 3 帧命中才确认(三帧确认)
 *   mgr.setMaxMissFrames(3);   // 连续 3 帧丢失才删除该航迹
 *
 *   // ... 每帧: 体素下采样 -> 聚类 -> 包围盒 -> obstacleTracking() 之后
 *   std::vector<int> observed_ids;                 // 本帧关联后的稳定 id
 *   for (const auto &b : boxes) observed_ids.push_back(b.id);
 *   mgr.update(observed_ids);                      // 更新 hits/misses 与状态
 *   for (const auto &b : boxes)
 *     if (mgr.isConfirmed(b.id)) publish(b);       // 只发布已确认航迹
 *
 * 语义类型平滑:
 *   如果同时提供每帧观测到的目标类型(update 的第二个参数/重载),
 *   则对航迹存活期间的语义类型做指数衰减投票平滑,避免单帧误分类导致
 *   类型在帧间跳变;平滑结果通过 mgr.smoothedType(id) 查询。
 *
 * 说明:
 *   - 纯头文件实现(header-only),无 ROS / PCL 依赖,便于单测与复用;
 *   - 非线程安全,按"每帧单线程调用一次"设计;
 *   - id 由 cluster_track::ClusterTracker::nextObstacleId() 自增生成,
 *     已终止的 id 不会复活(update 中对 DELETED 航迹的命中会被忽略)。
 */

#ifndef CLUSTER_TRACK_TRACK_LIFECYCLE_H
#define CLUSTER_TRACK_TRACK_LIFECYCLE_H

#include <algorithm>
#include <cstddef>
#include <deque>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace cluster_track {

// =========================== 航迹周期管理器 ===========================
class TrackLifecycleManager {
 public:
  // 航迹状态(与经典 MTT 的 tentative / confirmed / deleted 一致)
  enum class State {
    TENTATIVE = 0,  // 试探:已出现,未满足确认条件,不对外发布
    CONFIRMED = 1,  // 确认:满足确认条件,可对外发布
    DELETED = 2,    // 删除:连续丢失过多,航迹终止
  };

  // 单条航迹的运行时信息(供查询/调试)
  struct TrackInfo {
    int id = -1;                // 航迹 id(与 Box::id 一致)
    State state = State::TENTATIVE;
    int hits = 0;               // 累计命中帧数
    int misses = 0;             // 当前连续丢失帧数(命中即清零)
    int age = 0;                // 自诞生起经过的帧数
    long long first_frame = -1; // 首次出现的帧序号
    long long last_frame = -1;  // 最近一次命中的帧序号
    std::deque<bool> window;    // M/N 判据的命中滑窗(仅 use_mn_ 时维护)
    // 语义类型平滑:各类型累积置信分数 + 平滑后的类型(-1 表示尚无线型观测)
    std::unordered_map<int, double> type_scores;
    int smoothed_type = -1;
  };

  TrackLifecycleManager() = default;
  virtual ~TrackLifecycleManager() = default;

  // --------------------------- 参数配置 ---------------------------
  // 连续命中多少帧才确认。默认 3,即"连续三帧确认"。
  void setConfirmFrames(int n) { confirm_frames_ = (n < 1) ? 1 : n; }
  int confirmFrames() const { return confirm_frames_; }

  // 连续丢失多少帧后删除航迹。默认 3。
  void setMaxMissFrames(int n) { max_miss_frames_ = (n < 1) ? 1 : n; }
  int maxMissFrames() const { return max_miss_frames_; }

  // M/N 判据:N 帧滑窗内命中 M 帧即确认(比"连续 N 帧"更容忍中间丢帧)。
  // 默认关闭;关闭时使用 setConfirmFrames 的"连续命中"判据。
  void setMNLogic(int m, int n) {
    mn_hits_ = (m < 1) ? 1 : m;
    mn_window_ = (n < mn_hits_) ? mn_hits_ : n;
    use_mn_ = true;
  }
  void disableMNLogic() { use_mn_ = false; }
  bool useMNLogic() const { return use_mn_; }
  int mnHits() const { return mn_hits_; }
  int mnWindow() const { return mn_window_; }

  // 是否每帧自动清理已删除航迹(默认开启,避免 tracks_ 无限增长)
  void setPruneDeleted(bool v) { prune_deleted_ = v; }
  bool pruneDeleted() const { return prune_deleted_; }

  // 语义类型平滑参数:每命中一帧,旧类型的分数先乘以 type_decay 再加当前类型 1 分。
  // 取值 (0,1),越小越"健忘"、越大越稳定。默认 0.8。
  void setTypeDecay(double d) { type_decay_ = (d > 0.0 && d < 1.0) ? d : 0.8; }
  double typeDecay() const { return type_decay_; }

  // --------------------------- 每帧更新 ---------------------------
  // 传入本帧已做跨帧关联(id 已重写为稳定 id)的观测 id 列表。
  // 返回本帧处于 CONFIRMED 状态的 id 列表(保持输入顺序,自动去重)。
  std::vector<int> update(const std::vector<int> &observed_ids) {
    return update(observed_ids, std::vector<int>());
  }

  // 带语义类型的观测更新。observed_types 与 observed_ids 一一对应,
  // 类型 < 0 表示该帧未提供类型(不影响航迹状态,也不参与类型平滑)。
  std::vector<int> update(const std::vector<int> &observed_ids,
                          const std::vector<int> &observed_types) {
    ++frame_index_;
    deleted_last_frame_.clear();

    // 0) 本帧无观测:所有存活航迹各记一次丢失(可能触发删除)
    if (observed_ids.empty()) {
      for (auto &kv : tracks_) stepOneFrame(kv.second, false);
      pruneDeletedIfNeeded();
      return std::vector<int>();
    }

    // 1) 去重后的本帧观测集合
    std::unordered_set<int> observed;
    observed.reserve(observed_ids.size() * 2 + 1);
    for (int id : observed_ids) observed.insert(id);

    // 2) 未被观测到的航迹:连续丢失 +1,达到上限则迁移到 DELETED
    for (auto &kv : tracks_) {
      TrackInfo &t = kv.second;
      if (t.state == State::DELETED) continue;
      if (observed.count(t.id)) continue;
      stepOneFrame(t, false);
    }

    // 3) 本帧被观测到的航迹:命中 +1;首见则新建一条 TENTATIVE 航迹。
    //    若提供该帧语义类型,则同时做类型平滑(见 updateType)。
    for (size_t i = 0; i < observed_ids.size(); ++i) {
      const int id = observed_ids[i];
      auto it = tracks_.find(id);
      if (it == tracks_.end()) {
        TrackInfo info;
        info.id = id;
        info.first_frame = frame_index_;
        it = tracks_.emplace(id, std::move(info)).first;
      }
      // 已终止的 id 不再复活
      if (it->second.state == State::DELETED) continue;
      stepOneFrame(it->second, true);
      if (i < observed_types.size()) updateType(it->second, observed_types[i]);
    }

    // 4) 汇总本帧已确认航迹(按输入顺序,去重)
    std::vector<int> confirmed;
    confirmed.reserve(observed_ids.size());
    std::unordered_set<int> emitted;
    emitted.reserve(observed_ids.size() * 2 + 1);
    for (int id : observed_ids) {
      if (!emitted.insert(id).second) continue;
      const auto it = tracks_.find(id);
      if (it != tracks_.end() && it->second.state == State::CONFIRMED)
        confirmed.push_back(id);
    }

    pruneDeletedIfNeeded();
    return confirmed;
  }

  // --------------------------- 状态查询 ---------------------------
  // 是否存在该 id 的航迹记录
  bool has(const int id) const { return tracks_.find(id) != tracks_.end(); }

  // 是否已确认(可对外发布)
  bool isConfirmed(const int id) const {
    const auto it = tracks_.find(id);
    return it != tracks_.end() && it->second.state == State::CONFIRMED;
  }

  // 是否为试探中(尚未确认)
  bool isTentative(const int id) const {
    const auto it = tracks_.find(id);
    return it != tracks_.end() && it->second.state == State::TENTATIVE;
  }

  // 航迹状态(不存在视为 DELETED)
  State stateOf(const int id) const {
    const auto it = tracks_.find(id);
    return (it == tracks_.end()) ? State::DELETED : it->second.state;
  }

  // 累计命中帧数
  int hitCount(const int id) const {
    const auto it = tracks_.find(id);
    return (it == tracks_.end()) ? 0 : it->second.hits;
  }

  // 当前连续丢失帧数
  int missCount(const int id) const {
    const auto it = tracks_.find(id);
    return (it == tracks_.end()) ? 0 : it->second.misses;
  }

  // 航迹存活帧数
  int ageOf(const int id) const {
    const auto it = tracks_.find(id);
    return (it == tracks_.end()) ? 0 : it->second.age;
  }

  // 平滑后的语义类型;航迹不存在或尚未收到带类型的观测时返回 -1。
  int smoothedType(const int id) const {
    const auto it = tracks_.find(id);
    return (it == tracks_.end()) ? -1 : it->second.smoothed_type;
  }

  // 只读访问某条航迹(不存在返回 nullptr)
  const TrackInfo *track(const int id) const {
    const auto it = tracks_.find(id);
    return (it == tracks_.end()) ? nullptr : &it->second;
  }

  // 当前所有已确认航迹的 id(无序)
  std::vector<int> confirmedIds() const {
    std::vector<int> ids;
    ids.reserve(tracks_.size());
    for (const auto &kv : tracks_) {
      if (kv.second.state == State::CONFIRMED) ids.push_back(kv.first);
    }
    return ids;
  }

  // 当前尝试中(未确认)航迹的 id(无序)
  std::vector<int> tentativeIds() const {
    std::vector<int> ids;
    ids.reserve(tracks_.size());
    for (const auto &kv : tracks_) {
      if (kv.second.state == State::TENTATIVE) ids.push_back(kv.first);
    }
    return ids;
  }

  // 本次 update 中刚刚被删除(丢失超限)的航迹 id,便于日志/外设清理
  const std::vector<int> &deletedIdsLastFrame() const {
    return deleted_last_frame_;
  }

  // --------------------------- 统计/重置 ---------------------------
  size_t trackCount() const { return tracks_.size(); }
  size_t tentativeCount() const { return tentativeIds().size(); }
  size_t confirmedCount() const { return confirmedIds().size(); }
  long long frameIndex() const { return frame_index_; }

  // 清空全部航迹状态(例如重新上电/切换场景时调用)
  void reset() {
    tracks_.clear();
    deleted_last_frame_.clear();
    frame_index_ = 0;
  }

  // 状态名,便于日志打印
  static const char *stateName(const State s) {
    switch (s) {
      case State::TENTATIVE: return "TENTATIVE";
      case State::CONFIRMED: return "CONFIRMED";
      case State::DELETED: return "DELETED";
      default: return "UNKNOWN";
    }
  }

 private:
  // 单条航迹在本帧前进一步:hit=true 记命中(丢失计数清零并尝试确认),
  // hit=false 记丢失(达到上限则标记删除)。
  void stepOneFrame(TrackInfo &t, const bool hit) {
    if (t.state == State::DELETED) return;
    ++t.age;

    if (hit) {
      t.last_frame = frame_index_;
      ++t.hits;
      t.misses = 0;
      if (use_mn_) pushWindow(t, true);
      if (t.state == State::TENTATIVE && confirmConditionMet(t))
        t.state = State::CONFIRMED;
      return;
    }

    ++t.misses;
    if (use_mn_) pushWindow(t, false);
    if (t.misses >= max_miss_frames_) {
      t.state = State::DELETED;
      deleted_last_frame_.push_back(t.id);
    }
  }

  // 语义类型平滑:指数衰减投票。
  // 每帧命中时,已有类型的分数先乘以 type_decay,再给本帧类型加 1 分。
  // 取分数最高者作为平滑类型;当前类型的分数与最高分持平时沿用当前类型,
  // 从而抑制单帧误分类导致的类型跳变。type < 0 表示本帧无类型观测。
  void updateType(TrackInfo &t, const int type) {
    if (type < 0) return;
    for (auto &kv : t.type_scores) kv.second *= type_decay_;
    t.type_scores[type] += 1.0;

    int best_type = t.smoothed_type;
    double best_score = 0.0;
    const auto cur = t.type_scores.find(t.smoothed_type);
    if (cur != t.type_scores.end()) best_score = cur->second;
    for (const auto &kv : t.type_scores) {
      if (kv.second > best_score + 1e-6) {
        best_score = kv.second;
        best_type = kv.first;
      }
    }
    t.smoothed_type = best_type;
  }

  // 维护 M/N 判据的定长命中滑窗
  void pushWindow(TrackInfo &t, const bool hit) {
    t.window.push_back(hit);
    while (static_cast<int>(t.window.size()) > mn_window_) t.window.pop_front();
  }

  // 是否满足确认条件(不区分航迹当前状态)
  bool confirmConditionMet(const TrackInfo &t) const {
    if (use_mn_) {
      const int hit_n =
          static_cast<int>(std::count(t.window.begin(), t.window.end(), true));
      return hit_n >= mn_hits_;
    }
    return t.hits >= confirm_frames_;
  }

  void pruneDeletedIfNeeded() {
    if (!prune_deleted_) return;
    for (auto it = tracks_.begin(); it != tracks_.end();) {
      if (it->second.state == State::DELETED)
        it = tracks_.erase(it);
      else
        ++it;
    }
  }

  // --------------------------- 内部状态 ---------------------------
  //  参数初始化
  int confirm_frames_ = 3;   // 连续命中帧数阈值:默认三帧确认
  int max_miss_frames_ = 3;  // 连续丢失帧数阈值:默认三帧丢失删除
  bool use_mn_ = false;      // 是否启用 M/N 判据
  int mn_hits_ = 2;          // M/N 判据中的 M
  int mn_window_ = 3;        // M/N 判据中的 N
  bool prune_deleted_ = true;// 自动清理已删除航迹
  double type_decay_ = 0.8;  // 语义类型平滑的记忆衰减系数 (0,1),越大越稳定

  long long frame_index_ = 0;
  std::unordered_map<int, TrackInfo> tracks_;
  std::vector<int> deleted_last_frame_;
};

}  // namespace cluster_track

#endif  // CLUSTER_TRACK_TRACK_LIFECYCLE_H

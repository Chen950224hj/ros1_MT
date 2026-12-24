/*!
 * @file lane_follow_planner.h
 * @brief 行车规划器（LaneFollow）：编排参考线跟踪 / 绕障 / 会车 / 兜底发布
 *
 * 数据流：
 *   Frame → PrepareCycle / SelectPlannerMode
 *        → PlanWithReference（障碍→决策→Lattice→发布）或兜底分支
 *        → FinalizeCycle → UpdatePlannerResult
 *
 * 发布流水线（ProcessTrajectoryAndPublish）：
 *   1) 分流：无解(HandleInvalid) / 有解(Fill→Gate) / 未跑Lattice(跳过)
 *   2) Fill：异常占位 / 泊车 / 行车 → 控制头（只组装，不发布）
 *   3) Gate：速度合法性 → 档位同步 → 安全门控 → publish 或 102 兜底
 *   4) 刷新停车防抖时间戳（供 SelectPlannerMode）
 *
 * Lattice 轨迹生成内部（LP.LatticePlan）暂不拆分。
 *
 * @author HuPeiLin
 * @date 2025-08-04
 * @version 1.11
 *
 * 1.11：OUTCOME 补 TrackingNearStop / Safety* / published / Stop&Validate
 * 1.10：每周期一条 [OUTCOME] 结局日志（symptom/reason/why），Stage 日志不再混入全量快照
 * 1.9：发布流水线再拆 Gate 子步骤；引入 lane_follow_constants /
 *      TrajectoryPublishInput / LatticePublishBranch
 */

#pragma once

#include <array>
#include <chrono>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "../planning_base/common/frame.h"
#include "lane_follow_cycle_status.h"
#include "lane_follow_constants.h"
#include "planner_base.h"
#include "path/path_struct.h"
#include "reference_point.h"
#include "Obstacle.h"

namespace zpollo {
namespace planning {

/*!
 * @brief 一次发布周期的只读输入快照（避免长参数列表与隐式成员依赖歧义）
 */
struct TrajectoryPublishInput {
    double speed_limit = 0.0;
    std::array<double, 3> actual_init_s{};
    std::array<double, 3> actual_init_d{};
    std::pair<bool, double> judge_boundary{false, 0.0};
    std::chrono::steady_clock::time_point cycle_start_time{};
    int line_cur_index = 0;
};

/*!
 * @brief ProcessTrajectoryAndPublish 分流结果（便于日志/排查）
 */
enum class LatticePublishBranch {
    kSkippedNoLattice,  ///< 未进入 Lattice，走非规划/收尾兜底
    kInvalidOrShort,    ///< 点数过少，走 102 兜底
    kValidTrajectory    ///< 有解，Fill + Gate
};

/*!
 * @brief Gate 阶段最终动作（便于日志/排查）
 */
/*!
 * @brief 车道跟随规划器：一次周期内完成输入更新 → 决策 → 轨迹求解 → 状态回写
 */
class LaneFollowPlanner : public PlannerBase {
public:
    LaneFollowPlanner() = default;
    ~LaneFollowPlanner() = default;

    bool Init() override;
    bool setAllObstacles(const double len = 0) override;
    bool RunOnce(std::shared_ptr<Frame> frame) override;
    void Stop(std::shared_ptr<Frame> frame) override;

    /// 首次出现 19 后的强制保持（19+102）是否激活，供决策输出覆盖使用
    bool IsObstacleStop19HoldActive() const override
    {
        return obstacle_stop_19_hold_active_;
    }

private:
    // ---- RunOnce 编排 ----
    bool ValidateInputs(const std::shared_ptr<Frame> &frame) const;

    enum class CyclePhase {
        kIdle,
        kPrepared,
        kSuppressed,
        kPlanning,
        kPublishing,
        kFallback
    };

    struct CycleState {
        CyclePhase phase = CyclePhase::kIdle;
    };

    void BeginCycle(int inherited_status);
    void SetCyclePhase(CyclePhase phase);
    /// 首次出现 19 后强制保持 19+102 一段时间（防障碍闪动频繁启停）
    void UpdateObstacleStop19Hold();
    /// 巡航≈0 且已低速/空档：所有有效轨迹分支统一改发 102
    bool CruiseZeroShouldDropTrajectory() const;
    void ReportPlannerStatus(int status, PlannerFaultSource source);
    void ClearPlannerStatus(int status);
    void ClearPlannerObstacleStatus();
    void SyncSolverStatus();
    void ResolveFinalPlannerStatus();
    void CommitPlannerStatus(std::shared_ptr<Frame> frame);
    static const char *CyclePhaseName(CyclePhase phase);

    void PrepareCycle(std::shared_ptr<Frame> frame);
    void SelectPlannerMode(std::shared_ptr<Frame> frame);
    bool CanEnterMainPlan() const;

    /*!
     * @brief 主规划路径：障碍 → 拼接起点 → Frenet/ST → 场景决策 → Lattice → 发布
     */
    void PlanWithReference(std::shared_ptr<Frame> frame);

    // ---- 场景决策（改权重 / 状态码，不直接发控制）----
    // 强行超车在 DynamicTrafficRule 映射为 enable_detour，此处与普通绕障同一路径
    void ApplyDetourDecision(std::shared_ptr<Frame> frame,
                             const std::vector<ReferencePoint> &local_reference_line);
    void ApplyMeetingDecision(std::shared_ptr<Frame> frame,
                              const std::array<double, 3> &cur_init_d);
    void UpdateObstacleStopInfo(const std::array<double, 3> &cur_init_s);

    // 周期末统一：按最终状态/停距决定停车目标高亮，并 visualization_obs 一次。
    void PublishObstacleStopHighlight();

    void GenerateLatticeTrajectory(std::shared_ptr<Frame> frame,
                                   InitialConditions &planning_init_point,
                                   double &speed_limit,
                                   const std::vector<const Obstacle *> &obstacles,
                                   double lon_decision_horizon,
                                   const std::array<double, 3> &actual_init_d);

    // ---- 轨迹结果 → 控制 / Frame ----
    /*!
     * @brief Lattice 结果分流总控：无解兜底 / 有解 Fill+Gate，并记耗时与停车防抖
     */
    void ProcessTrajectoryAndPublish(std::shared_ptr<Frame> frame,
                                     const TrajectoryPublishInput &input);

    LatticePublishBranch SelectLatticePublishBranch();
    void RecordCycleTimingAndParkDebounce(
        const std::chrono::steady_clock::time_point &cycle_start_time);

    void HandleInvalidOrShortTrajectory(std::shared_ptr<Frame> frame);

    /*!
     * @brief path_n=0 / 无可用 Lattice 时报告故障条件
     * 优先级：19(或MQTT6) / 24 → 越界或大横偏21(泊车22) → 保留已有15/16 → 默认16
     */
    void ReportNoLatticeFault(const TrajectoryPublishInput &input);

    enum class FallbackSegmentPolicy {
        kInvalidOrShort,  ///< 点数过少兜底后
        kGearMisaligned   ///< 档位未对齐（或 |v|>阈值 二次兜底）后
    };

    struct MissionTransition {
        bool stop_near_route_end = false;
        bool gear_ready = false;
        bool mission_reached = false;
        bool final_segment = false;
    };

    MissionTransition EvaluateMissionTransition(
        const std::shared_ptr<Frame> &frame,
        FallbackSegmentPolicy policy);
    bool ApplyMissionTransition(std::shared_ptr<Frame> frame,
                                const MissionTransition &transition,
                                FallbackSegmentPolicy policy);
    void UpdateSegmentOrDetourAfterFallback(std::shared_ptr<Frame> frame,
                                            FallbackSegmentPolicy policy,
                                            double plan_s = 0.0);

    // 排土线动态过滤框：仅「倒车 + 最后一条参考线」时以终点坐标/航向为基准生成
    // 矩形并写入 PathTimeGraph，否则清空（关闭过滤）。每周期在主规划路径调用。
    void UpdateSandAreaForDumpLine(const std::shared_ptr<Frame> &frame);

    void PublishValidLatticeTrajectory(std::shared_ptr<Frame> frame,
                                       const TrajectoryPublishInput &input);

    double FillLatticeTrajectoryMessage(std::shared_ptr<Frame> frame,
                                        const TrajectoryPublishInput &input);

    void FillAbnormalVelocityPlaceholder(std::shared_ptr<Frame> frame);
    void FillParkingModeTrajectory(const std::array<double, 3> &actual_init_s,
                                   const std::array<double, 3> &actual_init_d,
                                   int line_cur_index);
    void FillDrivingModeTrajectory(std::shared_ptr<Frame> frame);
    void FillPlan2CtrlHeaderFromBestPath();

    // ---- Gate：一次决策，两个出口（跟踪或最小闭环）----
    void GateAndPublishLatticeTrajectory(std::shared_ptr<Frame> frame, double plan_s,
                                         const std::array<double, 3> &actual_init_s,
                                         const std::array<double, 3> &actual_init_d,
                                         const std::pair<bool, double> &judge_boundary);

    // GateContext 只保存本周期门控结果，避免在发布分支中重复计算条件。
    struct GateContext {
        bool velocity_ok = false;
        bool gear_aligned = false;
        bool goal_reached = false;
        bool start_pose_ok = true;
        bool tracking_allowed = false;
    };
    GateContext EvaluateGateState() const;

    // 两个发布出口：正常跟踪轨迹，或最小闭环兜底。
    void PublishGateFallback(std::shared_ptr<Frame> frame, double plan_s,
                             const GateContext &gate);
    void PublishGateTracking(std::shared_ptr<Frame> frame, double plan_s,
                             const std::array<double, 3> &actual_init_s,
                             const std::array<double, 3> &actual_init_d,
                             const std::pair<bool, double> &judge_boundary);

    void ApplySafetyOverridesBeforePublish(
        std::shared_ptr<Frame> frame, const std::array<double, 3> &actual_init_s,
        const std::array<double, 3> &actual_init_d,
        const std::pair<bool, double> &judge_boundary);

    // 发布完成后的观测数据收尾，不参与 Gate 决策。
    void MaybePublishPathVisualization();
    void RecordEndCyclePointFromBestPath();

    void FillMinimalClosedLoopCtrlMsg();

    void HandleNonPlanningBranches(std::shared_ptr<Frame> frame);
    bool ShouldPublishMinimalFallback() const;
    void PublishNonPlanningFallback(std::shared_ptr<Frame> frame, const char *debug_tag);

    void FinalizeCycle(std::shared_ptr<Frame> frame);

    /*!
     * @brief 发布 plan_mode=102 最小闭环
     * @param frame_plan_mode_tag Frame 调试标签（区分调用来源）
     * @param debug_tag 日志字符串
     * @param update_frame_traj 是否写 frame->trajectory_info
     * @param reset_stitch_look_ahead 是否清 s_gap（档位未对齐分支故意不清）
     * @param frame_speed_as_lateral_placeholder Frame 速度用横向无解标记
     */
    void PublishMinimalTrajectory(std::shared_ptr<Frame> frame, int frame_plan_mode_tag,
                                  const char *debug_tag, bool update_frame_traj = true,
                                  bool reset_stitch_look_ahead = true,
                                  bool frame_speed_as_lateral_placeholder = false);

    /*!
     * @brief 阶段过程日志：只打 stage + detail，不附带全量快照（避免混入非本阶段字段）
     */
    void LogPublishDebug(const char *stage, const std::string &detail = "") const;

    /*!
     * @brief 记录本周期最终结局（后写覆盖）；Finalize 统一打一条 [OUTCOME]
     * @param published 本拍是否已向控制 publish（抑制/无发布时为 false，避免读旧 plan_mode 误解）
     */
    void SetCycleOutcome(CycleOutcomeReason reason, const std::string &why = "",
                         bool published = false);
    void MarkCtrlPublished();
    void LogCycleOutcome() const;

    struct CycleOutcome {
        CycleOutcomeReason reason = CycleOutcomeReason::kUnset;
        std::string why;           ///< 人可读因果（本阶段判定式）
        bool published = false;    ///< 本周期是否 ctrl_pub.publish
        int plan_mode = 0;
        double trajectory_first_v = 0.0; // 规划轨迹第一个点的速度
        double ego_v = 0.0;        // 车辆实际速度
        double cruise_v = 0.0;     // 决策巡航
        int gear = 0;              // 档位
        int gear_trigger = 0;      // 档位触发边沿
        int ref_dir = 0;           // 参考线方向
        bool ego_running = false;
        double goal_dis = 0.0;     // 到当前参考线终点的距离
        double stop_dis = 0.0;     // 到当前参考线停止点的距离
        double plan_s = 0.0;       // 当前规划轨迹的长度
        int status = 0;            // 状态码
        int gps = 0;               // GPS状态
        int use_planner = 0;       // 是否使用规划器
        size_t best_path_size = 0; // 当前规划轨迹的点数
        int task_status = -1;      // 决策协议任务状态（本周期落盘值）
    };
    CycleOutcome cycle_outcome_;
    CycleState cycle_state_;
    LaneFollowCycleStatus cycle_status_;
    double cycle_cruise_speed_ = 0.0; ///< Prepare/决策侧本周期 cruise
    ///< 本周期是否为"强行超车"(detour_source=OVERTAKING)：绕障/超车共用底层，
    ///< 但横向边界、限速、故障码需按模式区分，故在周期内缓存一次。
    bool cycle_is_overtaking_ = false;
    ///< 本周期规划起点是否直接取自车态（泊车 B 方案：未跑轨迹拼接）。此时没有"上一周期轨迹"
    ///< 可比，需要在中段补算横向/纵向控制误差并上报（见 PlanWithReference 第 4 步）。
    bool plan_start_from_vehicle_ = false;
    ///< 排土线过滤框可视化缓存（与 PathTimeGraph::sand_area_ 同步，空=未激活）；
    ///< 由 GetObstacle::visualization 随障碍物 MarkerArray 话题
    ///< （/xsj/obstacle/vehicle_obstacles）发布，不新增话题。
    std::vector<Vec2d> sand_area_rect_;
    ///< 跟车/静止切换迟滞状态位（true=当前按跟车处理），配合
    ///< follow_switch_enter/exit_speed_mps 双阈值防模式横跳
    bool is_follow_active_ = false;
    ///< 本周期是否处于跟车（FinalizeCycle 据此抑制障碍停车 19/6 上报）
    bool follow_active_this_cycle_ = false;
    ///< 19 首次出现后的强制保持状态（期间控制强制 102）
    bool obstacle_stop_19_hold_active_ = false;
    bool prev_real_19_ = false;
    ros::Time obstacle_stop_19_hold_until_;
    ///< 巡航≈0 缓停终点锁存 s（进入缓停瞬间按当时车速+制动距离冻结；-1=未锁存）
    double cruise_zero_stop_s_ = -1.0;
    ///< 跟车平顺性状态：前车速度 EMA 滤波值 / 上一周期减速度 / 滤波对应的障碍 id
    ///< （障碍切换时滤波复位，避免沿用上一辆车的速度）
    double obs_speed_filtered_ = 0.0;
    double last_cal_max_a_ = 0.1;
    double last_obs_speed_raw_ = 0.0;  // 上一周期原始前车速度（急停骤降检测用）
    std::string last_obs_id_filter_;

    // 当前安全停距：优先用本周期挡路障碍实际生效的 gap（随场景/障碍类型分档），
    // 无停障时回退 yaml 默认。跟车状态窗口（保持/退出/恢复）统一用它，不再听决策覆盖。
    double CurrentFollowDistance() const
    {
        const double g = global_result.stop_gap;
        return (std::isfinite(g) && g > 0.0) ? g : Config_.FLAGS_follow_distance;
    }

};

}  // namespace planning
}  // namespace zpollo
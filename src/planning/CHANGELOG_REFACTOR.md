# planning 包重构修改对比（核对用）

> 本阶段范围：**`PlannerBase` + `LaneFollowPlanner` 按数据流清理**；Lattice 轨迹生成内部、其它 planner / 编排层暂不重构。

对照基准：

| 侧 | 路径 | 说明 |
|----|------|------|
| **改前** | `legacy/lane_follow_planner.{h,cpp}.disabled`、`legacy/planner_base.cpp.disabled` | `RunOnce` 单体 + 臃肿基类 |
| **改后** | `planner/lane_follow_planner.*`、`planner/planner_base.*` | 阶段拆分 + 删死代码/死成员；`LP.LatticePlan` 仍整块调用 |

启动命令仍为：`rosrun planning planning`。

---

## 1. 一句话结论

**对外行为（节点名 / 话题 / `plan_mode` / `PlannerStatus` / Frame 回写）保持等价**；`RunOnce` 按数据流拆阶段，`PlannerBase` 按「输入→拼接→输出」收敛成员，去掉未实现接口与不可达分支。

---

## 2. 目录与文件映射

### 2.1 文件级对照

| 改前 | 改后 | 说明 |
|------|------|------|
| `planner/lane_follow_planner.cpp` 全文 | 同路径，阶段方法拆分 | 原文件迁至 `legacy/*.disabled` |
| `planner/lane_follow_planner.h` | 同路径，声明私有阶段方法 | Init / setAllObstacles 改出线到 `.cpp` |
| （无） | `legacy/README.md` | 归档说明 |
| （无完整对照） | `CHANGELOG_REFACTOR.md` | 本文件 |
| `README.md` | 补充 LaneFollow 阶段说明 | 见第 6.2 节 |

### 2.2 行数对照（约）

| 项 | 改前 | 改后 |
|----|------|------|
| `lane_follow_planner.cpp` | ~1843 | ~1570（切段共用后） |
| `lane_follow_planner.h` | ~66 | ~146 |
| `planner_base.h` | ~260 | ~178（按数据流分组） |
| `planner_base.cpp` | ~459 | ~370 |

---

## 3. 类 / 符号迁移表

| 改前 | 改后 | 说明 |
|------|------|------|
| `RunOnce` 内联全流程 | `ValidateInputs` → `PrepareCycle` → `SelectPlannerMode` → `PlanWithReference` / `HandleNonPlanningBranches` → `FinalizeCycle` | 编排等价 |
| 绕障分支（原 ~387–470） | `ApplyDetourDecision` | 逻辑搬迁 |
| 会车分支（原 ~472–538） | `ApplyMeetingDecision` | 逻辑搬迁 |
| 障碍停车距离（原 ~540–597） | `UpdateObstacleStopInfo` | 逻辑搬迁 |
| `use_what_planner==2` + `LP.LatticePlan`（原 ~599–717） | `GenerateLatticeTrajectory` | **内部算法不拆** |
| 轨迹发布 / plan_mode（原 ~719–1507） | `ProcessTrajectoryAndPublish` → `HandleInvalidOrShortTrajectory` / `PublishValidLatticeTrajectory` | 无解与有解分流 |
| `PublishValidLatticeTrajectory` 单体 | `FillLatticeTrajectoryMessage` → `GateAndPublishLatticeTrajectory` | 填点 vs 档位/越界门控；编排函数仍保留 |
| Fill 内泊车/行车大分支 | `FillAbnormalVelocityPlaceholder` / `FillParkingModeTrajectory` / `FillDrivingModeTrajectory` / `FillPlan2CtrlHeaderFromBestPath` | 按模式拆填点；行为等价 |
| 多处 `plan_mode=102` 拼装 | `PublishMinimalTrajectory`（含 `reset_s_gap` / Frame 占位速度） | Stop / 无解 / 非规划 / Gate `|v|>11` / 档位未对齐 / Finalize |
| 切段/需绕障重复逻辑 | `UpdateSegmentOrDetourAfterFallback`（`kInvalidOrShort` / `kGearMisaligned`） | **策略不等价**，用枚举保留差异 |
| `Init` / `setAllObstacles` 写在头文件 | 移至 `.cpp` | `setAllObstacles` **补 `return flag`**（改前缺 return） |

命名空间仍为 `zpollo::planning`。

---

## 4. 对外接口对照（应等价）

| 项 | 改前 | 改后 | 是否等价 |
|----|------|------|----------|
| 可执行目标名 `rosrun planning planning` | ✅ | ✅ | ✅ |
| 节点名 `planning` | ✅ | ✅ | ✅ |
| 订阅话题列表 | 见 README §4.1 | 不变 | ✅ |
| 发布话题列表 | 见 README §4.2 | 不变 | ✅ |
| `ctrl_pub` 话题 `plan_info_ctrl` | ✅ | ✅ | ✅ |
| `PlannerStatus` / `plan_mode` 语义 | ✅ | ✅ | ✅ |
| 默认配置路径 | ✅ | ✅ | ✅ |

---

## 5. 行为细微差异

| 项 | 说明 | 影响评估 |
|----|------|----------|
| `setAllObstacles` 补 return | 改前无 return（UB）；现返回 `gob_->setAllObstacles` 结果 | 与直觉一致 |
| `Stop` / 兜底共用 `PublishMinimalTrajectory` | 字段与改前对齐 | 无运行时差异 |
| 删除 `else if (ref && false)` 整支 | 条件恒 false，本就不可达 | **无运行时差异** |
| 删除未实现的基类接口声明 | `plan`/`multi_plan`/`UpdateObstacles`/… 无定义且主链路未调 | 无链接/行为影响 |
| 删除未使用成员 | `referenceline_pub`、`routing_thread_`、`filename_*`、`AllObstacle_1` 等 | 无运行时差异 |
| Lattice / PathTimeGraph 算法 | **未改** | — |

### 5.1 `PlannerBase` 删除清单（死代码）

**未实现且主链路未调用的方法声明：**  
`UpdateObstacles`、`steeringAngleToCurvature`、`set_stop_point`、`set_online_cruise_speed`、`set_lattice_target`、`setObstacles`、`online_enable`、`history_line_clear`、`detour_enable`、`calNarrowRoadSRange`、`plan`、`multi_plan`、`getPlanningUpdate`。

**未使用成员（示例）：**  
`what_ego_type`、`has_stop`、`cur_target_line`、`reference_mode`、`filename_*`、`local_paths_*`、`path_pose_subscriber*`、`referenceline_pub`、`marker`、`subcriber_*`、`routing_thread_`、`reference_path`、`start_pose_`、`reference_line_1_0/0_1`、`AllObstacle_1`、`data_mutex` 等。

---

## 6. `RunOnce` 阶段对照（含「为什么」）

```text
ValidateInputs
PrepareCycle              # 快照参考线/车态；场景暂固定 PARKING→plan_mode
SelectPlannerMode         # 贴障/绕障不足时间窗 → use_what_planner=100 抑制 Lattice
CanEnterMainPlan          # 需 GPS 固定解(42)，否则定位不可用只发兜底
  ├─ PlanWithReference
  │    ApplyDetourDecision   # 有空隙才绕；连续>20周期确认结束，防抖
  │    ApplyMeetingDecision  # 与绕障互斥；会车右偏 -0.5m + 横向权重
  │    UpdateObstacleStopInfo# stop_dis 供抑制规划与决策故障码
  │    GenerateLatticeTrajectory  # 组目标后 LP.LatticePlan（内部不拆）
  │    ProcessTrajectoryAndPublish
  │      ├─ 点数≤3 → HandleInvalidOrShortTrajectory（102 + 完成/需绕障）
  │      └─ 有解   → PublishValidLatticeTrajectory
  │                   ├─ FillLatticeTrajectoryMessage
  │                   │    ├─ FillAbnormalVelocityPlaceholder  # |v|>11 占位
  │                   │    ├─ FillParkingModeTrajectory        # plan_mode 1/102
  │                   │    ├─ FillDrivingModeTrajectory        # plan_mode 2
  │                   │    └─ FillPlan2CtrlHeaderFromBestPath
  │                   └─ GateAndPublishLatticeTrajectory # |v|/档位/越界门控后发布
  └─ HandleNonPlanningBranches
FinalizeCycle             # 绕障轮廓 / 状态收敛 / UpdatePlannerResult
```

| plan_mode | 含义 | 何时 |
|-----------|------|------|
| `1` | 泊车跟踪 | `FLAGS_plan_mode` 且轨迹合法 |
| `2` | 行车跟踪 | 非泊车且轨迹合法 |
| `102` | 最小闭环 | 无解、越界、误差大、档位未对齐、Stop |
---

## 7. 构建系统对比

| 项 | 改前 | 改后 |
|----|------|------|
| `add_executable(planning ...)` | `planner/*.cpp` 通配 | 不变（无动态库） |
| legacy | — | `*.disabled` 不编入 |

---

## 8. 建议核对清单

- [x] `catkin_make --pkg planning` 通过
- [ ] 正常巡航：`plan_mode` 1/2，轨迹点数正常
- [ ] 无解 / GPS 异常：`plan_mode=102` 最小轨迹
- [ ] 绕障开/关：`detour_flag` / `PLANNER_DETOUR_NOT_ENOUGH` / `finish_detour`
- [ ] 会车偏置与横向权重切换
- [ ] 停车需绕障：`PLANNER_OBSTACLE_STOP_NEED_DETOUR` 与 `obs_park_time_`
- [ ] `Stop()`：仅控制侧 102，不污染 Frame 轨迹缓存
- [ ] 决策 / MQTT 主故障码与改前一致

---

## 9. 快速 diff 命令

```bash
diff -u src/planning/legacy/lane_follow_planner.cpp.disabled \
        src/planning/planner/lane_follow_planner.cpp | less
```

---

## 10. 本轮增量（Fill / 102 / 切段共用）

| 项 | 说明 |
|----|------|
| 行为 | **等价**：拆函数与收敛拼装；切段两策略差异显式保留 |
| `PublishMinimalTrajectory` | `reset_s_gap`、`frame_speed_as_lateral_placeholder` |
| `UpdateSegmentOrDetourAfterFallback` | 无解：空档才切段、简单需绕障；档位未对齐：清 s_gap、任务完成清参考、绕障判断更严 |
| Gate / Finalize 102 | 走 Minimal |

**未收敛（有意保留）：** 泊车填点内只改 `plan_mode` 不立即发布的 102；门控内「误差/越界」仅改 mode 后仍发已填轨迹。

## 11. 后续可选

- 重构 Lattice / PathTimeGraph / 拼接内部
- 编排层 `PlanningCore`、其它 planner（valet 等）
- 评估是否统一 `kInvalidOrShort` 与 `kGearMisaligned` 的业务语义（属行为变更，需单独评审）

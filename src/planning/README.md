# planning 包说明

矿卡 / 混动卡车系统中的 **轨迹规划** 节点：将决策任务与命令转为控制可用的局部轨迹，并回写状态给决策 / MQTT / 监控。

版本字符串（节点启动打印）：`ZL-DQ-KK-ZT115G-OOO-planning-3.0.0`

---

## 1. 职责概览（分层）

| 层级 | 位置 | 作用 |
|------|------|------|
| 协议层 | `src/common` 消息 | 任务 / 命令 / 轨迹 / 状态 / 监控定义 |
| I/O 边界 | `planning_component/` | 订阅协议输入、发布协议输出、调度核心线程 |
| 编排层 | `PlanningCore` | 路由 → 参考线 → 交通规则 → planner → 回写 |
| 中间上下文 | `Frame` | 一次规划周期的输入 / 中间状态 / 输出 |
| 算法层 | `planner/`（如 `LaneFollowPlanner`） | 车道跟随、绕障、会车、停车、兜底轨迹 |

**主链路**

```text
任务/命令 → 路由 → 参考线 → 场景判断 → 轨迹规划 → 状态回写
```

### 1.1 `LaneFollowPlanner::RunOnce` 阶段（本阶段已拆分）

```text
ValidateInputs → PrepareCycle → SelectPlannerMode
        ↓
  CanEnterMainPlan ?（GPS 固定解 42）
   ├─ 是 → PlanWithReference
   │         绕障(有空隙才绕, >20周期确认结束)
   │         会车(与绕障互斥, 右偏 -0.5m)
   │         → GenerateLatticeTrajectory（内部不拆）
   │         → 无解:102兜底
   │         → 有解: Fill（异常/泊车/行车/控制头）→ Gate（档位/越界门控）→ plan_mode 1|2|102
   └─ 否 → HandleNonPlanningBranches
        ↓
FinalizeCycle → UpdatePlannerResult
```

对照与核对见 `CHANGELOG_REFACTOR.md`。**内部轨迹生成（`LP.LatticePlan`）本阶段不重构。**

---

## 2. 目录结构（业务视角）

```text
src/planning/
├── planning_component/     # 节点入口 + PlanningCore 编排
├── planning_base/common/   # Frame / PlanningStatus / RoutingInfo
├── global_routing/         # 任务 → RoutingInfo（含泊车路径）
├── reference_line/         # RoutingInfo → ReferenceLine
├── mine_traffic_rule/      # 命令/任务状态 → PlanningTarget
├── planner/                # LaneFollowPlanner 等算法实现
├── util/                   # 日志、录包、配置
├── legacy/                 # 改前单体归档（不参与编译）
├── README.md               # 本说明
└── CHANGELOG_REFACTOR.md   # 语义重构对照
```

设计约定（与仓库模块重构模板对齐的部分）：

- 以 `src/common` 协议为语义基准
- 以 `Frame` 为全链路上下文
- 注释按「业务阶段 / 分支原因 / 状态码 / 参数含义」补充，不删必要注释
- **不改对外话题与节点名**；本阶段重点：`LaneFollowPlanner` 流程拆分

---

## 3. 运行方式

工作空间根目录：

```bash
source devel/setup.bash
catkin_make --pkg planning
# 或
catkin_make -DCATKIN_WHITELIST_PACKAGES="planning"

rosrun planning planning
```

节点名：`planning`（`ros::init(..., "planning")`）。

---

## 4. 话题与接口

### 4.1 订阅（协议输入）

| 话题 | 类型 | 写入 Frame |
|------|------|------------|
| `/chassis_state_1` | `cansensor/chassis_state` | `chassis` |
| `/gps_data` | `gpscom/Gpscom` | `localization` |
| `/trigger_decision2plan_task` | `common/TriggerDes2PlanTask` | `current_task`，置 `has_new_task` |
| `/trigger_decision2plan_cmd` | `common/TriggerDes2PlanCommand` | `current_command`，置 `has_new_command`；`type=8` 携带临时限速，跟车距离使用规划侧默认值 |
| `/planning_mqtt_info` | `common/Mqtt2Planning` | `current_cooperation` |

### 4.2 发布（协议输出）

| 话题 | 类型 | 来源 |
|------|------|------|
| `/des_status_info` | `common/Planning2Decision` | `frame->des_status_info` |
| `/mqtt_status_info` | `common/Planning2Mqtt` | `frame->mqtt_status_info` |
| `/planning_monitor_info` | `common/Planning2Monitor` | 组件侧 `monitor_msg_` |
| `/trajectory_info` | `common/Planning2Control` | 已 advertise；当前主路径由 planner 内部发布轨迹 |

---

## 5. 编排层 `PlanningCore::Proc` 阶段

1. 刷新输出时间戳 / 清理 MQTT 未行驶轨迹
2. 新任务或路径冲突（`primary_fault==5`）时重建路由与参考线
3. `DynamicTrafficRule::ApplyRule`：任务状态 + 命令 → `PlanningTarget`
4. `LaneFollowPlanner::RunOnce`：轨迹求解与状态回写
5. `TopicProcessor` 按场景录包；各阶段耗时写入 `PlanningStatus`

关键命令 type：`1` 开启 / `2` 继续 / `3` 绕障 / `4` 停止点 / `5` 缓停 / `6` 急停 / `8` 限速 / `9` 关闭。

---

## 6. 关键对象语义

| 对象 | 是什么 | 业务意义 |
|------|--------|----------|
| `Frame` | 一次规划周期总上下文 | 输入/中间/输出汇聚点 |
| `PlanningStatus` | 过程状态 | 参考线索引、障碍摘要、耗时 |
| `PlannerResult` | 规划结果摘要 | 误差、场景标志、写回协议前的中间结果 |
| `PlannerStatus` | 业务状态码集合 | 成功/绕障不足/无解/任务完成等 |
| `RoutingInfo` | 全局路由中间结果 | 参考线生成输入 |
| `PlanningTarget` | 规划目标 | 巡航速度、停止点、是否允许绕障 |

详见 `CHANGELOG_REFACTOR.md` 中的状态码说明表。

---

## 6.1 PlannerBase 回写链路

```text
UpdateReferenceLine / UpdateVehicleState / UpdateScenario
        ↓
RunOnce 求解 → global_result
        ↓
┌─ ctrl_pub("plan_info_ctrl")     → 控制（Plan_2_ctrl，含 plan_mode）
├─ frame->trajectory_info         → Planning2Control 缓存
├─ des_status_info.primary_fault  → 决策主故障码（PlannerStatus）
└─ UpdatePlannerResult            → obs_status / plan_status / planning_status
```

| plan_mode | 含义 |
|-----------|------|
| `1` / `2` | 正常跟踪（与 mpc_mode 等相关） |
| `102` | 最小闭环兜底（轨迹无效、GPS 异常、越界、编排 Stop 等） |

`Stop()`：只发 `plan_mode=102` 最小轨迹，不走完整状态收敛。

---

## 7. 运行时模型

- 回调线程：`ros::spin` 刷新 Frame 输入
- 核心线程：`RunCycle` 循环调用 `Proc`，周期末 `sleep(50ms)`
- 日志定时器：0.1s 写盘

---

## 8. 依赖

见 `package.xml` / `CMakeLists.txt`（`roscpp`、`common`、`gpscom`、`cansensor`、OSQP 等）。

---

## 9. 相关文档

- 重构对照与核对清单：[CHANGELOG_REFACTOR.md](./CHANGELOG_REFACTOR.md)
- 仓库通用模板：[`docs/MODULE_REFACTOR_TEMPLATE.md`](../../docs/MODULE_REFACTOR_TEMPLATE.md)

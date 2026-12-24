# PlannerBase 与 LaneFollowPlanner 实车调参指南

本文梳理 `PlannerBase` 和 `LaneFollowPlanner` 的规划流程、关键参数、实际生效值、覆盖关系及推荐调参顺序，面向实车联调和问题定位。

> 适用代码：
>
> - `planner/planner_base.h`
> - `planner/planner_base.cpp`
> - `planner/lane_follow_planner.h`
> - `planner/lane_follow_planner.cpp`
> - `planner/lane_follow_constants.h`
> - `planner/config/configs_truck.yaml`（矿卡 profile）/ `planner/config/configs_robust.yaml`（物流小车 profile）
> - `planner/planner_src/common/Config.cpp`

---

## 1. 整体规划流程

### 1.1 PlannerBase 公共职责

`PlannerBase` 负责 LaneFollow、Valet 等规划器共用的数据准备：

1. `UpdateReferenceLine`：更新参考线点、累计 `s` 和参考方向。
2. `UpdateVehicleState`：更新 GPS 状态、位置、速度、航向和档位边沿。
3. `UpdateScenario`：根据 `DRIVING/PARKING/UNKNOWN` 覆盖场景参数。
4. `ComputeStitchingTrajectory`：由当前车态和上一周期轨迹计算本周期规划起点。
5. `UpdatePlannerResult`：把规划结果回写到 `Frame`，供决策和监控使用。

```text
Frame 输入
  → UpdateReferenceLine
  → UpdateVehicleState
  → UpdateScenario
  → ComputeStitchingTrajectory
  → 子类 RunOnce/LatticePlan
  → UpdatePlannerResult
```

### 1.2 LaneFollowPlanner 单周期流程

```text
RunOnce
  ├─ ValidateInputs
  ├─ PrepareCycle
  │    ├─ UpdateReferenceLine
  │    ├─ UpdateVehicleState
  │    ├─ UpdateScenario
  │    └─ 初始化周期状态
  ├─ SelectPlannerMode
  │    └─ 判断是否因贴障或绕障不足抑制 Lattice
  ├─ CanEnterMainPlan
  │    ├─ 是：PlanWithReference
  │    └─ 否：HandleNonPlanningBranches
  └─ FinalizeCycle
       ├─ 状态收敛
       ├─ 必要时发布 plan_mode=102
       └─ UpdatePlannerResult
```

`PlanWithReference` 的主要阶段：

```text
障碍采集
  → 上周期轨迹拼接
  → 设置正向/倒向参数
  → 参考线匹配及 Frenet 转换
  → 构建 PathTimeGraph/ST 图
  → 绕障决策
  → 会车决策
  → 更新障碍停车距离
  → LatticePlan
  → Fill 控制轨迹
  → 速度/档位/越界安全 Gate
  → 发布跟踪轨迹或 102 最小闭环
```

---

## 2. 参数来源与优先级

实际调参前必须区分三种来源，避免出现“修改 YAML 但车辆行为不变”。

### 2.1 YAML 启动参数

配置文件（按车型 profile 二选一）：

`planner/config/configs_truck.yaml`（矿卡）/ `planner/config/configs_robust.yaml`（物流小车）

加载位置：

`planner/planner_src/common/Config.cpp`

特点：

- 全局 `Config_` 构造时一次性读取；
- 加载哪个 profile 由 `src/planning/config/planning.ini` 的 `[vehicle] type` 决定
  （`truck` / `robust`），也可用环境变量 `PLANNING_VEHICLE_TYPE` 临时覆盖；
- 使用相对路径 `src/planning/planner/config/configs_<车型>.yaml`；
- 车型差异只允许出现在 profile 文件里：车辆几何、限速、gap 等数值，
  以及 `speed_source`（`gps` 矿卡 / `chassis` 物流小车）和
  `fixed_scenario`（物流小车 `"PARKING"`，矿卡留空 = 用决策下发的 `path_type`）；
  两份 profile 的 key 集合保持一致，代码侧不再为车型分叉；
- 不是 ROS 动态参数；
- 修改后需要重启规划进程；
- 节点工作目录必须能正确解析该路径。

### 2.2 代码运行时覆盖参数

以下参数虽在 YAML 中定义，但会被场景或规划流程重新赋值：

- `FLAGS_plan_mode`
- `FLAGS_cur_gear`
- `FLAGS_default_reference_line_width`
- `FLAGS_lateral_ignore_buffer`
- `FLAGS_weight_lon_collision`
- `FLAGS_weight_centripetal_acceleration`
- `FLAGS_weight_lateral_offset`
- `FLAGS_weight_lateral_derivative`
- `FLAGS_weight_lateral_second_order_derivative`
- `FLAGS_default_reference_line_offset`
- `FLAGS_detour_epsilon`
- `obstacle_ignore_distance`
- `obstacle_collision_distance`
- `default_init_speed`

调试这些参数时，应以代码运行时值为准，而不是 YAML 初值。

### 2.3 上游 Frame/PlanningTarget 参数

下列目标由上游决策和参考线模块输入：

- `planning_target.cruise_speed()`
- `planning_target.stop_point()`
- `planning_target.enable_detour()`
- `planning_status.path_type`
- `current_reference_line`
- `reference_direction`
- `des_status_info.primary_fault`

最终 Lattice 目标速度主要来自 `frame->planning_target.cruise_speed()`。只修改 YAML 的 `default_cruise_speed`，通常不能改变最终规划速度。

### 2.4 参数生效优先级

```text
YAML 初值
  < 场景/方向运行时覆盖
  < LaneFollow 分支动态覆盖
  < PlanningTarget 决策目标
  < 发布前安全 Gate
```

---

## 3. 车辆模型与几何参数

这是实车调参的最高优先级。几何参数错误时，不应通过代价权重补偿。

| 参数 | 当前 YAML 值 | 主要作用 |
|---|---:|---|
| `FLAGS_vehicle_length` | 2.24 m | 车辆纵向碰撞包络 |
| `FLAGS_vehicle_width` | 1.14 m | 车辆横向碰撞包络 |
| `front_edge_to_center` | 1.87 m | 定位点到车辆前缘距离 |
| `back_edge_to_center` | 0.40 m | 定位点到车辆后缘距离 |
| `left_edge_to_center` | 0.57 m | 定位点到左侧边缘距离 |
| `right_edge_to_center` | 0.57 m | 定位点到右侧边缘距离 |
| `wheel_base` | 1.47 m | 曲率转前轮转角 |
| `max_steer_angle` | 0.35 rad | 最大转向角约束 |
| `max_steer_angle_rate` | 0.0349 | 最大转角变化率 |
| `steer_ratio` | 1 | 转向传动比 |
| `min_turn_radius` | 5.0539 m | 最小转弯半径 |

曲率到控制角的换算为：

\[
\delta = \arctan(L\kappa)
\]

其中 \(L\) 为 `wheel_base`，\(\kappa\) 为轨迹曲率。

### 3.1 实车确认项

1. 定位点位于后轴中心、车辆中心还是 IMU 安装点。
2. 四个 edge 参数是否都相对同一定位点。
3. 车辆宽度是否包含轮胎外廓及安全余量。
4. `wheel_base` 是否为真实轴距。
5. 控制协议的 `angle` 表示曲率、前轮角还是方向盘角。
6. `angle` 单位是度还是弧度。

### 3.2 当前协议风险

当前代码中存在不同的 `angle` 填法：

- 控制消息头通过 `atan(wheel_base * kappa)` 转为角度；
- 部分轨迹点直接写入 `±kappa`。

调转向参数前应先与控制模块确认协议，否则可能出现“消息头是角度、轨迹点是曲率”的语义差异。

---

## 4. PlannerBase 轨迹拼接参数

当前 LaneFollow 调用拼接时使用：

| 参数 | 当前值 | 作用 |
|---|---:|---|
| `planning_cycle_time` | 0.1 s | 无历史轨迹时车态外推时域 |
| `preserved_points_num` | 20 点 | 保留上一周期匹配点之前的轨迹点数 |
| `replan_by_offset` | true | 开启横纵向偏差检查 |
| `s_gap` | 动态累计 | 向上一周期轨迹前方多取的点数 |
| 运动学积分步长 `dt` | 0.05 s | 无历史轨迹时自行车模型积分步长 |

### 4.1 静止状态阈值

当满足以下两个条件时，直接使用当前车态作为规划起点：

- `|v| < 0.1 m/s`
- `|a| < 0.4 m/s²`

否则使用后轴中心运动学自行车模型外推。

### 4.2 拼接偏差重规划阈值

| 模式 | 横向偏差阈值 | 纵向偏差阈值 |
|---|---:|---:|
| 泊车 | 10 m | 100000 m |
| 行车 | 100000 m | 100000 m |

当前阈值实际非常宽松，行车模式几乎不会因位置偏差触发重新初始化。若出现以下现象，应优先检查并收紧阈值：

- 新轨迹仍从旧位置起步；
- 车辆偏离后继续接续旧轨迹；
- 拼接点离当前车位过远；
- 控制横向误差持续增大。

### 4.3 参数影响

- 增大 `preserved_points_num`：轨迹连续性更好，但对新车态响应更慢。
- 减小 `preserved_points_num`：更快响应位置变化，但可能增加轨迹抖动。
- 增大 `planning_cycle_time`：无历史轨迹时起点外推更远。
- `s_gap` 持续增大：可缓解短轨迹走不动，但可能使起点跳得过远。

---

## 5. 场景参数覆盖

`UpdateScenario` 每周期根据 `path_type` 设置规划模式：

| `path_type` | `FLAGS_plan_mode` |
|---|---|
| `DRIVING` | false |
| `PARKING` | true |
| `UNKNOWN` | false |

同时三个场景都会把以下参数覆盖为：

| 参数 | YAML 值 | 实际运行值 |
|---|---:|---:|
| `FLAGS_lateral_ignore_buffer` | 0.8 m | 1.0 m |
| `FLAGS_default_reference_line_width` | 7.5 m | 1.74 m |

因此直接修改 YAML 中这两个值不会改变 LaneFollow 当前运行行为。还需确认 `FLAGS_default_reference_line_width` 在下游表示全宽还是单侧半宽。

---

## 6. 进入规划与规划抑制条件

### 6.1 主规划入口条件

必须同时满足：

- `set_reference == true`
- `reference_points` 非空
- `gps_status == 42`

否则不进入主规划，并可能发布 `plan_mode=102`。

规划没有输出时，应先检查定位和参考线，不要立即调整 Lattice 权重。

### 6.2 贴障抑制 Lattice

以下条件会将 `use_what_planner` 从 `2` 切换为 `100`，即本周期不运行 Lattice：

| 条件 | 当前阈值 |
|---|---:|
| MQTT 障碍距离过近 | `<= 40 m` |
| 一般停车距离过近 | `<= 1.0 m` |
| 倒车停车距离过近 | `<= 0.21 m` |
| 障碍停车防抖时间 | `1.0 s` |
| 绕障空间不足防抖时间 | `1.0 s` |

阈值过大时，车辆可能在障碍物前较远处就停止重规划并持续输出 102；阈值过小时，车辆贴障后仍反复规划，可能产生冲撞趋势或轨迹抖动。

## 7. 速度与纵向调参

### 7.1 速度来源

速度来源存在多层覆盖关系：

1. `PrepareCycle` 每周期设置：
   - 前进默认巡航：`5.0 m/s`
   - 倒车默认巡航：`3.0 m/s`
2. 按参考方向进行前进/倒车限速。
3. `GenerateLatticeTrajectory` 中根据横向误差、曲率、绕障状态计算中间限速。
4. 最终使用 `frame->planning_target.cruise_speed()`。
5. 绕障时构造 `PlanningTarget` 后强制目标速度为 `1.0 m/s`。

因此正常场景真正进入 Lattice 的目标速度主要由 `planning_target.cruise_speed()` 决定。

### 7.2 中间限速规则

当 `v_init < 11.0 m/s` 时，会根据以下条件计算中间限速：

| 条件 | 当前动作 |
|---|---|
| 横向误差大、曲率大且车辆速度高 | `max(2.7, v_init - 1.0)`，再与协议上限取小 |
| `|actual_init_d[0]| >= 0.8 m` | 触发降速逻辑 |
| `actual_init_d[0] > 1.0 m` | 限速 `1.0 m/s` |
| `actual_init_d[0] > 1.35 m` | 限速 `0.5 m/s` |
| 绕障 | 中间限速 `1.8 m/s` |

但这些中间限速随后被 `frame->planning_target.cruise_speed()` 覆盖。若实车出现横向误差很大但速度不降，应先排查这一覆盖关系。

### 7.3 纵向边界与采样参数

| 参数 | 当前值 | 作用 |
|---|---:|---|
| `FLAGS_speed_lower_bound` | -0.1 m/s | 速度下界 |
| `FLAGS_speed_upper_bound` | 10.0 m/s | 速度上界 |
| `FLAGS_longitudinal_acceleration_lower_bound` | -4.0 m/s² | 制动下界 |
| `FLAGS_longitudinal_acceleration_upper_bound` | 0.7 m/s² | 加速上界 |
| `FLAGS_longitudinal_jerk_lower_bound` | -1.0 m/s³ | jerk 下界 |
| `FLAGS_longitudinal_jerk_upper_bound` | 1.0 m/s³ | jerk 上界 |
| `FLAGS_trajectory_time_length` | 8.0 s | 轨迹时间长度 |
| `FLAGS_trajectory_time_resolution` | 0.1 s | 时间采样分辨率 |
| `FLAGS_trajectory_space_resolution` | 0.4 m | 空间采样分辨率 |
| `FLAGS_num_velocity_sample` | 6 | 终端速度采样数 |
| `FLAGS_min_velocity_sample_gap` | 1.0 m/s | 速度采样间隔 |

常见方向：

- 加速太慢：适当增加加速度上界，检查目标速度代价。
- 刹车过急：降低允许制动绝对值，增加 jerk 权重，并验证停车距离。
- 速度跳变：增加 `FLAGS_weight_lon_jerk` 或减小速度采样间隔。
- 低速无解：减小速度采样间隔或增加速度采样数量。
- 计算时间高：减少采样数量、缩短轨迹时间或降低采样密度。

### 7.4 纵向代价权重

| 参数 | YAML 值 | 主要作用 |
|---|---:|---|
| `FLAGS_weight_target_speed` | 1.0 | 追踪目标速度 |
| `FLAGS_weight_dist_travelled` | 10.0 | 鼓励向前行驶 |
| `FLAGS_weight_lon_objective` | 7.0 | 纵向目标代价 |
| `FLAGS_weight_lon_jerk` | 1.0 | 纵向平顺性 |
| `FLAGS_weight_lon_collision` | 0.5 | 纵向碰撞代价 |
| `FLAGS_weight_centripetal_acceleration` | 2.0 | 向心加速度舒适性 |

`FLAGS_weight_lon_collision` 会被运行时覆盖：

- 正常行驶/会车：`100.5`
- 绕障：`0.5`

正常模式该权重越大，越倾向于纵向减速或停车；绕障模式降低该权重，为横向绕行提供空间。

`FLAGS_weight_centripetal_acceleration` 也会按速度和方向动态计算：

- 前进：`max(2.0, v_init * 2.3)`
- 倒车：`max(1.5, v_init / 0.9 * 2.2)`
- `v_init < 1.0 m/s` 时会设置为 `2.0`

该权重越大，高速大曲率轨迹越不容易被选中，但窄路和急弯可能更容易无解。

### 7.5 `default_init_speed`

YAML 初值为 `0.3 m/s`，但有效轨迹 Fill 时会重新设置：

- 当前车速 `<=0.7 m/s` 且停车距离 `>3.0 m`：`min(speed_limit, 0.37)`；
- 其他情况：`min(speed_limit, 0.2)`。

规划前还会保证：

```text
v_init >= Config_.default_init_speed
```

参数过大可能导致接近停车点时仍被抬速；参数过小可能导致低速采样退化、起步不动。

---

## 8. 障碍物与 ST 图参数

### 8.1 ST 图前瞻

当前流程中：

| 参数/变量 | 当前值 | 作用 |
|---|---:|---|
| ST 空间规划范围 | 100 m | 障碍和速度决策的纵向范围 |
| `dynamic_obs_predict_time` | 4.0 s | 动态障碍预测时间 |
| `lon_decision_horizon` | 50 m | 传给 Lattice 的纵向决策视界 |

高速下若发现障碍处理过晚，可适当增加预测时间和纵向视界，但会提高误预测和计算量。

### 8.2 障碍停车搜索窗口

`UpdateObstacleStopInfo` 最终统一使用：

- 当前车前 `60 m`

虽然前面会按泊车/行车模式计算 `100 m` 或终点附近的 `s_max`，但最后被 `s_min + 60.0` 覆盖。

其他停车相关阈值：

| 条件 | 当前值 |
|---|---:|
| 贴障时固化障碍 ID | 停距 `<=1.0 m` |
| 判断 MQTT 障碍较远 | MQTT 最近障碍 `>45 m` |
| 无障碍停车距离哨兵 | `7777.0 m` |

### 8.3 障碍物碰撞与缓冲

| 参数 | 当前值 | 作用 |
|---|---:|---|
| `FLAGS_lon_collision_buffer` | 0.3 m | 纵向碰撞缓冲 |
| `FLAGS_lat_collision_buffer` | 0.3 m | 横向碰撞缓冲 |
| `FLAGS_lattice_stop_buffer` | 0.1 m | 停点前缓冲 |
| `FLAGS_lon_collision_cost_std` | 0.5 | 纵向碰撞代价变化尺度 |
| `FLAGS_lon_collision_yield_buffer` | 1.0 m | 让行纵向缓冲 |
| `FLAGS_lon_collision_overtake_buffer` | 5.0 m | 超车纵向缓冲 |
| `obstacle_risk_distance` | 2.0 m | 障碍风险距离 |
| `obstacle_collision_cost` | 1000 | 障碍碰撞代价 |

运行时还会重新设置：

- 前进：`obstacle_ignore_distance = front_edge_to_center + 0.1`
- 倒车：`obstacle_ignore_distance = back_edge_to_center + 0.1`
- `obstacle_collision_distance = 1.0 m`

因此 YAML 中的 `obstacle_ignore_distance: 20.0` 和 `obstacle_collision_distance: 0.2` 不是 LaneFollow 主流程的最终运行值。

### 8.4 推荐调参顺序

1. 校准车辆几何。
2. 校准障碍物外接框和坐标。
3. 调整纵向/横向 collision buffer。
4. 调整碰撞代价权重。

不要用代价权重补偿车体几何误差，否则一类场景改善后，其他场景可能出现误停或碰撞风险。

---

## 9. 横向 QP、贴线、会车与绕障

### 9.1 Lattice 横向评价参数

| 参数 | 当前值 |
|---|---:|
| `FLAGS_weight_lat_offset` | 2.0 |
| `FLAGS_weight_lat_comfort` | 2.0 |
| `FLAGS_lat_offset_bound` | 0.5 m |
| `FLAGS_weight_opposite_side_offset` | 10.0 |
| `FLAGS_weight_same_side_offset` | 1.0 |

这些参数影响候选轨迹横向偏移、舒适性和相对道路侧的评价。

### 9.2 横向 QP 参数

| 参数 | 当前值 |
|---|---:|
| `FLAGS_weight_lateral_offset` | 4000 |
| `FLAGS_weight_lateral_derivative` | 4000 |
| `FLAGS_weight_lateral_second_order_derivative` | 60000000 |
| `FLAGS_lateral_third_order_derivative_max` | 1.0 |
| `FLAGS_weight_lateral_obstacle_distance` | 1.0 |
| `FLAGS_default_delta_s_lateral_optimization` | 1.0 m |
| `FLAGS_max_s_lateral_optimization` | 100 m |
| `FLAGS_bound_buffer` | 0.2 m |
| `FLAGS_nudge_buffer` | 1.5 m |
| `kSampleDistance` | 0.25 m |

大致含义：

- `weight_lateral_offset`：贴目标横向位置；
- `weight_lateral_derivative`：抑制横向斜率；
- `weight_lateral_second_order_derivative`：抑制横向曲率变化；
- `weight_lateral_obstacle_distance`：远离障碍物；
- `default_delta_s`：QP 离散间隔；
- `max_s`：横向优化长度；
- `bound_buffer`：边界内缩；
- `nudge_buffer`：微绕障安全余量。

### 9.3 实际场景下的运行时权重

#### 正常行驶

```text
FLAGS_default_reference_line_offset = 0.0
FLAGS_weight_lateral_offset = 4000
FLAGS_weight_lateral_derivative = 4000
FLAGS_weight_lateral_second_order_derivative = 60000000
```

效果：强贴参考线。

#### 会车

**识别（`PathTimeGraph::SetMeetingObstacle`，只置事实标记 `is_meeting_`，不改权重）**

1. 目标来源：只对 V2X 目标（`obstacle_id` 含 `mqtt`）判定，感知障碍不参与会车。
2. 几何条件（SL 坐标，`l` 左正右负，参考线在 `l = 0`）：

| 条件 | 含义 | 当前取值 |
|---|---|---:|
| `start_s <= min(path_end + 50, 参考线终点 + front_edge_to_center + 1)` | 目标在本车前方前瞻窗内 | `path_end` = 车 + 100 m，故此式通常为车 + 150 m；参考线不足时取「参考线终点 + 2.87 m」 |
| `end_s >= path_start - 10` | 目标不整体落在本车后方 | 车后 10 m |
| `start_l <= left_width` | 目标要横向探进本车道侧 | `1.0 x 1.74 = 1.74 m` |
| `end_l >= right_width` | 目标要伸到左侧对向带 | `0.5 x 1.74 + 1.8 = 2.67 m` |
| 纵向长度 <= 50 m | 过滤超长误检 | 50 m |
| 不同时斜穿 `s = 0` 与 `l = 0` | 过滤斜穿原点的框 | — |

`right_width` 中的 `1.8 m` 是经验余量（不是车宽或半车道宽换算）。当前对 `mqtt` 目标不做速度过滤。

**决策（`LaneFollowPlanner::ApplyMeetingDecision`）**

触发条件（仅非泊车模式）：`is_meeting()` 为真，或本周期巡航速度 `default_cruise_speed <= 0.0001`（停走场景）。

参考线右偏：

```text
FLAGS_default_reference_line_offset = -0.5 m
```

当横向偏移位于 `-0.52 m < d < 0.1 m` 时，使用较松权重：

```text
weight_lateral_offset = 1
weight_lateral_derivative = 500
weight_lateral_second_order_derivative = 1000
```

当 `d >= 0.1 m` 时强拉回；当 `d <= -0.52 m` 时恢复较松权重以抑制左右摆动。

会车与绕障互斥：`FLAGS_enable_detour == true` 时不走会车分支（`meeting_flag = false`，偏置归零），
由绕障横向采样接管。

#### 绕障

```text
FLAGS_plan_mode = false
FLAGS_weight_lon_collision = 0.5
FLAGS_weight_lateral_offset = 1
FLAGS_weight_lateral_derivative = 500
FLAGS_weight_lateral_second_order_derivative = 2000
FLAGS_detour_epsilon ≈ 0
```

正常模式下：

```text
FLAGS_detour_epsilon = 0.5 * FLAGS_default_reference_line_width
```

当前实际参考线宽度为 `7.5 m`（矿卡），所以正常模式约为 `3.75 m`。

#### 普通绕障 vs 强行超车（分模式参数）

普通绕障（决策 `type=3` / 自动绕障）与强行超车（决策 `type=8`）共用同一套底层绕障逻辑，
由 `frame->planning_status.detour_source` 区分。规划器在 `PathTimeGraph::init()` 之前写入
`PathTimeGraph::set_detour_mode()`，`CanAvoidObstacle` / `UpdateLateralBoundsByObstacle`
据此取参。**横向边界只有一套基线 + 一个超车附加量**：

| 参数 | 当前值 | 作用 |
|---|---:|---|
| `FLAGS_nudge_buffer` | 1.5 m | 障碍侧收边缓冲基线（普通绕障用，可贴近障碍物绕行） |
| `FLAGS_overtake_extra_clearance` | 0.5 m | 超车在基线上额外增加的横向安全距离 |
| `FLAGS_overtake_left_borrow_width` | 3.75 m | 左侧超车可额外借用的车道宽度（`0` = 不借道） |

即：`超车收边缓冲 = FLAGS_nudge_buffer + FLAGS_overtake_extra_clearance`
（当前 `1.5 + 0.5 = 2.0 m`），该值同时用于：

- `UpdateLateralBoundsByObstacle` 的走廊收边（车身边缘到障碍物的间隙）；
- `CanAvoidObstacle` 的左右可通过性判定（需要 `车宽 + 收边缓冲` 的可用宽度）。

**超车左右不对称（硬约束，代码里不放开）**

| 方向 | 可用横向边界 | 说明 |
|---|---|---|
| 右侧超车 | `+ 0 m` | 不借道，仍以本侧路沿为界 |
| 左侧超车 | `+ FLAGS_overtake_left_borrow_width` | 可借用一条车道 |

判定顺序为**优先右侧**：`UpdateLateralBoundsByObstacle` 在超车模式下先判右侧
（障碍物右侧边缘 → 右路沿 ≥ `车宽 + 收边缓冲`），能过就收到障碍物右侧、不借道；
右侧过不去才用左侧（含借道量）；两侧都不够则关闭走廊并报 `27`。
`LateralRoadLimits()` 统一给出该模式的 (右, 左) 边界，借道量在窄路 `min()` 收敛**之前**叠加，
因此窄路段里借不出去（窄路声明优先）。

要点：

1. 普通绕障不做净空门槛（保持历史"两侧恒可行"），空间不足依然由 QP 走廊无解上报 `24`。
   普通绕障也不借道，左右边界均为一侧路沿。
2. 强行超车不停车通过，要求单侧可用宽度达标；两侧都不足时顶层报
   `27 PLANNER_OVERTAKE_NOT_ENOUGH`，供决策切人工/改策略。
3. 限速分模式：普通绕障强制低巡航（`1.0 m/s`），强行超车保持决策下发的巡航速度
   （即路段限速，不再压到 `1.0 m/s`）。
4. 可用宽度按"自车横向 band 内的挡路障碍"计算，纯路侧障碍不会误杀另一侧；
   窄路段按窄路宽度收敛。

---

## 10. 绕障恢复和防抖

### 10.1 绕障结束确认

`canRecoverDrive` 连续满足超过 `20` 个规划周期后，关闭绕障。

### 10.2 贴线恢复确认

绕障状态下，`get_can_return_lane()` 连续满足超过 `50` 个周期后，恢复强贴线权重。

规划频率会影响实际时间：

| 规划频率 | 20 周期 | 50 周期 |
|---:|---:|---:|
| 10 Hz | 2.0 s | 5.0 s |
| 20 Hz | 1.0 s | 2.5 s |

因此规划频率变化后，绕障恢复行为也会变化。

---

## 11. 泊车模式参数

### 11.1 泊车轨迹判无效条件

以下任一条件满足时会退化到 `plan_mode=102`：

| 条件 | 当前阈值 |
|---|---:|
| 距终点过近 | `goal_dis < 0.15 m` |
| 横向误差过大 | `|actual_init_d[0]| > 2.0 m` |
| 停点距离过近 | `s_stop_to_cur < 0.37 m` |
| 障碍停车所需减速度过大 | `cal_max_a > 1.8 m/s²` |

停车所需减速度为：

\[
a = \frac{v^2}{2d}
\]

当 `stop_dis` 接近零时，需要特别防止该计算值过大。

### 11.2 泊车障碍停车速度曲线

| 参数 | 前进 | 倒车 |
|---|---:|---:|
| 道路速度上限 | `10/3.6 = 2.78 m/s` | `5/3.6 = 1.39 m/s` |
| 终点速度 | 0 | 0 |
| 最大加速度 | 0.4 m/s² | 0.4 m/s² |
| 最小减速度 | 动态计算 | 动态计算 |
| 起始速度下限 | 0.2 m/s | 0.2 m/s |

常见现象对应关系：

- 减速过晚：降低泊车道路速度上限或增加安全停车距离。
- 末端点头：减小减速度绝对值并提前开始减速。
- 低速爬行不动：适当提高起始速度下限，检查控制侧最低速度。
- 停点前仍前冲：检查 `default_init_speed`、目标速度和控制限速。

---

## 12. 轨迹发布 Gate 与 102 兜底

### 12.1 轨迹点数

`best_path` 点数少于 `4` 个时，认为无有效解，发布 `plan_mode=102`。

参数：

```text
kMinValidTrajectoryPoints = 4
```

### 12.2 异常速度

当：

```text
abs(plan_2ctrl_msg.v) > 11.0 m/s
```

轨迹被拒绝，发布 102。

泊车协议会使用假高速：

```text
kParkingProtocolVelocity = 8.33 m/s
```

该值是协议语义值，不应当当作真实泊车巡航速度。

### 12.3 档位同步

当前速度阈值：

```text
kGearSyncMinSpeed = 0.15 m/s
```

- `vehicle_state.v >= 0.15 m/s`：档位意图同步到参考线方向；
- 低于该值：认为是空档意图。

档位不一致时会发布 102。若“有轨迹但始终 102”，应重点检查：

- `gear`
- `gear_trigger`
- `reference_direction`
- `vehicle_state.v`
- `ego_is_running`

### 12.4 泊车安全 Gate

当前参数：

| 参数 | 当前值 |
|---|---:|
| `kParkingLateralErrorLimit` | 2.0 m |
| `kParkingYawErrorHardLimit` | 350° |

由于航向误差通常已经归一化到 `[-180°, 180°]`，`350°` 基本不可能触发。当前泊车安全门实际主要由横向误差 `2.0 m` 主导。

若需要实际航向保护，应结合车辆调试数据设置为合理的角度阈值，例如 20°、30° 或 45°。

### 12.5 行车越界 Gate

当参考线边界判断越界时：

- 行车模式强制 `plan_mode=102`；
- 规划状态通常设为 21。

频繁越界时应检查：

- `FLAGS_default_reference_line_width`；
- `FLAGS_vehicle_width`；
- `FLAGS_bound_buffer`；
- 参考线匹配；
- 当前横向偏移。

### 12.6 短轨迹与 `s_gap`

| 参数 | 当前值 |
|---|---:|
| `kShortPlanSThreshold` | 0.5 m |
| `kGoalFarForSGapBump` | 2.0 m |

逻辑：

- `plan_s > 0.5 m`：清零 `s_gap`；
- `plan_s <= 0.5 m` 且距终点仍大于等于 `2.0 m`：`s_gap++`。

该机制用于处理轨迹太短、车辆走不动，但 `s_gap` 持续累加可能让拼接起点向前跳得过远。

---

## 13. 任务完成与请求绕障阈值

### 13.1 任务完成

无解或档位异常后的任务完成判断大致要求：

- 停点距参考线终点 `<=0.5 m`；
- `LP.get_stop_s() <=1.0 m`；
- `goal_dis <=0.5 m`。

### 13.2 请求绕障

当停点距离参考线终点大于 `0.5 m`，且不处于绕障不足状态时，可能设置：

```text
PLANNER_OBSTACLE_STOP_NEED_DETOUR
```

特定兜底分支还要求：

```text
LP.get_stop_s() <= 1.0 m
```

这些阈值会决定当前段是：

- 已完成；
- 切换下一段；
- 请求绕障；
- 绕障空间不足。

出现“障碍停车被误判任务完成”或“到终点却请求绕障”时，应同时检查停点 `s`、参考线累计 `s` 和 `goal_dis`。

---

## 14. 代码中容易导致调参无效的因素

### 14.1 YAML 路宽被代码覆盖

```text
YAML: FLAGS_default_reference_line_width = 7.5
实际运行：1.74
```

### 14.2 YAML 默认巡航速度不是最终目标速度

```text
YAML default_cruise_speed = 4.16
PrepareCycle 前进默认值 = 5.0
PrepareCycle 倒车默认值 = 3.0
最终正常目标 = planning_target.cruise_speed()
绕障目标 = 1.0
```

### 14.3 横向误差限速可能被决策速度覆盖

前面根据横向误差和曲率计算的限速，随后被：

```text
speed_limit = frame->planning_target.cruise_speed()
```

覆盖。若想让横向误差限速真正生效，需要确认最终速度合成逻辑。

### 14.4 横向 QP 权重被场景逻辑覆盖

YAML 中的 `4000/4000/60000000` 会在正常、会车、绕障分支中重新赋值。修改 YAML 后应查看运行时日志。

### 14.5 障碍搜索窗口最终固定为 60 m

前面计算出的泊车/行车差异化 `s_max` 最终被 `s_min + 60.0` 覆盖。

### 14.6 航向安全阈值基本不会触发

`kParkingYawErrorHardLimit=350°` 大于归一化航向误差范围，实际等价于关闭该项保护。

### 14.7 `vehicle_state.a/kappa` 状态来源需确认

`UpdateVehicleState` 当前明确更新了位置、速度和航向，但需要确认 `vehicle_state.a`、`vehicle_state.kappa` 是否在其他流程中每周期正确刷新。

这两个量会影响：

- 无历史轨迹时运动学外推；
- 曲率相关限速；
- 控制转角；
- 轨迹拼接连续性。

倒车时还会执行曲率符号翻转，因此必须确认不会发生重复翻转。

---

## 15. 推荐实车调参顺序

### 第一阶段：状态和几何标定

1. GPS 坐标和航向方向。
2. 正向/倒向参考线方向。
3. 车辆定位点。
4. 前后左右车体边缘。
5. 轴距。
6. 曲率到转角协议。
7. `vehicle_state.a/kappa` 是否每周期有效。

### 第二阶段：安全边界

1. `FLAGS_vehicle_length/width`
2. `front_edge_to_center`、`back_edge_to_center`、左右边缘参数
3. `FLAGS_lon_collision_buffer`
4. `FLAGS_lat_collision_buffer`
5. `FLAGS_lattice_stop_buffer`
6. `obstacle_collision_distance`
7. 参考线宽度和 `FLAGS_bound_buffer`

目标：先做到不碰撞、不误越界。

### 第三阶段：纵向速度

1. 上游 `planning_target.cruise_speed`。
2. 加速度上下界。
3. jerk 上下界。
4. `FLAGS_weight_target_speed`。
5. `FLAGS_weight_lon_jerk`。
6. `FLAGS_weight_dist_travelled`。
7. `default_init_speed`。
8. 停车速度曲线。

### 第四阶段：正常横向贴线

先关闭绕障和会车，依次调整：

1. 参考线质量。
2. `FLAGS_weight_lateral_offset`。
3. `FLAGS_weight_lateral_derivative`。
4. `FLAGS_weight_lateral_second_order_derivative`。
5. `FLAGS_weight_centripetal_acceleration`。
6. `FLAGS_default_delta_s_lateral_optimization`。

常见现象：

| 现象 | 优先检查 |
|---|---|
| 左右摆动 | 拼接起点、一阶/二阶平滑权重 |
| 贴线慢 | offset 权重或平滑权重 |
| 急弯切弯 | 速度、offset 权重、曲率舒适性 |
| 路径过硬无解 | 二阶权重是否过大 |

### 第五阶段：会车和绕障

重点调整：

- 会车右偏 `-0.5 m`；
- 会车横向分段阈值；
- 会车放松权重；
- `detour_epsilon`；
- `bound_buffer`；
- `nudge_buffer`；
- 障碍距离权重；
- 纵向碰撞权重；
- 绕障速度 `1.0 m/s`；
- 20/50 周期恢复防抖。

---

## 16. 联调建议记录的观测量

建议每周期记录或至少在异常时打印：

- `gps_status`
- `reference_direction`
- `gear`
- `gear_trigger`
- `use_what_planner`
- `Config_.FLAGS_plan_mode`
- `Config_.FLAGS_enable_detour`
- `actual_init_s[0]`
- `actual_init_d[0]`
- `cur_init_s[0]`
- `cur_init_d[0]`
- `latError_dis`
- `yaw_error`
- `goal_dis`
- `stop_dis`
- `planning_target.cruise_speed()`
- `LP.get_stop_s()`
- `LP.get_stop_mode()`
- `best_path.size()`
- `plan_s`
- `s_gap`
- `planner_status`
- `plan_2ctrl_msg.plan_mode`
- `computing_time`

### 16.1 102 兜底的定位顺序

```text
是否进入主规划
  → 是否被 SelectPlannerMode 抑制
  → ST 图是否产生正确停车/会车/绕障结果
  → Lattice 是否有解
  → best_path 点数是否足够
  → 速度 Gate 是否通过
  → 档位 Gate 是否通过
  → 泊车误差/行车越界安全 Gate 是否改成 102
```

---

## 17. 关键参数快速索引

| 调参主题 | 优先参数 |
|---|---|
| 车辆碰撞包络 | `FLAGS_vehicle_length`、`FLAGS_vehicle_width`、四个 edge 参数 |
| 转向响应 | `wheel_base`、`max_steer_angle`、`max_steer_angle_rate`、`steer_ratio` |
| 轨迹拼接 | `planning_cycle_time`、`preserved_points_num`、横纵向偏差阈值、`s_gap` |
| 进入主规划 | `gps_status==42`、参考线非空、`set_reference` |
| 正常巡航 | `planning_target.cruise_speed()`、`default_cruise_speed`、`default_reverse_cruise_speed` |
| 起步/低速 | `default_init_speed`、`FLAGS_min_velocity_sample_gap`、`FLAGS_num_velocity_sample` |
| 加减速 | `FLAGS_longitudinal_acceleration_*`、`FLAGS_longitudinal_jerk_*` |
| 纵向平顺性 | `FLAGS_weight_lon_jerk`、`FLAGS_weight_centripetal_acceleration` |
| 障碍停车 | `obstacle_ignore_distance`、`obstacle_collision_distance`、60 m 搜索窗口 |
| 碰撞安全 | `FLAGS_lon_collision_buffer`、`FLAGS_lat_collision_buffer`、`FLAGS_lattice_stop_buffer` |
| 正常贴线 | 三个 `FLAGS_weight_lateral_*` |
| 会车 | `FLAGS_default_reference_line_offset=-0.5`、`d=-0.52/0.1` 分段阈值 |
| 绕障 | `FLAGS_enable_detour`、`FLAGS_detour_epsilon`、绕障速度 1.0、纵向碰撞权重 |
| 绕障恢复 | 20 周期、50 周期、`kParkDebounceSec=1.0 s` |
| 泊车安全 | `goal_dis=0.15`、`|d|=2.0`、`s_stop_to_cur=0.37`、`cal_max_a=1.8` |
| 轨迹发布 | 最少 4 点、异常速度 11 m/s、档位同步 0.15 m/s |
| 102 兜底 | `kShortPlanSThreshold=0.5`、`kGoalFarForSGapBump=2.0` |

---

## 18. 相关源码位置

| 文件 | 内容 |
|---|---|
| `planner/planner_base.h` | 公共接口、状态变量、拼接数据 |
| `planner/planner_base.cpp` | 车态、参考线、场景和轨迹拼接实现 |
| `planner/lane_follow_planner.h` | LaneFollow 阶段和发布接口 |
| `planner/lane_follow_planner.cpp` | 主规划、绕障、会车、Lattice、Gate |
| `planner/lane_follow_constants.h` | 102、速度、轨迹点数、防抖等常量 |
| `planner/config/configs_truck.yaml` / `configs_robust.yaml` | 车型 profile 配置初值（由 planning.ini 的 `[vehicle] type` 选择） |
| `planner/planner_src/common/Config.cpp` | YAML 参数加载 |
| `planning_component/planning_core.cpp` | planner 调用和周期编排 |

---

## 19. 总结

实车调参不应从代价权重开始，而应遵循：

```text
状态/坐标正确
  → 车辆几何正确
  → 障碍边界安全
  → 轨迹拼接稳定
  → 纵向速度平顺
  → 正常横向贴线
  → 会车/绕障策略
  → 发布 Gate 和 102 兜底
```

当前最值得整理为可配置项的硬编码参数包括：

- 拼接周期、保留点数和偏差阈值；
- 前进/倒车默认速度；
- 横向误差限速阈值；
- 会车偏移及横向分段阈值；
- 正常/绕障横向权重；
- 贴障抑制距离；
- 绕障恢复周期数；
- 障碍搜索窗口；
- 泊车无效阈值；
- 档位同步速度；
- 短轨迹阈值；
- 航向安全阈值。

这些参数目前分散在 `planner_base.cpp`、`lane_follow_planner.cpp`、`lane_follow_constants.h` 和 `configs_truck.yaml` / `configs_robust.yaml` 中，实际联调时需要同时检查 YAML 初值和代码运行时覆盖逻辑。

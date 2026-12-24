# config/ 目录说明

本目录存放 **路径配置（已废弃）** 与现场 **轨迹样例点文件**。

## 自动加载与显示（现行逻辑）

`MapUpdater` 不再读取 `path_config.txt`，启动时自动扫描工作空间下
`traj_files/` 一级目录的全部 `*.txt`：

- 文件名（去 `.txt`）以 `Left` / `Right` 结尾，或文件名含 `Area` / `区域`
  → 按边界显示；`Left`、`Right`、`Area` 各自独立成类，只与同类衔接，
  不会出现左右边界跨车道连成折线；
- 左右边界（Left/Right）颜色 RGB(182,173,165)；区域（Area/区域）保持红色；
- 左右边界的文件名标号默认隐藏：`~show_boundary_labels` 默认 `false`，
  需要时启动加 `_show_boundary_labels:=true`；边界线本身默认显示
  （`~show_boundary_markers` 默认 `true`）；
- 其余 → 按 **路线** 显示，颜色 RGB(170,219,30)；
- 文件 A 的末点与文件 B 的首点距离 < 1 m，且 A 末段航向与 B 首段航向夹角
  < 10° → A、B 自动衔接为同一条线路；
- 没有衔接关系的文件各自独立成线，不会硬连成折线；
- 路线文件 `X.txt` 缺少同名的 `X_Left.txt` / `X_Right.txt` 时，按路线点的切向
  航向向左/右法向各偏移 **半个车道宽度**，在**内存中**生成缺失一侧的边界并
  按左右边界颜色显示（只读，不写回 traj_files）；
- 车道宽度读取规划配置（只读）：`src/planning/config/planning.ini` 的
  `[vehicle] type` -> `src/planning/planner/config/configs_<type>.yaml` 的
  `FLAGS_default_reference_line_width`；读不到时回退
  `configs_truck_118ev_schaeffler.yaml`，再不行用参数 `~default_lane_width`；
- 路线和区域 txt 文件在折线上方显示文件名标号，颜色 RGB(170,219,30)，文字高度
  由参数 `~label_text_height` 控制（默认 3.0 m）；可用 `_show_file_labels:=false`
  关闭；Left/Right 标号由 `~show_boundary_labels` 单独控制（默认关闭）；
- 结果以 `visualization_msgs::MarkerArray` 发布到 `/paths_markers`
  （GUI 已有的 MarkerArray 显示项，latched）；
- 运行中每秒检查 traj 目录和规划配置文件的修改时间：新增/修改 txt 会重新
  扫描显示；修改 `planning.ini` 或 `configs_*.yaml` 会重新读取车道宽度并重建
  自动边界，全部自动生效、无需重启节点。

## 文件一览

| 文件 | 说明 |
|------|------|
| `path_config.txt` | **已废弃**，map 节点不再读取，仅保留作历史参考 |
| `*_line_*.txt` | 现场样例折线点（命名习惯：序号_line_节点关系[_buffer_…]） |

## traj 点文件格式

每行一个路点，逗号分隔，**至少两列**：

```text
x, y, [heading 或其它列...]
```

- `x` / `y`：平面坐标（与 GPS 投影 / map 坐标系一致）
- 后续列可选；MapUpdater **只读前两列**
- 不要在点文件内写 `#` 注释行（解析器不跳过注释；空行/非法行会被忽略当字段不足 2 列时）

采点模块 `WaypointLogger` 写出的格式为：

```text
x, y, heading_rad, 0, 0
```

同样可被 MapUpdater 正确加载。

## 路径引用（历史）

`path_config.txt` 里的路径相对于 **工作空间根目录**（执行 `rosrun map map` 时的 cwd），
但该文件已不再被读取。现行扫描目录默认是工作空间根目录下的 `traj_files`，
可通过节点私有参数 `~traj_dir` 覆盖，例如：

```text
rosrun map map _traj_dir:=/home/zoomlion/work/Mining_truck_ws/traj_files
```

## 命名习惯（样例）

- `1_line_1_19_9.txt`：主线轨迹
- `*_buffer_toline1/2.txt`：相对主线的缓冲/辅线

具体业务含义以现场标定为准。

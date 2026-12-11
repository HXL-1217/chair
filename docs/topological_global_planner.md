# 模式感知分层全局规划

## 研究问题

本工程原先把全局规划交给 Nav2 `SmacPlannerLattice`，由 MPPI 跟踪路径。当前插件在同一个 State Lattice A* 中扩展两类转移。普通运动基元覆盖整张地图，人工标定的拓扑边作为可选宏边加入同一个搜索队列。搜索允许连续经过多个区域和多条宏边，最终路径只由一次统一的状态搜索产生。

这里的 profile 是 `/drive_profile` 中的 `mode`，速度档来自同一消息的 `speed_level`。当前工程只定义了二者取值为 0、1、2，没有定义各驾驶模式对应的转弯能力、倒车许可或窄道通过能力。因此默认规划参数保持中性，实测标定前不把 `profile_0`、`profile_1`、`profile_2` 赋予具体驾驶含义。profile 参数按编号分别配置，等 MPC 模式和轮椅实测结果确定后再映射。

## 相关工作与创新边界

拓扑图与度量路径的分层规划已有明确先例。NavTopo 使用高层 Dijkstra 拓扑路线和低层局部度量规划，并在仿真中与度量地图方案比较。因此，“把房间抽象成图”或“分层规划”本身不应单独作为论文创新点。[1]

Nav2 Route Server 已支持路线图、距离/时间评分、边静态惩罚、语义评分、动态边代价和代价地图评分。这说明“给窄道加固定惩罚”也已有工程实现。Route Server 作为独立路线服务器，可以补充 Planner Server 的自由空间规划。[2] 当前工程的 `NavigateToPose` 使用 Planner Server 的规划插件接口，所以本实现注册为 `nav2_core::GlobalPlanner` 插件，并在其中复用 Smac State Lattice 的运动基元定义。

Kuipers 的 Spatial Semantic Hierarchy 和 Choset、Burdick 的 Generalized Voronoi Graph 是空间层级表示与拓扑/骨架路线的早期基础文献。它们支持拓扑路线表示的背景论证，但不能证明本文的模式感知代价具有新颖性。[3, 4]

基于现有工作，较可检验的候选贡献是：将轮椅底盘及不同 MPC 行为 profile 的通过能力参数化，并把它用于拓扑边的硬约束与代价函数，使相同起终点可因 profile 不同而选择不同路线。最终新颖性仍需按“wheelchair / assistive mobility + mode-conditioned route planning + corridor clearance / risk + MPC”范围系统检索，并与 Nav2 Route Server 的通用评分能力逐项比较。

## 代价模型

对驾驶模式 `q`，普通基元、宏边和连接段使用同一套轨迹评分。几何净空 `c_geom` 由带 padding 的 footprint 和障碍距离场估计。

```text
m_safe(q) = e_track(q) + κ × σ_loc
c_eff = c_geom − m_safe(q)
φ(c_eff) = clamp((c_pref − c_eff) / c_pref, 0, 1)²
```

碰撞、未知区域、越界和 `c_eff <= 0` 的采样位姿会被拒绝。规划器用固定参数 `σ_loc = 0.005 m` 和 `κ = 2.0`，平移定位不确定度为 `0.010 m`。当前参数是实验设定，跟踪误差包络须用各模式的控制器实测数据标定。

可控性风险在 `c_eff <= 0` 时取 1，在 `c_eff >= c_pref` 时取 0，中间采用归一化指数衰减。拓扑语义风险由边的 `risk` 按 `width` 投影到风险带，重叠取最大值。Noisy-OR 将两者合并为同一风险指标。

```text
ρ_ctrl = (exp(−3 c_eff / c_pref) − exp(−3)) / (1 − exp(−3))
ρ_fused = 1 − (1 − ρ_ctrl)(1 − ρ_sem)
ΔC = Δs × [1 + w_c mean(φ) + w_r mean(ρ_fused) + I_reverse × w_rev]
     + w_θ × |Δθ|
```

两端罚项取均值。距离以米计，转角使用最短角差并以弧度计。日志的风险积分是 `∫ρ_fused ds`，其单位为米。Noisy-OR 在此定义实验评分，风险分值尚需用实测失败数据标定。区域标签用于空间归属和拓扑校验。状态格用 `0.05 m` 基元，基准实验的碰撞、净空和风险在 `0.02 m` costmap 上评估。

| 模式 | 实验行为 | `preferred_clearance` m | `clearance_weight` | `risk_weight` | `tracking_error_margin` m | `heading_change_weight` m/rad | `reverse_cost_penalty` | `allow_reverse` |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 0 安全舒适 | 较大的误差包络，优先宽道 | 0.35 | 3.0 | 4.0 | 0.06 | 0.25 | 0.50 | 0 |
| 1 均衡通行 | 平衡距离、净空与风险 | 0.25 | 1.0 | 1.5 | 0.03 | 0.15 | 0.50 | 0 |
| 2 窄道精控 | 较小的误差包络，允许倒车 | 0.15 | 0.5 | 0.5 | 0.01 | 0.08 | 0.30 | 1 |

## P1-A 搜索增强

拓扑边保留 YAML 中的连续 `[x, y, yaw]` 中心线，并按约 `costmap_resolution * 0.5` 重新采样。注册时预检核心段，缓存积分代价与两端的位姿评估。扩展宏边时只检查短入口和短出口段，再加上缓存的核心段代价。距入口不超过 `1.5 × lattice_resolution` 时，短接入沿入口航向对齐。出口优先连接前向且通过碰撞检查的格点，减少吸附到格心时出现的折返。

每条宏边不再只绑定一个源格子。规划器在入口点周围扫描状态格中心，保留满足 `distance <= portal_capture_radius` 且 `dot(cell - entry, entry_direction) <= lattice_resolution` 的入口格子。第二个条件形成入口前侧的捕获漏斗，避免从通道内部反向吸附到宏边。宏边动作在搜索和路径重建中使用同一个轨迹构建器，构建器负责入口接近、朝向兼容、连续中心线、出口连接和实际出口航向。

当状态距离实际目标不超过 `goal_capture_radius` 时，规划器尝试加入目标捕获动作。目标捕获和从目标格心接到实际目标的连接段都进入搜索，终点统一为实际目标位姿。重建时复用宏边和目标捕获的轨迹构建器，整条输出轨迹再经 `scoreTrajectory(..., true)` 校验和积分。

在可以自由旋转的开放单元格中，`prune_open_space_turns` 默认启用。每个源航向只保留非零位移且终止航向仍落在源航向的运动基元。如果某个航向没有满足条件的直行基元，则保留该航向的全部非零位移基元。受限区域继续扩展完整运动基元集合，以保留窄道内的机动能力。Nav2 基元的 `end_angle_index` 是离散索引，旋转连通性、目标状态和基元过滤均直接使用该索引。

开阔区折叠状态朝向，搜索只计实际轨迹转角。重建时按上一动作的实际结束航向与下一动作的实际起始航向做短弧插值，最终重评分会计入这些实际转角。折叠导致搜索阶段只能估计这些接续的转角代价，因此报告重建路径的完整代价。

## P1-A2 代价感知启发式

规划器用原点到膨胀后 footprint 各边的最小距离 `r_inscribed`，结合障碍距离变换 `d_center`，计算与航向无关的格点净空上界。`step_boundary` 是 footprint 边界采样步长，`r_cell` 是碰撞和净空评估使用的栅格余量，`r_map` 是 costmap 分辨率。

```text
margin = max(0, step_boundary/2 + sqrt(2)*r_map/2 - r_cell)
c_upper = max(0, d_center - r_inscribed + margin)
c_eff_upper = c_upper − m_safe(q)
μ_min = 1 + w_c*φ(max(0,c_eff_upper)) + w_r*NoisyOR(ρ_ctrl(c_eff_upper), ρ_sem)
```

净空惩罚随净空增大而减小。用 `c_upper` 计算惩罚，给出同一格点任意可行朝向的代价密度下界。反向 8 邻域 Dijkstra 排除 `c_eff_upper <= 0` 的格点，使用 `格点步长 × 两端 μ_min 的均值` 计算测地线场 `D`。`admissible_heuristic=true` 时使用 `max(欧氏距离, D*cos(π/8) - sqrt(2)*r_map*(1+w_c+w_r))`。设为 `false` 时使用未修正的 `D` 与欧氏距离的较大值。测地线距离不可用时回退到欧氏距离。

`heuristic_weight` 必须有限且至少为 `1.0`。搜索队列用 `g + heuristic_weight*h` 排序。权重大于 1 时启用闭集，同一状态最多扩展一次。权重为 1 时允许改良后重开。格点密度下界与整张连续运动图的启发式可采纳性是不同的条件。生产搜索的风险跳变、任意角度运动基元、连续宏边和开阔区航向折叠尚缺少全图证明，因此 `admissible_heuristic=true` 配合 `heuristic_weight=1.0` 用作代价对照，实验偏差按实际返回路径计算。

## 工程接口

- 插件位于 `src/chair_topological_planner`，类型为 `chair_topological_planner/ModeAwareTopologicalPlanner`。
- 两套 Nav2 配置都将 `GridBased` 切换为该插件，并将 State Lattice 基元参数放入其 `Smac` 子命名空间。`graph_file` 为空时，插件仍使用同一套统一 State Lattice A*，只是没有宏边和风险带。
- 启用人工图时，`graph_file` 指向 YAML 图文件。坐标以 `map` 全局坐标系的米为单位。`regions` 保存区域多边形，`nodes` 保存端点的 `region`、`x`、`y`，`edges` 用 `from`、`to` 引用两个端点，并记录 `width`、`risk` 和 `reverse_required`。
- 省略 `path` 的边由端点直接连成直线。规划器从行驶方向推算入口和出口的朝向，宏边轨迹与普通运动基元都经过 footprint 检查和统一代价积分。反向通行由交换 `from` 和 `to` 的第二条边表示。旧图的显式 `[x, y, yaw]` 路径也可加载。
- 代价模型表中七个 profile 参数均为长度为 3 的数组。两个定位参数分别为 `localization_uncertainty` 和 `localization_sigma_multiplier`。默认 `default_mode=1`，收到有效 `/drive_profile` 的首个整数后使用该模式。普通基元和终端捕获的倒车还要求 `Smac.allow_reverse_expansion=true`。倒车宏边由 `reverse_required` 和模式许可控制。`Smac.max_iterations` 和 `Smac.max_planning_time` 限制统一搜索的扩展量和时间。
- `portal_capture_radius` 默认是 `0.35 m`，控制宏边入口捕获漏斗半径。`goal_capture_radius` 默认是 `0.60 m`，控制终端捕获范围。`prune_open_space_turns` 默认是 `true`，控制开放区域的转向基元剪枝。
- `admissible_heuristic` 控制测地线距离修正，`heuristic_weight` 控制启发值的队列权重。当前默认 `false` 和 `1.25`。两项在插件配置阶段读取，修改 YAML 后重新启动 Planner Server。
- 起点和终点按区域多边形确定归属。每条有向拓扑边从其入口状态扩展到出口状态，普通运动基元和拓扑宏边在同一次 A* 中竞争。没有拓扑边的可通行区域仍能直接通过普通基元连接。搜索过程可以穿过多个区域并连续使用多条宏边。
- profile 改变后，后续一次全局规划请求读取新值。它不主动取消当前路径，也不单独触发重规划。
- `config/demo_routes.yaml` 是合成算法测试图，只用于证明代价模型能按 profile 改变路线选择，不得作为真实轮椅地图或实车效果证据。

## 在 RViz 中标定

在仓库根目录启动标定用的地图服务器和 RViz。启动文件会激活地图服务器，RViz 使用 `map` 坐标系并以 `Transient Local` 订阅 `/map`。两个终端的 `ROS_DOMAIN_ID` 和 `ROS_LOCALHOST_ONLY` 要一致。以下命令统一使用域 `147`，并仅在本机通信。

```bash
source /opt/ros/humble/setup.bash
ROS_DOMAIN_ID=147 ROS_LOCALHOST_ONLY=1 ros2 launch src/jt_chair/launch/topology_annotation.launch.py
```

另开终端，在仓库根目录录制第一个区域。在这个终端执行一次 `export`，后续录制区域或通道时都会沿用这组设置。看到脚本提示已发现 `/clicked_point` 发布端后，用 RViz 的 **Publish Point** 沿区域边界依次点选顶点。RViz 会实时连线并用黄色标出起点。至少点选三个不同的顶点后，点回黄色起点即可闭合轮廓。脚本保存到图文件后自动退出。

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=147 ROS_LOCALHOST_ONLY=1
python3 get_points.py --graph two_routes_1_graph.yaml --region west
```

录制另一区域时，用同一个图文件，并将 `--region` 改为新的区域名。顶点数量由你的点选决定。如果已记下坐标，也可以手工写入 `regions[].polygon`。

通道两侧的区域都录好后，在同一个取点终端运行下面的命令。分别点击入口和出口在所属区域内的位置。第二次点击后，RViz 显示两点之间的直线，脚本将端点及边追加到 `two_routes_1_graph.yaml`。

```bash
python3 get_points.py --graph two_routes_1_graph.yaml --width 0.84 --bidirectional
```

标定宽道时，重启脚本并将 `--width` 改为 `1.40`。`--width` 应填写这次录制的通道净宽。使用 `--segments` 可以只预览连线和打印坐标。标定完成后在 Nav2 参数文件中将 `GridBased.graph_file` 指向该图的绝对路径，重新启动规划服务器。

如果脚本提示未发现发布端，按提示核对取点终端与 RViz 的 ROS 设置。在取点脚本运行时，也可另开终端检查 `/clicked_point`。输出应同时显示 `rviz` 发布者和 `point_picker` 订阅者。

```bash
source /opt/ros/humble/setup.bash
ROS_DOMAIN_ID=147 ROS_LOCALHOST_ONLY=1 ros2 topic info -v /clicked_point --no-daemon --spin-time 2
```

## 在 RViz 中预览全局规划

在仓库根目录构建并启动静态地图规划预览。预览使用独立的 ROS 域 `148`，可以与域 `147` 的标定窗口同时打开。启动文件沿用轮椅的 footprint 和规划参数，并为 `0.02 m` 地图加载 `0.05 m` 状态格分辨率的差速运动基元。运动基元来自 Nav2 的 `5cm_resolution/0.5m_turning_radius/diff` 配置，使用 16 个航向。

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select chair_topological_planner jt_chair
source install/local_setup.bash
ROS_DOMAIN_ID=148 ROS_LOCALHOST_ONLY=1 ros2 launch jt_chair topology_planning.launch.py \
  graph:="$PWD/two_routes_1_graph.yaml"
```

1. 等待终端显示 `Managed nodes are active`。RViz 用蓝线显示区域轮廓，用橙线显示已标定的通道。
2. 选择 **2D Pose Estimate**，在一个区域内按下鼠标，再朝起点朝向拖动并松开。
3. 选择 **2D Goal Pose**，在另一个区域内按同样方式设置终点和朝向。绿色线条显示全局路径，终端打印路径长度和位姿数。换终点时可直接再用 **2D Goal Pose**。

在 `two_routes_1` 上可以从左侧 `r1` 的约 `(1.0, 1.96)` 拖向右方，再在右侧 `r2` 的约 `(7.0, 1.96)` 拖向右方。普通运动基元会搜索地图中的宽通道，拓扑宏边会提供标注的窄通道，二者按照统一代价竞争。交换两点可测试反向规划。预览调用 `ComputePathToPose`。修改图文件后重新启动预览即可加载新图。更换地图时用 `map:=` 和 `graph:=` 指定文件，使用 `resolution:=` 设置全局 costmap 分辨率，使用 `lattice:=` 指定基元文件。

终端会打印模式、成本、长度、最小几何与有效净空、融合风险积分、累计转角、宏边数量、扩展状态数和耗时。改变 `clearance_weight` 或 `risk_weight` 后重复相同起终点，可以观察距离、净空与风险之间的取舍。

## 已完成的验证

`test_route_graph` 加载合成图并验证三种规划配置：低窄道惩罚时选择短窄边，提高窄道惩罚后选择较宽边，最小净宽约束排除窄边。另一测试验证所有边都不满足硬约束时返回无路线。该测试验证图搜索与代价选择，不运行 Nav2 lifecycle、costmap、Smac 插件集成或 MPC 跟踪。

后续论文对比应至少包含距离最短基线、固定窄道惩罚基线和模式感知代价方案。场景应系统改变窄道宽度、绕行距离、障碍占用与起终点，报告路线可行率、规划时间、路程、最小净空、风险累计值和实际通过成功率。每个条件需重复试验，并在仿真和真实轮椅上分别报告。真实地图、mode 定义、MPC 约束和净空测量未提供前，暂不能完成真实场景或实车性能验证。

## 文献

1. Kirill Muravyev and Konstantin S. Yakovlev. “NavTopo: Leveraging Topological Maps for Autonomous Navigation of a Mobile Robot.” *Interactive Collaborative Robotics (ICR 2024)*, pp. 144–157. [DOI](https://doi.org/10.1007/978-3-031-71360-6_11), [arXiv preprint](https://arxiv.org/abs/2410.11492).
2. Open Navigation LLC. “Route Server.” [Nav2 documentation](https://docs.nav2.org/configuration/packages/configuring-route-server.html), [Humble source README](https://github.com/ros-navigation/navigation2/blob/humble/nav2_route/README.md). The Humble README describes custom edge scoring with distance/time objectives and static or dynamic penalties, including state- and sensor-dependent invalidation.
3. Benjamin Kuipers. “The Spatial Semantic Hierarchy.” *Artificial Intelligence*, 119(1–2), 191–233, 2000. [DOI](https://doi.org/10.1016/S0004-3702(00)00017-5).
4. H. Choset and J. Burdick. “Sensor based planning. I. The generalized Voronoi graph.” *Proceedings of 1995 IEEE International Conference on Robotics and Automation*, vol. 2, pp. 1649–1655. [DOI](https://doi.org/10.1109/ROBOT.1995.525511).

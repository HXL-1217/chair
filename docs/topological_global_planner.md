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

对 profile `q`，实现使用统一的路径积分代价

```text
C(P) = Σ (Δs / 1 m) × [1 + w_c φ(c) + w_r ρ]
```

其中 `c` 是轮椅 footprint 到障碍物的净空，`φ(c) = clamp((c_pref - c) / c_pref, 0, 1)^2`，`ρ` 是风险带上的 `[0, 1]` 风险值。普通运动基元和拓扑宏边都把采样轨迹送入同一个积分函数。碰撞、未知区域和越界状态直接拒绝。区域多边形只用于区域归属和拓扑标注校验，不增加独立成本。

拓扑边的 `width` 用于生成标注线周围的风险带，边的 `risk` 投影到风险带中。多个风险带重叠时取最大值。这样，未标注但可通行的宽通道仍由普通运动基元参与搜索，标注通道也会因净空和风险在同一目标函数中受到评价。当前配置为 `preferred_clearance = 0.30 m`，`clearance_weight = 1.0`，`risk_weight = 1.0`，三个 profile 暂用相同值。

当前状态格使用运动基元的 `0.05 m` 网格，碰撞、净空和风险仍在地图服务器提供的 `0.02 m` costmap 上评估。这样避免把地图分辨率误当作 State Lattice 基元分辨率，同时保留原始地图的几何检查。

权重和风险值必须通过实验标定，不能把当前 demo 数值当成轮椅参数。风险值目前是人工输入的图元数据，还不是由定位不确定度或在线障碍观测估计的概率风险。

## 工程接口

- 插件位于 `src/chair_topological_planner`，类型为 `chair_topological_planner/ModeAwareTopologicalPlanner`。
- 两套 Nav2 配置都将 `GridBased` 切换为该插件，并将 State Lattice 基元参数放入其 `Smac` 子命名空间。`graph_file` 为空时，插件仍使用同一套统一 State Lattice A*，只是没有宏边和风险带。
- 启用人工图时，`graph_file` 指向 YAML 图文件。坐标以 `map` 全局坐标系的米为单位。`regions` 保存区域多边形，`nodes` 保存端点的 `region`、`x`、`y`，`edges` 用 `from`、`to` 引用两个端点，并记录 `width`、`risk` 和 `reverse_required`。
- 省略 `path` 的边由端点直接连成直线。规划器从行驶方向推算入口和出口的朝向，宏边轨迹与普通运动基元都经过 footprint 检查和统一代价积分。反向通行由交换 `from` 和 `to` 的第二条边表示。旧图的显式 `[x, y, yaw]` 路径也可加载。
- `preferred_clearance`、`clearance_weight`、`risk_weight` 和 `allow_reverse` 是长度为 3 的参数数组，对应 mode 0、1、2。`Smac.max_iterations` 和 `Smac.max_planning_time` 限制统一搜索的扩展量和时间。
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

在 `two_routes_1` 上可以从左侧 `r1` 的约 `(1.0, 1.96)` 拖向右方，再在右侧 `r2` 的约 `(7.0, 1.96)` 拖向右方。普通运动基元会搜索地图中的宽通道，拓扑宏边会提供标注的窄通道，二者按照统一代价竞争。交换两点可测试反向规划。预览调用 `ComputePathToPose`。修改图文件后重新启动预览即可加载新图。换用其他分辨率的地图时，用 `map:=` 和 `lattice:=` 指定配套文件。

终端会打印最终统一路径的成本、长度、最小净空、风险积分、使用的宏边数量、扩展状态数和耗时。改变 `clearance_weight` 或 `risk_weight` 后重复相同起终点，可以观察距离、净空与风险之间的取舍。

## 已完成的验证

`test_route_graph` 加载合成图并验证三种规划配置：低窄道惩罚时选择短窄边，提高窄道惩罚后选择较宽边，最小净宽约束排除窄边。另一测试验证所有边都不满足硬约束时返回无路线。该测试验证图搜索与代价选择，不运行 Nav2 lifecycle、costmap、Smac 插件集成或 MPC 跟踪。

后续论文对比应至少包含距离最短基线、固定窄道惩罚基线和模式感知代价方案。场景应系统改变窄道宽度、绕行距离、障碍占用与起终点，报告路线可行率、规划时间、路程、最小净空、风险累计值和实际通过成功率。每个条件需重复试验，并在仿真和真实轮椅上分别报告。真实地图、mode 定义、MPC 约束和净空测量未提供前，暂不能完成真实场景或实车性能验证。

## 文献

1. Kirill Muravyev and Konstantin S. Yakovlev. “NavTopo: Leveraging Topological Maps for Autonomous Navigation of a Mobile Robot.” *Interactive Collaborative Robotics (ICR 2024)*, pp. 144–157. [DOI](https://doi.org/10.1007/978-3-031-71360-6_11), [arXiv preprint](https://arxiv.org/abs/2410.11492).
2. Open Navigation LLC. “Route Server.” [Nav2 documentation](https://docs.nav2.org/configuration/packages/configuring-route-server.html), [Humble source README](https://github.com/ros-navigation/navigation2/blob/humble/nav2_route/README.md). The Humble README describes custom edge scoring with distance/time objectives and static or dynamic penalties, including state- and sensor-dependent invalidation.
3. Benjamin Kuipers. “The Spatial Semantic Hierarchy.” *Artificial Intelligence*, 119(1–2), 191–233, 2000. [DOI](https://doi.org/10.1016/S0004-3702(00)00017-5).
4. H. Choset and J. Burdick. “Sensor based planning. I. The generalized Voronoi graph.” *Proceedings of 1995 IEEE International Conference on Robotics and Automation*, vol. 2, pp. 1649–1655. [DOI](https://doi.org/10.1109/ROBOT.1995.525511).

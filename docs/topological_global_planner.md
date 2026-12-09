# 模式感知分层全局规划

## 研究问题

本工程原先把全局规划交给 Nav2 `SmacPlannerLattice`，由 MPPI 跟踪路径。当前改动把人工标定的空间区域、门口/通道节点和有向拓扑路段作为全局图。规划器先在图上搜索一条 profile 可行、综合代价较低的路线，再用 State Lattice 规划起点到拓扑入口、以及拓扑出口到终点的局部连接段。标注的拓扑路段按机器人 footprint 在全局代价地图上做离散碰撞检查。

这里的 profile 是 `/drive_profile` 中的 `mode`，速度档来自同一消息的 `speed_level`。当前工程只定义了二者取值为 0、1、2，没有定义各驾驶模式对应的转弯能力、倒车许可或窄道通过能力。因此默认规划参数保持中性，实测标定前不把 `profile_0`、`profile_1`、`profile_2` 赋予具体驾驶含义。profile 参数按编号分别配置，等 MPC 模式和轮椅实测结果确定后再映射。

## 相关工作与创新边界

拓扑图与度量路径的分层规划已有明确先例。NavTopo 使用高层 Dijkstra 拓扑路线和低层局部度量规划，并在仿真中与度量地图方案比较。因此，“把房间抽象成图”或“分层规划”本身不应单独作为论文创新点。[1]

Nav2 Route Server 已支持路线图、距离/时间评分、边静态惩罚、语义评分、动态边代价和代价地图评分。这说明“给窄道加固定惩罚”也已有工程实现。Route Server 作为独立路线服务器，可以补充 Planner Server 的自由空间规划。[2] 当前工程的 `NavigateToPose` 使用 Planner Server 的规划插件接口，所以本实现注册为 `nav2_core::GlobalPlanner` 插件，并在其中保留 Smac Lattice 连接段，使拓扑路线选择接入现有规划请求。

Kuipers 的 Spatial Semantic Hierarchy 和 Choset、Burdick 的 Generalized Voronoi Graph 是空间层级表示与拓扑/骨架路线的早期基础文献。它们支持拓扑路线表示的背景论证，但不能证明本文的模式感知代价具有新颖性。[3, 4]

基于现有工作，较可检验的候选贡献是：将轮椅底盘及不同 MPC 行为 profile 的通过能力参数化，并把它用于拓扑边的硬约束与代价函数，使相同起终点可因 profile 不同而选择不同路线。最终新颖性仍需按“wheelchair / assistive mobility + mode-conditioned route planning + corridor clearance / risk + MPC”范围系统检索，并与 Nav2 Route Server 的通用评分能力逐项比较。

## 代价模型

对 profile `q`、速度档 `s` 和边 `e`，当前实现使用

```text
C(e | q, s) = L(e) / v(s)
              + lambda_w(q) * max(0, w_pref(q) - w(e))^2
              + lambda_r(q) * risk(e)
              + lambda_turn(q) * turn(e)
              + penalty_reverse(q) * I(reverse_required(e))
```

其中 `L` 是人工标注边路径长度，`v` 是配置的速度档标称速度，`w` 是边的最小净宽，`risk` 是人工标注的 0 到 1 归一化风险值，`turn` 是该边路径的累计航向变化量。边在净宽小于 `minimum_width[q]`、累计转角超过 `maximum_turn[q]`、该边要求倒车但 profile 禁止倒车，或 footprint 碰撞检查失败时不可通行。可行边再按上述代价使用 Dijkstra 搜索。

权重和风险值必须通过实验标定，不能把当前 demo 数值当成轮椅参数。风险值目前是人工输入的图元数据，还不是由定位不确定度或在线障碍观测估计的概率风险。

## 工程接口

- 插件位于 `src/chair_topological_planner`，类型为 `chair_topological_planner/ModeAwareTopologicalPlanner`。
- 两套 Nav2 配置都将 `GridBased` 切换为该插件，并将原 Lattice 参数放入其 `Smac` 子命名空间。`graph_file` 为空时，插件直接调用 Smac Lattice，保持现有自由空间规划流程。
- 启用人工图时，`graph_file` 指向 YAML 图文件。坐标以 `map` 全局坐标系的米为单位。区域用多边形表示，节点标记所属区域，边是有向的，并包含 `[x, y, yaw]` 路径点、净宽、风险和倒车要求。反向通行需要显式标另一条边。
- `minimum_width`、`preferred_width`、各代价权重和 `maximum_turn` 都是长度为 3 的参数数组，对应 mode 0、1、2。`speed_level_mps` 同样是长度为 3 的数组，对应速度档 0、1、2。`allow_reverse` 是 0/1 数组。
- profile 改变后，后续一次全局规划请求读取新值。它不主动取消当前路径，也不单独触发重规划。
- `config/demo_routes.yaml` 是合成算法测试图，只用于证明代价模型能按 profile 改变路线选择，不得作为真实轮椅地图或实车效果证据。

## 已完成的验证

`test_route_graph` 加载合成图并验证三种规划配置：低窄道惩罚时选择短窄边，提高窄道惩罚后选择较宽边，最小净宽约束排除窄边。另一测试验证所有边都不满足硬约束时返回无路线。该测试验证图搜索与代价选择，不运行 Nav2 lifecycle、costmap、Smac 插件集成或 MPC 跟踪。

后续论文对比应至少包含距离最短基线、固定窄道惩罚基线和模式感知代价方案。场景应系统改变窄道宽度、绕行距离、障碍占用与起终点，报告路线可行率、规划时间、路程、最小净空、风险累计值和实际通过成功率。每个条件需重复试验，并在仿真和真实轮椅上分别报告。真实地图、mode 定义、MPC 约束和净空测量未提供前，暂不能完成真实场景或实车性能验证。

## 文献

1. Kirill Muravyev and Konstantin S. Yakovlev. “NavTopo: Leveraging Topological Maps for Autonomous Navigation of a Mobile Robot.” *Interactive Collaborative Robotics (ICR 2024)*, pp. 144–157. [DOI](https://doi.org/10.1007/978-3-031-71360-6_11), [arXiv preprint](https://arxiv.org/abs/2410.11492).
2. Open Navigation LLC. “Route Server.” [Nav2 documentation](https://docs.nav2.org/configuration/packages/configuring-route-server.html), [Humble source README](https://github.com/ros-navigation/navigation2/blob/humble/nav2_route/README.md). The Humble README describes custom edge scoring with distance/time objectives and static or dynamic penalties, including state- and sensor-dependent invalidation.
3. Benjamin Kuipers. “The Spatial Semantic Hierarchy.” *Artificial Intelligence*, 119(1–2), 191–233, 2000. [DOI](https://doi.org/10.1016/S0004-3702(00)00017-5).
4. H. Choset and J. Burdick. “Sensor based planning. I. The generalized Voronoi graph.” *Proceedings of 1995 IEEE International Conference on Robotics and Automation*, vol. 2, pp. 1649–1655. [DOI](https://doi.org/10.1109/ROBOT.1995.525511).

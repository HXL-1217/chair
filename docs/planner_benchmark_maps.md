# 全局规划实验地图

工程内提供四张人工生成的黑白栅格地图，采用 ROS `map_server` 的 PGM/YAML 格式，坐标单位为米，分辨率为 `0.02 m/cell`。每张地图都配有用于当前插件的区域/拓扑图 YAML。地图用于可控算法实验，几何尺寸和通道宽度是合成设定，不代表真实建筑测绘结果。

规划器和 Nav2 配置统一采用轮椅真实物理 footprint A，顶点为 `[[0.41, 0.29], [0.41, -0.29], [-0.32, -0.29], [-0.32, 0.29]]`。该 footprint 包含 `0.02 m` 的配置 padding。

## 地图集

| 地图 | 空间布局 | 设计通道 | 建议起点 → 终点 |
| --- | --- | --- | --- |
| `benchmark_two_rooms` | 2 个房间 | 分隔墙上有 `0.84 m` 窄口和 `1.40 m` 宽口 | `(2.0, 2.0)` → `(10.0, 2.0)` |
| `benchmark_three_rooms` | 3 个房间，串联 | 两条 `0.84 m` 窄口和两条 `1.40 m` 宽口 | `(2.0, 2.0)` → `(10.0, 2.0)` |
| `benchmark_four_rooms` | 4 个房间，2×2 | 下方房间间有 `0.84 m` 通道，另外有 `1.40 m` 连接口 | `(4.0, 1.7)` → `(8.0, 1.7)` |
| `benchmark_six_rooms` | 6 个房间，3×2 | 窄通道宽 `0.84 m`、`1.10 m`，另有 `1.40 m` 通道 | `(2.5, 1.7)` → `(5.5, 1.7)` |

各场景的拓扑图只标注相应起终点区域间的一条 `0.84 m` 窄道。其他开放通道由同一个 State Lattice A* 的普通运动基元搜索，拓扑边作为宏边同时扩展。建议在相同起终点下记录统一路径的成本、长度、最小净空、风险积分、宏边数量、扩展状态数和耗时，再改变 `clearance_weight` 或 `risk_weight` 做敏感性对照。

启动示例，在仓库根目录执行：

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select chair_topological_planner jt_chair
source install/local_setup.bash
ROS_DOMAIN_ID=148 ROS_LOCALHOST_ONLY=1 ros2 launch jt_chair topology_planning.launch.py \
  map:="$PWD/src/jt_chair/map/benchmark_two_rooms.yaml" \
  graph:="$PWD/src/jt_chair/map/benchmark_two_rooms_graph.yaml"
```

在 RViz 中使用 **2D Pose Estimate** 设置表格里的起点，使用 **2D Goal Pose** 设置终点。切换场景时同步更换 `map` 与 `graph` 参数，例如：

```bash
ROS_DOMAIN_ID=148 ROS_LOCALHOST_ONLY=1 ros2 launch jt_chair topology_planning.launch.py \
  map:="$PWD/src/jt_chair/map/benchmark_six_rooms.yaml" \
  graph:="$PWD/src/jt_chair/map/benchmark_six_rooms_graph.yaml"
```

脚本可重新生成这些地图和配套 YAML：

```bash
python3 src/jt_chair/scripts/generate_planner_benchmarks.py
```

## 当前工程验证

2026-12-10 在 ROS 2 Humble 下，四张地图均由 `map_server` 正常读取，拓扑图节点位于可行栅格内。使用当前 `nav2_params_wheelchair.yaml`、`profile_0` 和表中起终点调用 `ComputePathToPose`，四次都返回了到达目标的路径。规划器日志给出的单次统一搜索结果如下。

| 地图 | 统一路径代价 | 路径长度 | 最小净空 | 风险积分 | 宏边数 | 扩展状态数 | 规划耗时 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `benchmark_two_rooms` | 8.880 m | 8.154 m | 0.000 m | 0.000 m | 0 | 58,544 | 1.154 s |
| `benchmark_three_rooms` | 9.703 m | 8.165 m | 0.009 m | 0.000 m | 0 | 77,263 | 1.465 s |
| `benchmark_four_rooms` | 4.888 m | 4.123 m | 0.000 m | 0.000 m | 0 | 20,165 | 0.437 s |
| `benchmark_six_rooms` | 3.896 m | 3.087 m | 0.000 m | 0.000 m | 0 | 12,944 | 0.314 s |

这是每张地图的一次集成冒烟测试，使用当前状态格、选项 A footprint 和默认权重，四次都在 2 秒上限内返回路径。它不是重复实验统计，也不能作为实车通行成功率结论。风险积分为零是因为这四张基准图的拓扑边风险值均为零，宏边数为零表示最终路径没有选择拓扑宏边。

## 公开数据集

**HouseExpo** 是与本课题更接近的公开室内布局集合。论文和仓库 README 报告 `35,126` 个二维户型和 `252,550` 个房间，作者项目网页则报告 `35,357` 个户型。JSON 顶点以米为单位并含房间类别，可挑选多房间布局再栅格化为 PGM。该集合基于 SUNCG 的合成室内场景，不能当作实地测绘建筑数据。SUNCG 官方页面说明数据访问需提交协议申请，使用或公开转换后的样本前应核实原始数据条款。见 [HouseExpo 论文](https://arxiv.org/abs/1903.09845)、[项目仓库](https://github.com/TeaganLi/HouseExpo)、[作者项目网页](https://sites.google.com/view/houseexpo/home) 和 [SUNCG 页面](https://sscnet.cs.princeton.edu/)。

**Moving AI Room Maps** 提供 8、16、32、64-room 等离散网格地图和起终点场景文件，适合比较图搜索、启发式搜索和网格规划实现。其官网标注数据采用 Open Data Commons Attribution License。原始 `.map` 以格子为单位，没有轮椅通行所需的真实米制比例，直接指定 ROS 分辨率只能作为人为缩放的算法测试，不能据此报告实际通道净宽或轮椅尺寸适配性。见 [Room Maps 页面](https://movingai.com/benchmarks/room/index.html) 与 [许可说明](https://movingai.com/benchmarks/)。

## 实验范围

内置地图可验证地图解析、拓扑宏边与普通运动基元的统一搜索、宽窄通道竞争和路径代价选择。它们不包含真实建筑测量误差、家具变化或动态行人，也不单独验证 MPC 跟踪和实体轮椅的可通过性。用于论文统计时，应固定地图、起终点、机器人 footprint 和代价参数，并对多组起终点重复记录规划时间、路径长度、宏边数量和路径可行性。

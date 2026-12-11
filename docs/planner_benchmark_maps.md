# 全局规划实验地图

工程内提供四张人工生成的黑白栅格地图，采用 ROS `map_server` 的 PGM/YAML 格式，坐标单位为米，分辨率为 `0.02 m/cell`。每张地图都配有用于当前插件的区域/拓扑图 YAML。地图用于可控算法实验，几何尺寸和通道宽度是合成设定，不代表真实建筑测绘结果。

当前两套 Nav2 配置的本地和全局 costmap 均使用实车非对称 footprint `[[0.41, 0.29], [0.41, -0.29], [-0.32, -0.29], [-0.32, 0.29]]`，padding 为 `0.02 m`，全局 inflation radius 为 `0.60 m`。P1-A2 一节保留当时对称 footprint 的历史数据。

## 地图集

| 地图 | 空间布局 | 设计通道 | 建议起点 → 终点 |
| --- | --- | --- | --- |
| `benchmark_two_rooms` | 2 个房间 | 分隔墙上有 `0.84 m` 窄口和 `1.40 m` 宽口 | `(2.0, 2.0)` → `(10.0, 2.0)` |
| `benchmark_three_rooms` | 3 个房间，串联 | 两条 `0.84 m` 窄口和两条 `1.40 m` 宽口 | `(2.0, 2.0)` → `(10.0, 2.0)` |
| `benchmark_four_rooms` | 4 个房间，2×2 | 下方房间间有 `0.84 m` 通道，另外有 `1.40 m` 连接口 | `(4.0, 1.7)` → `(8.0, 1.7)` |
| `benchmark_six_rooms` | 6 个房间，3×2 | 窄通道宽 `0.84 m`、`1.10 m`，另有 `1.40 m` 通道 | `(2.5, 1.7)` → `(5.5, 1.7)` |

三房间图标注两条串联的 `0.84 m` 窄道，其余基准图各标注一条。其他开放通道由同一个 State Lattice A* 的普通运动基元搜索，拓扑边作为宏边同时扩展。建议在相同起终点下记录统一路径的成本、长度、最小净空、风险积分、宏边数量、扩展状态数和耗时，再改变 `clearance_weight` 或 `risk_weight` 做敏感性对照。

启动示例，在仓库根目录执行：

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select chair_topological_planner jt_chair
source install/local_setup.bash
ROS_DOMAIN_ID=148 ROS_LOCALHOST_ONLY=1 ros2 launch jt_chair topology_planning.launch.py \
  resolution:=0.02 \
  map:="$PWD/src/jt_chair/map/benchmark_two_rooms.yaml" \
  graph:="$PWD/src/jt_chair/map/benchmark_two_rooms_graph.yaml"
```

在 RViz 中使用 **2D Pose Estimate** 设置表格里的起点，使用 **2D Goal Pose** 设置终点。切换场景时同步更换 `map` 与 `graph` 参数，例如：

```bash
ROS_DOMAIN_ID=148 ROS_LOCALHOST_ONLY=1 ros2 launch jt_chair topology_planning.launch.py \
  resolution:=0.02 \
  map:="$PWD/src/jt_chair/map/benchmark_six_rooms.yaml" \
  graph:="$PWD/src/jt_chair/map/benchmark_six_rooms_graph.yaml"
```

脚本可重新生成这些地图和配套 YAML：

```bash
python3 src/jt_chair/scripts/generate_planner_benchmarks.py
```

## P1-A 收口与 P1-B 实验结果

使用 Intel Core i7-1165G7、ROS 2 Humble 和 `RelWithDebInfo`。主表使用 `nav2_params_dw.yaml`、`resolution:=0.02`、`rviz:=false`、`100000` 次扩展和 `2.0 s` 上限。四张图的起终点见地图集，M1–M5 见历史用例表。临时图仅修改标注边的 `risk` 或 `reverse_required`。三模式测试通过可靠、Transient Local 的 `/drive_profile` 消息切换。双房间首个请求使用 `default_mode=1`。

### P1-A 端到端验收

默认 `admissible_heuristic=false`、`heuristic_weight=1.25`。高风险仅将双房间两条窄边的 `risk` 设为 `1.0`，沿用 Mode 1 的 `risk_weight=1.5`。

| 用例 | 代价 m | 长度 m | 几何净空 m | 有效净空 m | 风险积分 m | 转角 rad | 宏边 | 扩展 | 耗时 s |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 双房间 | 10.603 | 8.120 | 0.066 | 0.026 | 0.820 | 2.123 | 1 | 3358 | 0.162 |
| 三房间 | 13.139 | 8.179 | 0.066 | 0.026 | 1.641 | 4.207 | 2 | 6287 | 0.221 |
| 四房间 | 6.611 | 4.120 | 0.066 | 0.026 | 0.820 | 2.171 | 1 | 1990 | 0.128 |
| 六房间 | 5.604 | 3.120 | 0.066 | 0.026 | 0.821 | 2.113 | 1 | 1604 | 0.122 |
| M1 | 13.508 | 12.170 | 0.206 | 0.166 | 0.060 | 7.982 | 0 | 7263 | 0.234 |
| M2 | 13.416 | 12.112 | 0.179 | 0.139 | 0.077 | 7.470 | 0 | 6358 | 0.192 |
| M3 | 12.547 | 11.339 | 0.166 | 0.126 | 0.040 | 7.424 | 0 | 66 | 0.094 |
| M4 | 10.388 | 7.956 | 0.066 | 0.026 | 0.820 | 1.778 | 1 | 3677 | 0.162 |
| M5 | 7.983 | 5.535 | 0.066 | 0.026 | 0.822 | 1.858 | 1 | 2498 | 0.135 |
| 双房间高风险 | 12.539 | 11.493 | 0.174 | 0.134 | 0.077 | 5.716 | 0 | 59 | 0.105 |

10/10 一次返回路径。四图耗时 `0.122–0.221 s`、宏边数 `1 / 2 / 1 / 1`，均达到 `<0.25 s` 的验收阈值。M1–M5 耗时 `0.094–0.234 s`，均达到 `<0.5 s`。三房间与 M1 超出任务目标中的 `0.2 s`。高风险轨迹在 `(x=6.0, y=5.925)` 穿过宽门，耗时 `0.105 s`。

### 搜索权重对照

| 用例 | `w=1.25` 代价 m | `w=1.35` 代价 m | `w=1.25` 扩展 / s | `w=1.35` 扩展 / s | `w=1.0` 修正测地线代价 m | `w=1.25` 相对差值 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 双房间 | 10.603 | 10.603 | 3358 / 0.162 | 2326 / 0.140 | 10.288 | +3.06% |
| 三房间 | 13.139 | 13.139 | 6287 / 0.221 | 4195 / 0.161 | 12.517 | +4.97% |
| 四房间 | 6.611 | 6.611 | 1990 / 0.128 | 1559 / 0.117 | — | — |
| 六房间 | 5.604 | 5.604 | 1604 / 0.122 | 1271 / 0.116 | — | — |
| M1 | 13.508 | 14.940 | 7263 / 0.234 | 4886 / 0.175 | — | — |
| M2 | 13.416 | 15.169 | 6358 / 0.192 | 4787 / 0.160 | — | — |
| M3 | 12.547 | 12.226 | 66 / 0.094 | 63 / 0.095 | — | — |
| M4 | 10.388 | 10.388 | 3677 / 0.162 | 2339 / 0.134 | — | — |
| M5 | 7.983 | 7.983 | 2498 / 0.135 | 1879 / 0.118 | — | — |
| 双房间高风险 | 12.539 | 12.361 | 59 / 0.105 | 53 / 0.096 | — | — |

两组权重都通过 10 个规划请求。保留 `w=1.25`，两张对照图的代价与 `w=1.35` 相同，M1、M2 在 `w=1.25` 下走宽道且实际代价较小。`w=1.0` 为修正测地线对照，严格生产图最优性仍需证明。

### P1-B 三模式对照

A2、A3 分别为双、三房间零语义风险。表中双房间、三房间的 Mode 1 行同时属于场景 A。场景 B 为双房间 `risk=0.5`。场景 C 为双房间双向窄边标为 `reverse_required: true`，起点 `(5.10, 2.00, π)`，终点 `(6.90, 2.00, π)`。

| 用例 | Mode | 代价 m | 长度 m | 几何净空 m | 有效净空 m | 风险积分 m | 转角 rad | 宏边 | 扩展 | 耗时 s |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| A2_mode0 | 0 | 14.069 | 11.793 | 0.286 | 0.216 | 0.099 | 6.359 | 0 | 3055 | 0.154 |
| 双房间 | 1 | 10.603 | 8.120 | 0.066 | 0.026 | 0.820 | 2.123 | 1 | 3358 | 0.162 |
| A2_mode2 | 2 | 8.545 | 8.072 | 0.066 | 0.046 | 0.390 | 0.276 | 1 | 114 | 0.092 |
| A3_mode0 | 0 | 17.357 | 14.086 | 0.259 | 0.189 | 0.177 | 8.138 | 0 | 625 | 0.098 |
| 三房间 | 1 | 13.139 | 8.179 | 0.066 | 0.026 | 1.641 | 4.207 | 2 | 6287 | 0.221 |
| A3_mode2 | 2 | 9.029 | 8.084 | 0.066 | 0.046 | 0.780 | 0.548 | 2 | 172 | 0.088 |
| B_mode0 | 0 | 14.001 | 11.724 | 0.286 | 0.216 | 0.099 | 6.359 | 0 | 99 | 0.109 |
| B_mode1 | 1 | 11.551 | 8.120 | 0.066 | 0.026 | 1.453 | 2.123 | 1 | 964 | 0.111 |
| B_mode2 | 2 | 8.969 | 8.072 | 0.066 | 0.046 | 1.238 | 0.276 | 1 | 42 | 0.086 |
| C_mode0 | 0 | 11.889 | 9.329 | 0.241 | 0.171 | 0.087 | 7.854 | 0 | 4858 | 0.179 |
| C_mode1 | 1 | 5.518 | 1.871 | 0.046 | 0.006 | 1.059 | 6.283 | 0 | 1711 | 0.117 |
| C_mode2 | 2 | 3.046 | 1.871 | 0.046 | 0.026 | 0.611 | 6.283 | 0 | 366 | 0.096 |

场景 A 的 Mode 0 在双房间绕行一个宽门，在三房间绕行两个宽门，均在 `y=5.975 m` 穿墙。Mode 1、2 按 `y=2.000 m` 穿过所有标注窄门，Mode 2 的最小有效净空从 `0.026 m` 增至 `0.046 m`。场景 B 的 Mode 1 和 2 均选窄门，Mode 0 选宽门。场景 C 通过生产入口所调用的 `ReverseRequiredMacroIsAvailableOnlyInPrecisionMode` 单元测试验证模式许可。实际端到端路径分别为宽道、普通基元窄道、普通基元窄道，三条路径均未选倒车宏边。

### 航向与净空核验

默认 M3 输出 294 个位姿。以膨胀后的外接半径、栅格和安全裕度判断开阔区，检查其中 285 个连续三位姿窗口，未发现孤立的伪 `0 rad` 航向。单步最大角差为 `0.1724 rad`，累计转角为 `7.424 rad`。使用原始 PGM 和输出位姿独立复算静态净空、融合风险、长度与转角，表中相关值与日志的三位小数一致。Mode 0、1 的路径总代价也独立复算。Mode 2 的倒车分段标签是规划器内部信息，`nav_msgs/Path` 未携带此字段。

### 原始日志

验收表记录第一次完整验收。默认权重日志为最终构建的复跑，路径指标和扩展量与表中一致，耗时为独立测量。完整 launch 日志、测试结果和路径复算记录位于 `/tmp/chair-p1b`。

<details>
<summary>默认权重与三模式</summary>

```text
two | action 4, 269 poses | [planner_server-3] [INFO] [1796966054.549558979] [planner_server]: Unified State Lattice A*: mode 1, regions 'west_room' -> 'east_room', cost 10.603 m, length 8.120 m, min geom clearance 0.066 m, min eff clearance 0.026 m, risk integral 0.820 m, total turn 2.123 rad, macros 1, expanded 3358 states in 0.158 s
M3 | action 4, 294 poses | [planner_server-3] [INFO] [1796966054.891166470] [planner_server]: Unified State Lattice A*: mode 1, regions 'west_room' -> 'east_room', cost 12.547 m, length 11.339 m, min geom clearance 0.166 m, min eff clearance 0.126 m, risk integral 0.040 m, total turn 7.424 rad, macros 0, expanded 66 states in 0.094 s
A2_mode0 | action 4, 293 poses | [planner_server-3] [INFO] [1796966055.289535090] [planner_server]: Unified State Lattice A*: mode 0, regions 'west_room' -> 'east_room', cost 14.069 m, length 11.793 m, min geom clearance 0.286 m, min eff clearance 0.216 m, risk integral 0.099 m, total turn 6.359 rad, macros 0, expanded 3055 states in 0.142 s
A2_mode2 | action 4, 250 poses | [planner_server-3] [INFO] [1796966055.630419455] [planner_server]: Unified State Lattice A*: mode 2, regions 'west_room' -> 'east_room', cost 8.545 m, length 8.072 m, min geom clearance 0.066 m, min eff clearance 0.046 m, risk integral 0.390 m, total turn 0.276 rad, macros 1, expanded 114 states in 0.093 s
three | action 4, 387 poses | [planner_server-3] [INFO] [1796966059.566059933] [planner_server]: Unified State Lattice A*: mode 1, regions 'west_room' -> 'east_room', cost 13.139 m, length 8.179 m, min geom clearance 0.066 m, min eff clearance 0.026 m, risk integral 1.641 m, total turn 4.207 rad, macros 2, expanded 6287 states in 0.212 s
M1 | action 4, 320 poses | [planner_server-3] [INFO] [1796966060.040647577] [planner_server]: Unified State Lattice A*: mode 1, regions 'west_room' -> 'east_room', cost 13.508 m, length 12.170 m, min geom clearance 0.206 m, min eff clearance 0.166 m, risk integral 0.060 m, total turn 7.982 rad, macros 0, expanded 7263 states in 0.222 s
M2 | action 4, 309 poses | [planner_server-3] [INFO] [1796966060.490128042] [planner_server]: Unified State Lattice A*: mode 1, regions 'east_room' -> 'west_room', cost 13.416 m, length 12.112 m, min geom clearance 0.179 m, min eff clearance 0.139 m, risk integral 0.077 m, total turn 7.470 rad, macros 0, expanded 6358 states in 0.197 s
A3_mode0 | action 4, 361 poses | [planner_server-3] [INFO] [1796966060.853489060] [planner_server]: Unified State Lattice A*: mode 0, regions 'west_room' -> 'east_room', cost 17.357 m, length 14.086 m, min geom clearance 0.259 m, min eff clearance 0.189 m, risk integral 0.177 m, total turn 8.138 rad, macros 0, expanded 625 states in 0.099 s
A3_mode2 | action 4, 350 poses | [planner_server-3] [INFO] [1796966061.197847038] [planner_server]: Unified State Lattice A*: mode 2, regions 'west_room' -> 'east_room', cost 9.029 m, length 8.084 m, min geom clearance 0.066 m, min eff clearance 0.046 m, risk integral 0.780 m, total turn 0.548 rad, macros 2, expanded 172 states in 0.096 s
four | action 4, 192 poses | [planner_server-3] [INFO] [1796966065.201402206] [planner_server]: Unified State Lattice A*: mode 1, regions 'south_west' -> 'south_east', cost 6.611 m, length 4.120 m, min geom clearance 0.066 m, min eff clearance 0.026 m, risk integral 0.820 m, total turn 2.171 rad, macros 1, expanded 1990 states in 0.124 s
M4 | action 4, 256 poses | [planner_server-3] [INFO] [1796966065.609239119] [planner_server]: Unified State Lattice A*: mode 1, regions 'south_west' -> 'south_east', cost 10.388 m, length 7.956 m, min geom clearance 0.066 m, min eff clearance 0.026 m, risk integral 0.820 m, total turn 1.778 rad, macros 1, expanded 3677 states in 0.161 s
six | action 4, 170 poses | [planner_server-3] [INFO] [1796966069.004279815] [planner_server]: Unified State Lattice A*: mode 1, regions 'south_west' -> 'south_center', cost 5.604 m, length 3.120 m, min geom clearance 0.066 m, min eff clearance 0.026 m, risk integral 0.821 m, total turn 2.113 rad, macros 1, expanded 1604 states in 0.124 s
M5 | action 4, 208 poses | [planner_server-3] [INFO] [1796966069.391818758] [planner_server]: Unified State Lattice A*: mode 1, regions 'south_west' -> 'south_center', cost 7.983 m, length 5.535 m, min geom clearance 0.066 m, min eff clearance 0.026 m, risk integral 0.822 m, total turn 1.858 rad, macros 1, expanded 2498 states in 0.137 s
high | action 4, 280 poses | [planner_server-3] [INFO] [1796966072.719055361] [planner_server]: Unified State Lattice A*: mode 1, regions 'west_room' -> 'east_room', cost 12.539 m, length 11.493 m, min geom clearance 0.174 m, min eff clearance 0.134 m, risk integral 0.077 m, total turn 5.716 rad, macros 0, expanded 59 states in 0.105 s
B_mode1 | action 4, 269 poses | [planner_server-3] [INFO] [1796966076.506159885] [planner_server]: Unified State Lattice A*: mode 1, regions 'west_room' -> 'east_room', cost 11.551 m, length 8.120 m, min geom clearance 0.066 m, min eff clearance 0.026 m, risk integral 1.453 m, total turn 2.123 rad, macros 1, expanded 964 states in 0.112 s
B_mode0 | action 4, 292 poses | [planner_server-3] [INFO] [1796966076.852393900] [planner_server]: Unified State Lattice A*: mode 0, regions 'west_room' -> 'east_room', cost 14.001 m, length 11.724 m, min geom clearance 0.286 m, min eff clearance 0.216 m, risk integral 0.099 m, total turn 6.359 rad, macros 0, expanded 99 states in 0.095 s
B_mode2 | action 4, 250 poses | [planner_server-3] [INFO] [1796966077.195125433] [planner_server]: Unified State Lattice A*: mode 2, regions 'west_room' -> 'east_room', cost 8.969 m, length 8.072 m, min geom clearance 0.066 m, min eff clearance 0.046 m, risk integral 1.238 m, total turn 0.276 rad, macros 1, expanded 42 states in 0.093 s
C_mode1 | action 4, 103 poses | [planner_server-3] [INFO] [1796966082.643217115] [planner_server]: Unified State Lattice A*: mode 1, regions 'west_room' -> 'east_room', cost 5.518 m, length 1.871 m, min geom clearance 0.046 m, min eff clearance 0.006 m, risk integral 1.059 m, total turn 6.283 rad, macros 0, expanded 1711 states in 0.117 s
C_mode0 | action 4, 267 poses | [planner_server-3] [INFO] [1796966083.066265769] [planner_server]: Unified State Lattice A*: mode 0, regions 'west_room' -> 'east_room', cost 11.889 m, length 9.329 m, min geom clearance 0.241 m, min eff clearance 0.171 m, risk integral 0.087 m, total turn 7.854 rad, macros 0, expanded 4858 states in 0.174 s
C_mode2 | action 4, 103 poses | [planner_server-3] [INFO] [1796966083.404776045] [planner_server]: Unified State Lattice A*: mode 2, regions 'west_room' -> 'east_room', cost 3.046 m, length 1.871 m, min geom clearance 0.046 m, min eff clearance 0.026 m, risk integral 0.611 m, total turn 6.283 rad, macros 0, expanded 366 states in 0.091 s
```

</details>

<details>
<summary>无权代价对照</summary>

```text
two | action 4, 250 poses | [planner_server-3] [INFO] [1796965753.903509521] [planner_server]: Unified State Lattice A*: mode 1, regions 'west_room' -> 'east_room', cost 10.288 m, length 8.072 m, min geom clearance 0.066 m, min eff clearance 0.026 m, risk integral 0.824 m, total turn 0.276 rad, macros 1, expanded 8699 states in 0.257 s
three | action 4, 350 poses | [planner_server-3] [INFO] [1796965757.738862418] [planner_server]: Unified State Lattice A*: mode 1, regions 'west_room' -> 'east_room', cost 12.517 m, length 8.084 m, min geom clearance 0.066 m, min eff clearance 0.026 m, risk integral 1.648 m, total turn 0.548 rad, macros 2, expanded 16705 states in 0.385 s
```

</details>

<details>
<summary>较高权重对照</summary>

```text
two | action 4, 269 poses | [planner_server-3] [INFO] [1796965762.800817147] [planner_server]: Unified State Lattice A*: mode 1, regions 'west_room' -> 'east_room', cost 10.603 m, length 8.120 m, min geom clearance 0.066 m, min eff clearance 0.026 m, risk integral 0.820 m, total turn 2.123 rad, macros 1, expanded 2326 states in 0.140 s
M3 | action 4, 270 poses | [planner_server-3] [INFO] [1796965763.144126866] [planner_server]: Unified State Lattice A*: mode 1, regions 'west_room' -> 'east_room', cost 12.226 m, length 11.262 m, min geom clearance 0.213 m, min eff clearance 0.173 m, risk integral 0.036 m, total turn 5.853 rad, macros 0, expanded 63 states in 0.095 s
three | action 4, 387 poses | [planner_server-3] [INFO] [1796965766.824513215] [planner_server]: Unified State Lattice A*: mode 1, regions 'west_room' -> 'east_room', cost 13.139 m, length 8.179 m, min geom clearance 0.066 m, min eff clearance 0.026 m, risk integral 1.641 m, total turn 4.207 rad, macros 2, expanded 4195 states in 0.161 s
M1 | action 4, 414 poses | [planner_server-3] [INFO] [1796965767.252439698] [planner_server]: Unified State Lattice A*: mode 1, regions 'west_room' -> 'east_room', cost 14.940 m, length 9.863 m, min geom clearance 0.066 m, min eff clearance 0.026 m, risk integral 1.629 m, total turn 5.211 rad, macros 2, expanded 4886 states in 0.175 s
M2 | action 4, 447 poses | [planner_server-3] [INFO] [1796965767.675402951] [planner_server]: Unified State Lattice A*: mode 1, regions 'east_room' -> 'west_room', cost 15.169 m, length 9.886 m, min geom clearance 0.066 m, min eff clearance 0.026 m, risk integral 1.626 m, total turn 6.635 rad, macros 2, expanded 4787 states in 0.160 s
four | action 4, 192 poses | [planner_server-3] [INFO] [1796965771.584710301] [planner_server]: Unified State Lattice A*: mode 1, regions 'south_west' -> 'south_east', cost 6.611 m, length 4.120 m, min geom clearance 0.066 m, min eff clearance 0.026 m, risk integral 0.820 m, total turn 2.171 rad, macros 1, expanded 1559 states in 0.117 s
M4 | action 4, 256 poses | [planner_server-3] [INFO] [1796965771.964411707] [planner_server]: Unified State Lattice A*: mode 1, regions 'south_west' -> 'south_east', cost 10.388 m, length 7.956 m, min geom clearance 0.066 m, min eff clearance 0.026 m, risk integral 0.820 m, total turn 1.778 rad, macros 1, expanded 2339 states in 0.134 s
six | action 4, 170 poses | [planner_server-3] [INFO] [1796965775.398460938] [planner_server]: Unified State Lattice A*: mode 1, regions 'south_west' -> 'south_center', cost 5.604 m, length 3.120 m, min geom clearance 0.066 m, min eff clearance 0.026 m, risk integral 0.821 m, total turn 2.113 rad, macros 1, expanded 1271 states in 0.116 s
M5 | action 4, 208 poses | [planner_server-3] [INFO] [1796965775.759597594] [planner_server]: Unified State Lattice A*: mode 1, regions 'south_west' -> 'south_center', cost 7.983 m, length 5.535 m, min geom clearance 0.066 m, min eff clearance 0.026 m, risk integral 0.822 m, total turn 1.858 rad, macros 1, expanded 1879 states in 0.118 s
high | action 4, 251 poses | [planner_server-3] [INFO] [1796965779.229106226] [planner_server]: Unified State Lattice A*: mode 1, regions 'west_room' -> 'east_room', cost 12.361 m, length 11.444 m, min geom clearance 0.179 m, min eff clearance 0.139 m, risk integral 0.058 m, total turn 5.197 rad, macros 0, expanded 53 states in 0.096 s
```

</details>

<details>
<summary>第二套配置冒烟</summary>

```text
three | action 4, 387 poses | [planner_server-3] [INFO] [1796965783.443744584] [planner_server]: Unified State Lattice A*: mode 1, regions 'west_room' -> 'east_room', cost 13.139 m, length 8.179 m, min geom clearance 0.066 m, min eff clearance 0.026 m, risk integral 1.641 m, total turn 4.207 rad, macros 2, expanded 6287 states in 0.204 s
```

</details>

## P1-A2 实验结果

2026-12-11 在 Intel Core i7-1165G7、ROS 2 Humble 下，以 `RelWithDebInfo` 构建。用 `topology_planning.launch.py rviz:=false resolution:=0.02` 启动 Planner Server，向 `/compute_path_to_pose` 发送 `planner_id: GridBased`、`use_start: true` 的请求。基准图用 `nav2_params_wheelchair.yaml`，起终点见上表，两端航向均为 `0 rad`。扩展与时间上限为 `100000`、`2.0 s`。表格记录插件日志中的耗时，成功请求均核对了返回路径的起点和终点位姿。用静态地图和带 padding 的 footprint 独立复算六条基准成功路径、三条 M 用例成功路径及高风险对照路径，代价、长度、最小净空与风险积分均复现日志的三位小数。

P0 使用独立目录内的提交 `7b4db3c` 重跑，配置采用本表同一轮椅 footprint。上轮 P0 冒烟记录的耗时为 `1.392 / 1.782 / 0.557 / 0.396 s`，下表使用本次完整重跑数据。P1-A 行来自该阶段原始日志。各行均为一次规划请求。

| 地图 | 版本 | 代价 | 长度 m | 最小净空 m | 风险积分 m | 宏边数 | 扩展 | 耗时 s |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `benchmark_two_rooms` | P0 重跑 | 9.261 | 8.149 | 0.004 | 0.000 | 0 | 68,739 | 1.355 |
| `benchmark_two_rooms` | P1-A | 9.239 | 8.154 | 0.024 | 0.000 | 1 | 64,627 | 1.483 |
| `benchmark_two_rooms` | P1-A2 `w=1.0` | 9.151 | 8.103 | 0.024 | 0.000 | 1 | 56,400 | 1.149 |
| `benchmark_two_rooms` | P1-A2 `w=1.15` | — | — | — | — | — | 100,000 | 1.544 |
| `benchmark_three_rooms` | P0 重跑 | 10.374 | 8.176 | 0.004 | 0.000 | 0 | 87,163 | 1.654 |
| `benchmark_three_rooms` | P1-A | 10.365 | 8.244 | 0.004 | 0.000 | 1 | 86,922 | 1.938 |
| `benchmark_three_rooms` | P1-A2 `w=1.0` | 10.223 | 8.153 | 0.024 | 0.000 | 2 | 75,297 | 1.498 |
| `benchmark_three_rooms` | P1-A2 `w=1.15` | — | — | — | — | — | 100,000 | 1.549 |
| `benchmark_four_rooms` | P0 重跑 | 5.240 | 4.129 | 0.004 | 0.000 | 0 | 23,319 | 0.488 |
| `benchmark_four_rooms` | P1-A | 5.201 | 4.154 | 0.024 | 0.000 | 1 | 23,432 | 0.567 |
| `benchmark_four_rooms` | P1-A2 `w=1.0` | 5.143 | 4.103 | 0.024 | 0.000 | 1 | 18,924 | 0.430 |
| `benchmark_four_rooms` | P1-A2 `w=1.15` | 5.181 | 4.116 | 0.024 | 0.000 | 1 | 17,012 | 0.364 |
| `benchmark_six_rooms` | P0 重跑 | 4.254 | 3.180 | 0.004 | 0.000 | 0 | 16,042 | 0.373 |
| `benchmark_six_rooms` | P1-A | 4.229 | 3.171 | 0.024 | 0.000 | 1 | 15,219 | 0.395 |
| `benchmark_six_rooms` | P1-A2 `w=1.0` | 4.149 | 3.139 | 0.024 | 0.000 | 1 | 11,965 | 0.296 |
| `benchmark_six_rooms` | P1-A2 `w=1.15` | 4.166 | 3.131 | 0.024 | 0.000 | 1 | 8,256 | 0.234 |

`w=1.0` 的四张地图均成功。双、三房间较 P1-A 分别少扩展 `12.7%`、`13.4%`，耗时分别缩短 `22.5%`、`22.7%`。三房间使用两条宏边，最小净空由 `0.004 m` 提升至 `0.024 m`。默认 `w=1.15` 下，四、六房间满足 `0.5 s`、宏边数及净空要求，双、三房间触及扩展上限。这两张图缺少默认权重下的成功代价，因此 `<1%` 的代价偏差验收无法计算。

<details>
<summary>P0 四图原始日志（重跑）</summary>

```text
[planner_server-3] [INFO] [1796961384.739534773] [planner_server]: Unified State Lattice A*: regions 'west_room' -> 'east_room', cost 9.261 m, length 8.149 m, minimum clearance 0.004 m, risk integral 0.000 m, macros 0, expanded 68739 states in 1.355 s
[planner_server-3] [INFO] [1796961391.793417562] [planner_server]: Unified State Lattice A*: regions 'west_room' -> 'east_room', cost 10.374 m, length 8.176 m, minimum clearance 0.004 m, risk integral 0.000 m, macros 0, expanded 87163 states in 1.654 s
[planner_server-3] [INFO] [1796961397.582590969] [planner_server]: Unified State Lattice A*: regions 'south_west' -> 'south_east', cost 5.240 m, length 4.129 m, minimum clearance 0.004 m, risk integral 0.000 m, macros 0, expanded 23319 states in 0.488 s
[planner_server-3] [INFO] [1796961403.555119656] [planner_server]: Unified State Lattice A*: regions 'south_west' -> 'south_center', cost 4.254 m, length 3.180 m, minimum clearance 0.004 m, risk integral 0.000 m, macros 0, expanded 16042 states in 0.373 s
```

</details>

<details>
<summary>P1-A 四图原始日志</summary>

```text
[planner_server-3] [INFO] [1796918738.839383070] [planner_server]: Unified State Lattice A*: regions 'west_room' -> 'east_room', cost 9.239 m, length 8.154 m, minimum clearance 0.024 m, risk integral 0.000 m, macros 1, expanded 64627 states in 1.483 s
[planner_server-3] [INFO] [1796918768.866376314] [planner_server]: Unified State Lattice A*: regions 'west_room' -> 'east_room', cost 10.365 m, length 8.244 m, minimum clearance 0.004 m, risk integral 0.000 m, macros 1, expanded 86922 states in 1.938 s
[planner_server-3] [INFO] [1796918059.921950904] [planner_server]: Unified State Lattice A*: regions 'south_west' -> 'south_east', cost 5.201 m, length 4.154 m, minimum clearance 0.024 m, risk integral 0.000 m, macros 1, expanded 23432 states in 0.567 s
[planner_server-3] [INFO] [1796918101.895147370] [planner_server]: Unified State Lattice A*: regions 'south_west' -> 'south_center', cost 4.229 m, length 3.171 m, minimum clearance 0.024 m, risk integral 0.000 m, macros 1, expanded 15219 states in 0.395 s
```

</details>

<details>
<summary>P1-A2 四图原始日志（两组权重）</summary>

```text
[planner_server-3] [WARN] [1796961140.386044154] [planner_server]: GridBased plugin failed to plan calculation to (10.00, 2.00): "Unified State Lattice A* found no path within the configured search limit 1.543541 s after expanding 100000 states and 988 topological transitions"
[planner_server-3] [WARN] [1796961147.229437032] [planner_server]: GridBased plugin failed to plan calculation to (10.00, 2.00): "Unified State Lattice A* found no path within the configured search limit 1.549255 s after expanding 100000 states and 1470 topological transitions"
[planner_server-3] [INFO] [1796961152.735788809] [planner_server]: Unified State Lattice A*: regions 'south_west' -> 'south_east', cost 5.181 m, length 4.116 m, minimum clearance 0.024 m, risk integral 0.000 m, macros 1, expanded 17012 states in 0.364 s
[planner_server-3] [INFO] [1796961158.320342084] [planner_server]: Unified State Lattice A*: regions 'south_west' -> 'south_center', cost 4.166 m, length 3.131 m, minimum clearance 0.024 m, risk integral 0.000 m, macros 1, expanded 8256 states in 0.234 s
[planner_server-3] [INFO] [1796961165.168975491] [planner_server]: Unified State Lattice A*: regions 'west_room' -> 'east_room', cost 9.151 m, length 8.103 m, minimum clearance 0.024 m, risk integral 0.000 m, macros 1, expanded 56400 states in 1.149 s
[planner_server-3] [INFO] [1796961172.370705991] [planner_server]: Unified State Lattice A*: regions 'west_room' -> 'east_room', cost 10.223 m, length 8.153 m, minimum clearance 0.024 m, risk integral 0.000 m, macros 2, expanded 75297 states in 1.498 s
[planner_server-3] [INFO] [1796961178.218343823] [planner_server]: Unified State Lattice A*: regions 'south_west' -> 'south_east', cost 5.143 m, length 4.103 m, minimum clearance 0.024 m, risk integral 0.000 m, macros 1, expanded 18924 states in 0.430 s
[planner_server-3] [INFO] [1796961184.000838858] [planner_server]: Unified State Lattice A*: regions 'south_west' -> 'south_center', cost 4.149 m, length 3.139 m, minimum clearance 0.024 m, risk integral 0.000 m, macros 1, expanded 11965 states in 0.296 s
```

</details>

### 非对齐起终点和高风险宽道

M1、M2 用 `nav2_params_dw.yaml`，其余用 `nav2_params_wheelchair.yaml`。坐标为 `(x, y, yaw)`，单位为米和弧度。默认运行均使用 `w=1.15`、`admissible_heuristic=true` 以及 `2.0 s / 100000`。高风险用例在临时图里把窄道双向 `risk` 设为 `1.0`，临时配置将三个 profile 的 `risk_weight` 设为 `10.0`。

| 用例 | 地图 | 起点 → 终点 | 代价 | 长度 m | 最小净空 m | 风险积分 m | 宏边数 | 扩展 | 耗时 s |
| --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| M1 | 三房间 | `(1.15, 2.783, 0.136)` → `(10.263, 3.231, 0.037)` | 11.273 | 9.853 | 0.000 | 0.000 | 1 | 81,855 | 1.424 |
| M2 | 三房间 | `(10.263, 3.231, 3.05)` → `(1.15, 2.783, -2.95)` | 11.163 | 9.765 | 0.066 | 0.000 | 2 | 78,984 | 1.314 |
| M3 | 双房间 | `(1.37, 5.42, -0.65)` → `(10.63, 1.48, 0.22)` | — | — | — | — | — | 100,000 | 1.598 |
| M4 | 四房间 | `(1.83, 1.24, 0.41)` → `(9.47, 2.36, -0.18)` | — | — | — | — | — | 100,000 | 1.499 |
| M5 | 六房间 | `(1.41, 2.33, -0.30)` → `(6.72, 1.38, 0.15)` | 6.598 | 5.535 | 0.024 | 0.000 | 1 | 25,723 | 0.522 |
| 高风险 | 双房间 | `(2, 2, 0)` → `(10, 2, 0)` | — | — | — | — | — | 100,000 | 1.520 |

默认配置下 M1、M2、M5 返回路径，M5 达到 `<1 s`。M3、M4 和高风险用例在 10 万次扩展时结束。M1 的 `0.000 m` 是积分中报告的最小净空，返回路径通过了采样碰撞校验。

将高风险用例的临时配置改为 `admissible_heuristic=false`，其余参数相同，`0.099 s` 成功。返回轨迹在分隔墙 `x=6.000 m` 处通过 `y=5.875 m`，位于宽口，宏边数和风险积分均为零。P1-A 此用例放宽到 `300000` 扩展才成功，耗时 `3.054 s`。

<details>
<summary>M1–M5、默认高风险与高风险对照原始日志</summary>

```text
[planner_server-3] [INFO] [1796961190.873266896] [planner_server]: Unified State Lattice A*: regions 'west_room' -> 'east_room', cost 11.273 m, length 9.853 m, minimum clearance 0.000 m, risk integral 0.000 m, macros 1, expanded 81855 states in 1.424 s
[planner_server-3] [INFO] [1796961197.542512646] [planner_server]: Unified State Lattice A*: regions 'east_room' -> 'west_room', cost 11.163 m, length 9.765 m, minimum clearance 0.066 m, risk integral 0.000 m, macros 2, expanded 78984 states in 1.314 s
[planner_server-3] [WARN] [1796961204.710314246] [planner_server]: GridBased plugin failed to plan calculation to (10.63, 1.48): "Unified State Lattice A* found no path within the configured search limit 1.598132 s after expanding 100000 states and 575 topological transitions"
[planner_server-3] [WARN] [1796961211.303199237] [planner_server]: GridBased plugin failed to plan calculation to (9.47, 2.36): "Unified State Lattice A* found no path within the configured search limit 1.499458 s after expanding 100000 states and 1706 topological transitions"
[planner_server-3] [INFO] [1796961217.061586569] [planner_server]: Unified State Lattice A*: regions 'south_west' -> 'south_center', cost 6.598 m, length 5.535 m, minimum clearance 0.024 m, risk integral 0.000 m, macros 1, expanded 25723 states in 0.522 s
[planner_server-3] [WARN] [1796961223.894608454] [planner_server]: GridBased plugin failed to plan calculation to (10.00, 2.00): "Unified State Lattice A* found no path within the configured search limit 1.520393 s after expanding 100000 states and 0 topological transitions"
[planner_server-3] [INFO] [1796961229.964825268] [planner_server]: Unified State Lattice A*: regions 'west_room' -> 'east_room', cost 12.312 m, length 12.092 m, minimum clearance 0.001 m, risk integral 0.000 m, macros 0, expanded 126 states in 0.099 s
[planner_server-3] [INFO] [1796918705.392973740] [planner_server]: Unified State Lattice A*: regions 'west_room' -> 'east_room', cost 11.618 m, length 11.559 m, minimum clearance 0.008 m, risk integral 0.000 m, macros 0, expanded 139028 states in 3.054 s
```

</details>

### 较高权重对照

临时配置使用 `w=1.55`、`admissible_heuristic=false`，沿用相同地图、footprint 及运行上限。四张基准图均在 `0.090–0.094 s` 内完成，分别使用 `1 / 2 / 1 / 1` 条宏边，最小净空均为 `0.024 m`。双、三房间代价比 P1-A2 的 `w=1.0` 分别高 `3.9%`、`2.3%`。M1–M5 均成功，耗时 `0.091–0.094 s`。这组配置用于观察扩大搜索引导强度对耗时与路径代价的影响。默认配置的验收以此前两张表为准。

<details>
<summary>较高权重对照原始日志</summary>

```text
[planner_server-3] [INFO] [1796961236.204971593] [planner_server]: Unified State Lattice A*: regions 'west_room' -> 'east_room', cost 9.506 m, length 8.396 m, minimum clearance 0.024 m, risk integral 0.000 m, macros 1, expanded 50 states in 0.093 s
[planner_server-3] [INFO] [1796961241.910218773] [planner_server]: Unified State Lattice A*: regions 'west_room' -> 'east_room', cost 10.460 m, length 8.315 m, minimum clearance 0.024 m, risk integral 0.000 m, macros 2, expanded 62 states in 0.094 s
[planner_server-3] [INFO] [1796961247.606049864] [planner_server]: Unified State Lattice A*: regions 'south_west' -> 'south_east', cost 5.260 m, length 4.173 m, minimum clearance 0.024 m, risk integral 0.000 m, macros 1, expanded 41 states in 0.091 s
[planner_server-3] [INFO] [1796961253.344047752] [planner_server]: Unified State Lattice A*: regions 'south_west' -> 'south_center', cost 4.259 m, length 3.186 m, minimum clearance 0.024 m, risk integral 0.000 m, macros 1, expanded 10 states in 0.090 s
[planner_server-3] [INFO] [1796961259.288891032] [planner_server]: Unified State Lattice A*: regions 'west_room' -> 'east_room', cost 11.911 m, length 10.490 m, minimum clearance 0.066 m, risk integral 0.000 m, macros 2, expanded 49 states in 0.094 s
[planner_server-3] [INFO] [1796961265.223824060] [planner_server]: Unified State Lattice A*: regions 'east_room' -> 'west_room', cost 12.086 m, length 10.590 m, minimum clearance 0.000 m, risk integral 0.000 m, macros 2, expanded 36 states in 0.091 s
[planner_server-3] [INFO] [1796961270.929899452] [planner_server]: Unified State Lattice A*: regions 'west_room' -> 'east_room', cost 12.797 m, length 11.619 m, minimum clearance 0.016 m, risk integral 0.000 m, macros 1, expanded 62 states in 0.094 s
[planner_server-3] [INFO] [1796961276.928538354] [planner_server]: Unified State Lattice A*: regions 'south_west' -> 'south_east', cost 9.595 m, length 8.499 m, minimum clearance 0.024 m, risk integral 0.000 m, macros 1, expanded 25 states in 0.091 s
[planner_server-3] [INFO] [1796961282.871719498] [planner_server]: Unified State Lattice A*: regions 'south_west' -> 'south_center', cost 7.227 m, length 6.138 m, minimum clearance 0.024 m, risk integral 0.000 m, macros 1, expanded 17 states in 0.091 s
[planner_server-3] [INFO] [1796961288.668313051] [planner_server]: Unified State Lattice A*: regions 'west_room' -> 'east_room', cost 13.023 m, length 12.637 m, minimum clearance 0.001 m, risk integral 0.000 m, macros 0, expanded 65 states in 0.094 s
```

</details>

## 公开数据集

**HouseExpo** 是与本课题更接近的公开室内布局集合。论文和仓库 README 报告 `35,126` 个二维户型和 `252,550` 个房间，作者项目网页则报告 `35,357` 个户型。JSON 顶点以米为单位并含房间类别，可挑选多房间布局再栅格化为 PGM。该集合基于 SUNCG 的合成室内场景，不能当作实地测绘建筑数据。SUNCG 官方页面说明数据访问需提交协议申请，使用或公开转换后的样本前应核实原始数据条款。见 [HouseExpo 论文](https://arxiv.org/abs/1903.09845)、[项目仓库](https://github.com/TeaganLi/HouseExpo)、[作者项目网页](https://sites.google.com/view/houseexpo/home) 和 [SUNCG 页面](https://sscnet.cs.princeton.edu/)。

**Moving AI Room Maps** 提供 8、16、32、64-room 等离散网格地图和起终点场景文件，适合比较图搜索、启发式搜索和网格规划实现。其官网标注数据采用 Open Data Commons Attribution License。原始 `.map` 以格子为单位，没有轮椅通行所需的真实米制比例，直接指定 ROS 分辨率只能作为人为缩放的算法测试，不能据此报告实际通道净宽或轮椅尺寸适配性。见 [Room Maps 页面](https://movingai.com/benchmarks/room/index.html) 与 [许可说明](https://movingai.com/benchmarks/)。

## 实验范围

内置地图可验证地图解析、拓扑宏边与普通运动基元的统一搜索、宽窄通道竞争和路径代价选择。它们不包含真实建筑测量误差、家具变化或动态行人，也不单独验证 MPC 跟踪和实体轮椅的可通过性。用于论文统计时，应固定地图、起终点、机器人 footprint 和代价参数，并对多组起终点重复记录规划时间、路径长度、宏边数量和路径可行性。

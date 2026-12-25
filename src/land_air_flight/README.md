# 第3、4组 空中轨迹规划仿真（ROS 2 Humble）

## 软件环境与运行

Ubuntu 22.04，ROS 2 Humble，Python 3.10，RViz2，NumPy，Pillow。使用有限差分贝塞尔导数的数值仿真与轨迹播放，无需 PX4 或 Gazebo。地面功能包继续使用原有命令。

在仓库根目录执行：

```bash
sudo apt update
sudo apt install -y python3-colcon-common-extensions python3-numpy python3-pil ros-humble-rviz2
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select land_air_flight
source install/setup.bash
ros2 launch land_air_flight flight.launch.py scenario:=g3
# 关闭当前窗口后，运行第4组：
ros2 launch land_air_flight flight.launch.py scenario:=g4
# 若只需复现实验数据和制图（无 RViz 图形窗口）：
ros2 run land_air_flight benchmark --repeat 10 --output air_results/benchmark
```

也可执行 `bash run_air.sh g3`、`bash run_air.sh g4`、`bash run_air.sh benchmark`。RViz 启动后若需显示膨胀占据栅格，可在 launch 命令后加 `show_inflated:=true`。通过 `playback_rate:=0.5` 慢速播放。两组共用同一地图；每次启动都生成两组数据，保存目录可通过 `output_dir:=air_results/g3` 指定。播放表达参考质心位置，姿态仅用航向示意。

## 实验设计

- 地图 40 × 22 × 12 m，体素边长 0.5 m。外墙高 9 m，左右带横向凸台的隔墙高 4 m，中间两道交错隔墙高 7 m。起点 (3.75, 8.25, 2.75) m，终点 (36.75, 16.75, 2.75) m。以 1.25 m 球体包络整体，加安全距离 0.25 m。膨胀包含地图边界，禁止穿角。
- 第3组：3D A* 和 3D Lazy Theta* 使用同一 26 邻域、欧氏代价和启发函数。每种方法执行相同的视线简化、局部凸安全走廊、五次 Bézier 最小加加速度优化和时间调整。两种算法分别预热一次，再逐轮交替执行完整规划，统计各阶段和全流程的中位数及四分位数。
- 第4组：使用第3组 Lazy Theta* 的曲线控制点。初始段时长 max(段长/3.5, 0.6) s，由连续推力、倾角、速度和加速度约束检查，利用二分法全段等比例延长时间；控制点固定，保留速度及加速度的连续性。通过导数曲线细分后的控制点凸包作连续约束检查。
- 仿真参数：质量 20 kg，重力加速度 9.81 m/s²，合推力上限 313.92 N（1.6 倍重力），倾角上限 30°，速度上限 6 m/s，加速度上限 7 m/s²。以上为可修改的仿真假设。若已有实物参数，请修改 core.py 中 Parameters 后重新运行。

## 第3组规划耗时

在仓库根目录执行 `bash run_air.sh benchmark`。默认每种算法重复 10 次，结果存入 `air_results/benchmark/`。增加重复次数可用 `bash run_air.sh benchmark --repeat 30`。同一轮的两个算法共用同一张已膨胀地图，各自独立搜索和生成轨迹。

`planning_repeats.csv` 每行对应一次完整规划，各项单位均为 ms。

| 字段 | 计时范围 |
|---|---|
| `search_ms` | 原有粗路径搜索计时，从扩展循环开始到路径回溯完成 |
| `simplify_ms` | 视线简化 |
| `corridor_ms` | 局部凸安全走廊构建 |
| `initial_time_ms` | 初始段时长分配 |
| `bezier_ms` | 五次 Bézier 曲线控制点求解 |
| `retime_ms` | 连续约束检查和时长调整 |
| `sampling_ms` | 按调整后的时长生成时间、位置、速度和加速度序列 |
| `planning_ms` | 从调用搜索到生成参考轨迹序列的实际总耗时，包含搜索初始化、路径复核及阶段间开销 |

总耗时直接用 `time.perf_counter()` 测量，排除建图、预热、事后评价、制图、文件读写及 RViz 播放。`metrics.csv` 和 `metrics.json` 中的 `planning_median_ms`、`planning_q1_ms`、`planning_q3_ms` 由逐轮总耗时直接统计。各阶段的中位数之和通常与总耗时中位数不同。`time_s` 表示轨迹对应的飞行时长，单位为 s。

`06_search_time` 和 `10_planning_time` 分别显示逐轮搜索耗时与完整规划耗时。两种方法应在相同硬件、软件环境与系统负载下对比。

## 结果文件

`metrics.json`：两组指标、重复次数和运行环境；`metrics.csv`：指标表；`search_repeats.csv`：逐次求解耗时；`*_trajectory.csv`：时间、位置、速度、加速度、合推力、倾角、净空和超限标记；`*_raw.csv`、`*_waypoints.csv`：航路点；`controls.json`：走廊半空间和曲线控制点；`voxel_map.npz`：原始/膨胀栅格；制图结果包括 300 dpi PNG 和 SVG 矢量图。

### 地图与路径图

在仓库根目录执行 `bash run_air.sh benchmark`，图片输出到 `air_results/benchmark/`。所有障碍物依据体素中心的实际高度共用红、黄、绿、青、蓝、紫色带。外墙参与碰撞检测。正交投影的俯角分别为 50° 和 90°。俯视图中的路径穿过墙体投影处表示从墙上方飞越，飞行高度和净距见 `04_altitude_clearance`。

| 内容 | 50° 斜视图 | 90° 俯视图 |
|---|---|---|
| 地图和起终点 | `01_voxel_map` | `01_voxel_map_top` |
| 第3组原始路径 | `02_raw_paths` | — |
| 第3组平滑轨迹对比 | `03_smoothed_paths` | `07_plan_view` |
| 第4组配时调整前后的共同轨迹 | `08_g4_flight` | `09_g4_plan_view` |

第4组仅调整段时长，几何轨迹重合，两种配时的约束曲线见 `05_time_constraints`。RViz 默认使用可旋转的 Orbit 透视视图，在 Views 面板选择 Plan view 可切换到正交俯视图。

合推力和倾角依据平动模型计算。对每段速度和加速度 Bézier 控制多边形进行四级 de Casteljau 细分，在每个子段控制点上检查，作为整个连续轨迹的保守证书。曲线位置在全部安全走廊内；净空指标按未膨胀障碍物及地图边界测量，扣除平台球形包络半径。每段用 241 个等间隔参数点计算采样指标，公共端点只记一次。尚未验证姿态闭环、旋翼力矩分配及实际电机限制。

## ROS 2 话题

| 话题 | 类型 | 内容 |
|---|---|---|
| /air/scene | visualization_msgs/MarkerArray | 按高度着色的体素、地面网格、起终点、搜索折线与平滑曲线 |
| /air/vehicles | visualization_msgs/MarkerArray | 两种方案的参考位置播放 |
| /air/planned_path | nav_msgs/Path | 本文算法轨迹 |
| /air/baseline_path | nav_msgs/Path | 基准算法轨迹 |
| /air/metrics | std_msgs/String | 指标 JSON |
| /air/status | std_msgs/String | 两方案当前参考时刻、位置、推力、倾角 |

不依赖 ROS 的数值验证（在功能包目录）：`python3 -m land_air_flight.benchmark --repeat 10 --output air_results`。

## 参考文献

- Nash A, Koenig S, Tovey C. Lazy Theta*: Any-Angle Path Planning and Path Length Analysis in 3D. AAAI, 2010.
- 陆空两栖平台论文第2章式（2-30）与第3章3.3节（安全走廊、最小加加速度和时间分配）。

# 陆空两栖平台｜第三章地面轨迹规划

目标环境为 Ubuntu 22.04、ROS 2 Humble、系统 Python 3.10，采用 ament_python 构建。解压后得到 land_air_ws 工作区，目录名可更改。请把工作区放在 Ubuntu 用户主目录内，避免在 VMware 共享目录中直接构建。包名为 land_air_ground。

## 论文配图版

直接运行 `bash run.sh g1` 或 `bash run.sh g2`。每次启动规划节点（包括 `rviz:=false`）时，终端打印的结果目录里会同时生成 **g1.svg** 或 **g2.svg**。矢量图保留完整路径，并沿途绘制若干车辆位姿，便于插入论文。benchmark 同时导出原始路径、拟合轨迹、统计数据、路径图和状态曲线（g1_profiles.svg、g2_profiles.svg）。

浅色细线间距为 0.20 m，主网格间距为 1 m，坐标轴每 2 m 标一次。编号和颜色用于区分固定障碍物，所有障碍的占据值均为 100。障碍物边界、车辆参数和起终点沿用原版。绿色圆环表示起点，玫红色标记表示目标点。

车模按 2.00 m × 1.10 m 外廓及 1.20 m 轴距绘制，后轴中点为参考点，箭头指向车头。ψ 为轨迹数据中的偏航角，相对地图 x 轴正向逆时针为正，前轮按等效转角绘制。沿途车模是不同里程处的静态快照。G1 绘制三种原始搜索路径，仅为改进 Hybrid A* 轨迹绘制车模。G2 在两条轨迹重合段只画一次，停车时橙色方案为 7.5°，蓝色方案为 90.0°。两种方案的停车位置相近，车身局部重叠。

在 RViz2 的 **Map and paths → Namespaces** 中可单独隐藏 `cells`（细网格）、`hatching`（斜纹）等图层。取消勾选 **Reference vehicles** 可查看静态轨迹。原始显示版本保留在 [classic-map 分支](https://github.com/zilongdai/land-air-ground-ros2/tree/classic-map)。

### G1　栅格 A*、传统 Hybrid A* 与改进 Hybrid A*

![G1 路径比较](docs/g1.svg)

![G1 三种参考轨迹状态对比](docs/g1_profiles.svg)

### G2　终点位置与航向约束

![G2 终端航向比较](docs/g2.svg)

![G2 航向约束状态对比](docs/g2_profiles.svg)

## 方法与对照设置

传统 Hybrid A* 对每个离散位姿 (x, y, ψ) 扩展五种定曲率运动原语；保留前一原语曲率用于转向变化代价与终点回正判定。改进法将曲率档位纳入搜索状态，只允许相邻档位之间连续线性过渡。两法共享地图、几何外廓、前进约束、最大曲率档位、原语长度、位置容差、末端回正、代价权重与位置启发场。传统法的曲率可在原语接点跳变，因此需要额外曲率拟合；改进法直接由原语生成连续曲率路径。第一组绘制原始搜索路径和经相同速度规划的三条参考轨迹，第二组评估改进法的终端航向约束。

## 首次运行

在 Ubuntu 文件管理器中进入包含 run.sh 的文件夹，右键选择“在终端打开”。已安装 ROS 2 Humble 的用户可在此终端中执行以下命令。若仅安装了基础版，下面的命令也会补齐可视化和启动组件。

~~~bash
source /opt/ros/humble/setup.bash
echo "$ROS_DISTRO"
sudo apt update
sudo apt install -y python3-colcon-common-extensions python3-numpy ros-humble-rviz2 ros-humble-ros2launch ros-humble-rclpy ros-humble-nav-msgs ros-humble-geometry-msgs ros-humble-std-msgs ros-humble-visualization-msgs
bash run.sh check
~~~

输出 PASS g1 和 PASS g2 表示真实 ROS 2 发布与订阅均通过。该检查在临时目录写入数据，无需桌面显示。脚本以普通用户运行，调用 colcon 构建本工作区并加载环境。若启用了 Anaconda，请先在系统终端退出相应环境，以免 Python 解释器与 ROS 2 不匹配。

## 两组可视化

~~~bash
bash run.sh g1
~~~

第一组在 30 m × 16 m 的场景中比较八邻域栅格 A* 与 Hybrid A*。橙色虚线为栅格 A*，青绿色虚线为传统 Hybrid A*，蓝色实线为改进 Hybrid A*。两种基线的原始路径与拟合后的轨迹分别保存，状态曲线对比三条满足运动约束的轨迹。车体矩形表示整车外廓，箭头由后轴中点指向车头。前轮以等效单轨转角示意。

按 Ctrl+C 停止第一组，等待终端返回后启动第二组。

~~~bash
bash run.sh g2
~~~

第二组采用改进 Hybrid A*，比较仅限制终点位置的橙色基线和同时限制位置、航向的蓝色轨迹。两车按各自规划时间同步播放，先到的一辆停在终点等待。轨迹重合时两车在俯视图中会相互遮挡。为便于观察，两种颜色的车体使用不同渲染高度。两辆车代表同一平台在两种条件下的独立仿真。场景使用固定的 map 坐标系，单位为米。

每次启动均调用搜索算法，节点等待车辆标记有订阅者后开始回放。默认按实际规划时间播放，最后一辆车停车后保留 3 秒再循环。下列命令按二倍速播放一次后停留，便于观察终端位姿。播放倍速不改变导出的轨迹时间。

~~~bash
bash run.sh g2 speed:=2.0 loop:=false
~~~

## 论文数据与复核

~~~bash
bash run.sh benchmark
~~~

同时计算两组五个搜索方案，先完整预热一次，再轮换次序重复完整规划计时 20 次，最后以 1 mm 步长独立复核轨迹。常规可视化仅计算一次。两种模式均输出结果，计时应以 benchmark 模式的统计量为准。默认写入 ~/land_air_results/ 下的 g1、g2 或 all 子目录，每次运行使用独立时间戳。命令行会打印实际路径。

| 结果文件 | 内容 |
|---|---|
| G1_grid.csv | 栅格折线路径，折点保留两侧航向 |
| G1_traditional.csv | 传统定曲率 Hybrid A* 原始路径，保留曲率跳变 |
| G1_grid_fit.csv | 栅格路径连续曲率拟合与速度规划 |
| G1_traditional_fit.csv | 传统 Hybrid A* 连续曲率拟合与速度规划 |
| G1_hybrid.csv | 改进 Hybrid A* 连续转向与速度规划结果 |
| fit_curvature.json | 两种基线拟合曲率节点 |
| g1_profiles.svg、g2_profiles.svg | 论文状态对比曲线矢量图 |
| G2_position.csv | 仅约束终点位置的停车轨迹 |
| G2_pose.csv | 指定 90° 航向的停车轨迹 |
| metrics.json | 路径长度、净距、终端误差、耗时分位数等 |
| timing_ms.csv | 各次搜索耗时，单位 ms |
| timing_full_ms.csv | 每次搜索、后处理和完整规划耗时，单位 ms |
| nodes.json、maps.json | 原始节点和两幅地图定义 |

参考数据为固定场景下的仿真结果。第一组原始搜索路径长度分别约 31.599 m、31.800 m 和 31.200 m。栅格航向突变 17 次；传统 Hybrid A* 曲率跳变 20 次，改进法为 0 次。传统法在该地图扩展 152 个节点，改进法扩展 482 个节点。两种基线使用相同的连续曲率拟合，自行搜索后处理，与改进法使用相同速度限值。三条可执行参考轨迹的行驶时间分别约 28.12 s、19.65 s 和 23.22 s。完整轨迹规划耗时与行驶时间分别统计。第二组长度分别为 19.80 m 和 21.00 m，末端航向分别为 7.50° 和 90.00°。规划耗时会随虚拟机环境变化。CSV 中 x_m 和 y_m 指后轴中点，yaw_deg 为航向角，clearance_m 为采样外廓净距，t_s 为参考轨迹行驶时间。速度单位为 m/s，加速度为 m/s²，曲率为 m⁻¹，前轮转角为度。栅格路径的折点没有可直接执行的转向过渡。RViz2 根据时间插值显示规划结果，验证对象为几何路径与参考轨迹。闭环跟踪误差、轮胎力与接触动力学须由相应控制或物理模型获得。

### 完整轨迹规划耗时

每次计时从调用搜索函数开始，包括启发代价场构建、节点扩展、路径回溯、必要的曲率拟合、路径离散重建、速度参数化以及输出参考轨迹的常规约束检查。额外的 1 mm 步长独立复核、原始路径统计、CSV/SVG 写盘和 ROS 2 发布均在计时范围外。三种算法均完整预热一次，再轮换执行次序，每次重新搜索并重新进行后处理。

metrics.json 的 median_ms 为搜索耗时中位数；postprocess_median_ms 为后处理耗时中位数；total_median_ms 为每次完整规划实测耗时的中位数，相应 q1_ms、q3_ms 字段为四分位数。完整耗时由单次实测得到，因此中位数可能与两个阶段中位数的和略有差异。timing_full_ms.csv 保存每次实测值。原 timing_ms.csv 继续保存搜索耗时。

以下为 Intel Core i7-14650HX、Windows、Python 3.12、NumPy BLAS 单线程、20 次重复的本次实测参考值。Ubuntu 或其他硬件的具体耗时以实测为准。

| 试验方案 | 搜索中位数 / ms | 后处理中位数 / ms | 完整规划中位数 / ms |
|---|---:|---:|---:|
| 栅格 A* | 39.21 | 116.80 | 156.88 |
| 传统 Hybrid A* | 21.73 | 73.88 | 96.61 |
| 改进 Hybrid A* | 24.92 | 5.92 | 30.78 |
| 改进法（仅位置） | 18.36 | 4.01 | 22.51 |
| 改进法（位置与航向） | 220.44 | 4.51 | 224.82 |

[本次完整计时逐次数据](docs/ground_timing_full_ms.csv) 和 [统计结果](docs/ground_timing_summary.json)。

## 标准 ROS 2 命令

若使用已有工作区，可单独复制 src/land_air_ground 到该工作区的 src 目录。以下命令与脚本的可视化功能对应。

~~~bash
source /opt/ros/humble/setup.bash
colcon build --packages-select land_air_ground
source install/setup.bash
ros2 launch land_air_ground ground.launch.py scenario:=g1
~~~

将 g1 改为 g2 可切换场景。附加 rviz:=false 时只启动节点。单独计算第一组并将计时次数改为 5 次，可执行下列命令。

~~~bash
ros2 run land_air_ground benchmark --scenario g1 --repeat 5
~~~

在另一个终端中可检查话题。

~~~bash
source /opt/ros/humble/setup.bash
ros2 topic list
ros2 topic echo /ground/metrics --qos-durability transient_local --once
~~~

| 话题 | 类型 | 内容 |
|---|---|---|
| /ground/map | nav_msgs/msg/OccupancyGrid | 原始障碍栅格，分辨率 0.20 m |
| /ground/baseline_path | nav_msgs/msg/Path | 橙色对照路径 |
| /ground/traditional_path | nav_msgs/msg/Path | G1 传统 Hybrid A* 原始路径 |
| /ground/grid_fitted_path | nav_msgs/msg/Path | G1 栅格 A* 拟合参考路径 |
| /ground/traditional_fitted_path | nav_msgs/msg/Path | G1 传统 Hybrid A* 拟合参考路径 |
| /ground/planned_path | nav_msgs/msg/Path | 蓝色改进 Hybrid A* 规划路径 |
| /ground/metrics | std_msgs/msg/String | JSON 指标 |
| /ground/scene | visualization_msgs/msg/MarkerArray | 障碍物、路径、标识 |
| /ground/vehicles | visualization_msgs/msg/MarkerArray | 20 Hz 参考位姿回放 |

地图、各 Path 及指标话题使用可靠、瞬态本地的服务质量设置，供后加入的订阅者读取。Path 消息为显示用几何采样，完整时间序列以 CSV 为准。两个 MarkerArray 使用可靠、易失的设置。地图和路径标记每秒重发。

## VMware 常见问题

- 启动 RViz2 出现黑屏或 OpenGL 报错时，可在当前终端尝试下方命令。它只对这一次启动生效。
- 若画面空白或只见网格，确认 Fixed Frame 为 map，使用 Add → By topic 添加 /ground/scene 和 /ground/vehicles 两个 MarkerArray。选择 TopDownOrtho 俯视视角，以鼠标滚轮缩放。
- 若要区分通信和渲染问题，先运行 bash run.sh check。若出现 Package not found，确认当前终端已加载工作区的 install/setup.bash。
- 参数与地图在 src/land_air_ground/land_air_ground/simulate.py。轴距 1.20 m、外廓 2.00 m × 1.10 m、等效前轮转角限值 30° 为论文仿真假设。复现实验使用固定工况，调整模型或地图后需重新核定运动原语、目标条件及自检期望值。

~~~bash
LIBGL_ALWAYS_SOFTWARE=1 bash run.sh g1
~~~


## 第3、4组空中轨迹规划

新增 `land_air_flight` 功能包（ROS 2 Humble）。两组共享三维体素地图，含 3D A* / 3D Lazy Theta* 对比、凸安全走廊、五次 Bézier 轨迹与飞行时间调整。

```bash
sudo apt install -y python3-numpy python3-pil ros-humble-rviz2
bash run_air.sh g3
bash run_air.sh g4
bash run_air.sh benchmark
```

完整说明见 [空中仿真 README](src/land_air_flight/README.md)。


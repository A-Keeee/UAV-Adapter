# Gazebo 单机无人机仿真与控制验证平台

本项目在 ROS 2 Humble、Gazebo Harmonic 和 PX4 SITL 中模拟无人机在未知环境中的自主飞行。**仓库和树林任务从冷启动到降落全程禁用 GPS**。FAST-LIO2 根据激光雷达和 IMU 估计运动，PX4 EKF2 融合后为建图、规划和 GanYu 控制器提供统一的本地状态。

[快速启动](#quick-start) · [首次构建](#setup) · [定位与排查](#localization) · [六组验收](#acceptance) · [键盘与 A* 演示](#legacy)

| 任务 | 场景 / 任务参数 | 飞行流程 | 规划与地图 |
|---|---|---|---|
| 仓库建图和巡飞 | `warehouse` / `explore` | 从空白地图探索，保存地图，巡检至少 4 个点，返航降落 | OctoMap、三维前沿探索、EGO-Swarm |
| 树林自主穿越 | `forest_long` / `forest` | 避障飞向 80 m 外的目标，悬停确认后就地降落 | EGO-Planner-v2、MINCO、滚动局部地图 |

两项任务都支持 **Livox MID-360、前向 Livox Avia 和旋转式 64 线 Ouster OS1-64**。仓库建图和巡飞共用同一会话的定位原点。当前验证范围限于仿真，不含飞行中切换 GPS、跨重启地图重定位或实机飞行。

**独立相机适配**　[RGB / RGBD 接入说明](uav_camera_adapter/README.md) 和 [外部配置模板](uav_camera_adapter/config/camera.yaml)。支持 USB3 Vision、GigE Vision、UVC、RTSP、GenTL、海康 MVS、RealSense、Orbbec 和外部 ROS 2 图像源。单独构建后使用 `./scripts/run_camera_adapter.sh --list` 枚举设备，`./scripts/run_camera_adapter.sh --view` 预览。仿真无需启动它。

<a id="quick-start"></a>

## 快速启动

已完成构建时，选择下面一组命令即可。第一次使用请先完成[环境准备与构建](#setup)。各终端使用相同的 `ROS_DOMAIN_ID`，并进入工作空间根目录。

```bash
cd /home/ake/SJTU/Adapter/gazebo_sim
```

**先运行终端 1**，等到输出 `verified; vehicle remains unarmed.`，保持场景运行，再执行终端 2。`--start` 会自动起飞、执行任务和降落。去掉它可以只查看感知与预览，不解锁。

### 仓库建图和巡飞

```bash
# 终端 1
./run_autonomy_scene.sh --world warehouse --lidar mid360
```

```bashgit
# 终端 2
./run_autonomy.sh --task explore --start --no-record
```

```bash
# 终端 3
./view_autonomy.sh
```

自动流程会自行选点并巡飞。若要提前结束探索，另开终端运行 `./run_map_patrol.sh`，也可通过 `--points /绝对路径/points.json` 指定至少 4 个局部 ENU 坐标点。任务会检查高度、间距、净空和可达性，详见[巡飞接口](docs/autonomy_interfaces.md)。

### 树林自主穿越

```bash
# 终端 1
./run_autonomy_scene.sh --world forest_long --lidar avia
```

```bash
# 终端 2
./run_autonomy.sh --task forest --start --no-record
```

```bash
# 终端 3
./view_autonomy.sh
```

默认目标为局部坐标 `[80, 0, 1.8]` m。可在任务命令中追加 `--goal 60 2 1.8` 自定义目标。修改目标后，结果应与默认 80 m 验收分开记录。

### 雷达、显示与退出

- **切换雷达**只需在终端 1 将 `--lidar` 改为 `mid360`、`avia` 或 `os1_64`。每次换任务或雷达都重新启动场景。加 `--headless` 可关闭 Gazebo 图形界面。
- **查看飞行**可在终端 3 运行 `./view_autonomy.sh`。RViz 显示点云、已测障碍、规划曲线、控制参考、实际轨迹及任务阶段。关闭窗口不会停止任务。见 [RViz 图层说明](uav_autonomy/README.md#rviz可视化)。
- **调速**可修改 [warehouse.yaml](uav_autonomy/config/warehouse.yaml) 或 [forest.yaml](uav_autonomy/config/forest.yaml) 的 `max_velocity`。两者当前上限均为 1.0 m/s，新任务读取配置，无需重新编译。观测、避障和制动会降低实际速度。
- **录包**在 `--start` 时默认开启。日常调试可在终端 2 追加 `--no-record`，仍保留任务日志和已启用的独立评分，但缺少正式验收所需的回放证据。
- **正常退出**时，等终端 2 输出 `Mission landed.`，再等评分、录包压缩和校验完成并打印 `Logs retained:`。最后在终端 1 按 `Ctrl+C` 关闭场景。中断任务会请求制动，不能将中断当作自动降落。

<a id="setup"></a>

## 环境准备与构建

需要已构建的 PX4 SITL、MicroXRCEAgent、ROS 2 Humble、Gazebo Harmonic、ROS/Gazebo 桥、Eigen3、PCL，以及支持 RGL 的 NVIDIA RTX 显卡和驱动。PX4 默认位于 `~/PX4-Autopilot`，可通过 `PX4_DIR` 指定。首次准备雷达扫描模式和独立评分环境需要网络。

```bash
cd /home/ake/SJTU/Adapter/gazebo_sim
./scripts/setup_autonomy_lidars.sh
./scripts/setup_autonomy_evaluation.sh
MAKEFLAGS=-j2 ./scripts/build_autonomy.sh
./scripts/build_ego_backends.sh all
```

已安装 RGL、评分环境及两个 EGO 后端时，仅修改主工程可运行 `MAKEFLAGS=-j2 ./scripts/build_autonomy.sh`。该命令只构建主工程。首次准备时还要等 `./scripts/build_ego_backends.sh all` 依次完成 EGO-Swarm 和 EGO-Planner-v2 两轮构建。

EGO 的构建目录按工作空间绝对路径区分。工程搬迁后，重新运行 `./scripts/build_ego_backends.sh all` 会为新路径创建缓存，后续可增量编译。启动脚本按任务加载 `~/.cache/gazebo_ego_swarm/install` 或 `~/.cache/gazebo_ego_v2/install`，无需手动加载两个后端。详见[环境与构建说明](uav_autonomy/README.md#1-环境与构建)。

**只检查传感器和定位**可单独执行下列命令。`--check` 会等待点云、PX4 里程计和 LIO 融合就绪，然后自动退出。正式飞行时请重新启动不带 `--check` 的场景。

```bash
./run_autonomy_scene.sh --world warehouse --lidar os1_64 --headless --check
```

<a id="localization"></a>

## 无 GPS 定位与排查

[场景脚本](scripts/autonomy_scene.py) 为每次运行生成独立的 X500 模型，移除 NavSat 传感器，并在 PX4 启动时设置 `EKF2_GPS_CTRL=0`、`EKF2_EV_CTRL=15` 和 `EKF2_HGT_REF=3`。Gazebo 真值只用于独立评分，不参与定位、建图或控制。

```text
/lidar/raw + /lio/imu
        ↓
FAST-LIO2 → /lio/odom → 坐标与时间转换
        ↓
/px4_1/fmu/in/vehicle_visual_odometry
        ↓
PX4 EKF2 融合状态
        ├── GanYu 控制器
        └── PX4 状态桥 → /autonomy/odom 和 TF → 建图、规划与任务执行
```

- [独立雷达适配包 uav_lidar_adapter](uav_lidar_adapter/README.md) 由自主场景自动启动。Gazebo 桥接到 `/lidar/input`，适配节点向规划发布标准 XYZ 点云 `/lidar/points`，向定位转发保留全部字段的 `/lidar/raw`。升级后运行 `MAKEFLAGS=-j2 ./scripts/build_autonomy.sh` 重新构建。
- [uav_lio](uav_lio) 使用 [FAST-LIO2 上游滤波器和 ikd-Tree](third_party/fast_lio2/README.md)，为 Gazebo RGL 瞬时点云适配了 ROS 2 输入、固定外参和点云匹配。当前不按点序虚构逐点时间。真实扫描雷达需要单独处理时间与运动畸变。
- 局部 `+X` 沿启动时的前方，`+Z` 向上。里程计桥将位姿和机体速度转换到 PX4 使用的坐标系，并用 DDS 时间偏移换算采样时刻。局部航向不代表地理北向。
- `--cloud-topic` 只替换导航使用的点云。外部 PointCloud2 需提供有效 XYZ、采样时间、TF 和测量原点，无需向规划器登记雷达型号或视场角。LIO 仍使用场景原始雷达和 IMU。见[外部点云接口](docs/autonomy_interfaces.md#外部-pointcloud2)。

### 运行时检查

在同一 ROS 域的新终端加载环境，按需检查下列话题。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 topic echo /lio/health --once
ros2 topic echo /lio/status --once
ros2 topic hz /lio/odom
```

| 现象 | 检查与处理 |
|---|---|
| 场景迟迟未就绪 | 查看 `log/autonomy_scene/latest/` 中的 `lidar_adapter.log`、`fast_lio.log`、`external.log` 和 `px4.log`。确认 `/clock`、`/lidar/points`、`/lio/imu` 在更新，`/lio/health` 进入 `ready`。 |
| 加载环境提示 `not found: .../local_setup.bash` | 在根目录执行 `find install -xtype l -ls` 检查失效链接。若指向旧工作空间，先备份对应包的安装目录，再从当前源码重建。用 `colcon list --names-only` 确认本项目包含哪些包。 |
| Avia 转向或靠近货架时反复观察 | `/lio/status` 提供匹配点数、残差和几何约束。树林扫描可能回扫，仓库可能转向寻找其他表面。未观测区域仍保持未知。 |
| 定位短时中断 | LIO 超过 0.25 s 未更新时，任务制动并丢弃过期输入。本地状态仍有效、无跳变，且 2.5 s 内重新获得至少 4 个连续有效样本并恢复融合后，任务才会检查新点云并尝试继续。 |
| 任务进入 `FAILED_HOVER` | 查看任务目录的 `result.json` 和 `events.jsonl`。定位跳变、飞行中原点重置或持续超时会中止任务，不能按成功降落计分。 |
| 提示已有控制会话 | 检查原任务或 GanYu 键盘会话是否仍在运行或整理录包。不要同时启动多套控制器。 |

### 日志与地图

单次任务默认写入 `log/autonomy/<时间>_<任务>_<进程号>/`，可用 `--output` 指定新的任务目录。场景日志单独保存在 `log/autonomy_scene/<会话>/`，具体路径见该次任务的 `run.json`。

| 文件 | 用途 |
|---|---|
| `run.json`、`configuration/` | 核对场景、软件指纹及本次参数 |
| `events.jsonl`、`result.json` | 查看任务阶段、制动、恢复事件和最终结果 |
| `warehouse.bt`、`patrol_points.json` | 查看仓库存图和巡检目标 |
| `evaluation/evaluation.json` | 核对真实间距、碰撞、控制跟踪误差、航点误差与存图覆盖率 |
| `evaluation/localization.json`、`fast_lio2.csv`、`ekf2.csv` | 查看独立评分器记录的两路定位误差与轨迹，三个文件均在 `evaluation/` 下 |
| `bag/`、`recording_finalization.json` | 核对录包压缩及回放校验结果 |

<a id="acceptance"></a>

## 无 GPS 六组验收

**2026-12-17 批次 `20261217_c` 按每个组合的最新尝试统计，6/6 通过。** 三款雷达各跑两项任务，初始航向均为 0°。共飞行 8 次，Avia 仓库组首次有两个巡检点超差，第二次因定位原点重置中止，第三次通过。期间改进了仓库观测逻辑，尚未用最终版本统一复跑六组，不能据此推算重复成功率。

| 任务 | 雷达 | FAST-LIO2 ATE（cm） | EKF2 ATE（cm） | EKF2 1 s RPE（cm） | 最小间距（m） | 存图覆盖率 |
|---|---|---:|---:|---:|---:|---:|
| 树林 | MID-360 | 1.22 | 1.21 | 0.16 | 1.543 | — |
| 树林 | Avia | 6.52 | 7.04 | 0.49 | 1.436 | — |
| 树林 | OS1-64 | 2.60 | 7.66 | 0.15 | 1.544 | — |
| 仓库 | MID-360 | 0.13 | 0.54 | 0.11 | 1.691 | 99.91% |
| 仓库 | Avia | 3.23 | 3.23 | 0.89 | 1.773 | 98.74% |
| 仓库 | OS1-64 | 0.61 | 0.70 | 0.10 | 1.940 | 97.25% |

ATE 为绝对轨迹误差，RPE 为相隔 1 秒的相对位姿误差。表中两者均取三维平移误差的均方根，仅在首个重叠位姿对齐。这两项用于分析定位精度，不单独设通过阈值。

[原任务评分标准](scripts/evaluation_phases.py) 要求航段最小间距 ≥ 0.65 m、跟踪 RMSE ≤ 0.15 m、每个目标的真值误差 ≤ 0.25 m，且完成任务并保持零障碍碰撞。仓库还需核实存图、覆盖率 ≥ 90% 和至少 4 个巡检点，树林需验证两类地图缓存容量固定。

- **任务结果**　树林三组均完成 80 m 穿越，仓库三组均完成存图、4 点巡飞和返航。六组均降落，无障碍碰撞。最大单次跟踪 RMSE 为 6.87 cm，最大航点误差为 14.24 cm。
- **融合证据**　PX4 ULog 中，解锁期间共 3,402 个估计器状态样本均显示外部水平位置、高度、速度和航向同时融合，GNSS 融合标志始终为零。
- **复核资料**　[逐组记录、版本与统计口径](docs/fast_lio2.md#2026-12-17-基础验收结果)。本地批次汇总位于 `log/lio_acceptance/20261217_c/lio_summary.json`，原始录包和日志随本机工作空间保存。

<details>
<summary>展开查看六组轨迹和三维定位误差曲线</summary>

![三款雷达在树林和仓库的平面轨迹及三维定位误差](docs/fast_lio2_results.png)

</details>

### 运行新批次

先退出已有仿真和控制会话。独立评分环境由前面的准备脚本创建。运行验收的 Python 还需能导入 `pyulog`、NumPy 和 SciPy，绘图需要 Matplotlib。脚本会依次启动六个场景并自动执行飞行，建议预留充足的录包与压缩空间。上述 8 次尝试的批次目录约占 20 GB。

```bash
batch="$PWD/log/lio_acceptance/$(date +%Y%m%d_%H%M%S)"
python3 scripts/run_lio_acceptance.py --output "$batch"
```

在同一终端按需使用下列命令。重新打开终端后，先将 `batch` 设为已有批次的路径。重试会保留前一次记录。

```bash
# 只补跑缺失的组合
python3 scripts/run_lio_acceptance.py --output "$batch" --resume

# 补跑缺失组合，并重试未通过的组合
python3 scripts/run_lio_acceptance.py --output "$batch" --retry-failed

# 仅复核已有记录并绘图，不启动飞机
python3 scripts/run_lio_acceptance.py --output "$batch" --report-only
python3 scripts/plot_lio_acceptance.py "$batch"
```

以批次根目录的 **`lio_summary.json`** 判定六组结果。每个组合下的 `lio_evidence.json` 记录模型、PX4 参数、融合样本和定位指标，`mission/` 保存任务产物。`verified_summary.json` 沿用通用 18 组矩阵口径。

<details>
<summary>历史验收与原定位方式（30/30）</summary>

旧批次 `20261116_040954_1261551_scoring_lifecycle` 使用原 PX4 仿真定位，包含 0°、+45°、−45° 三种初始航向下的 18 组正常飞行、4 类物理故障、接口及录包检查。历史记录为 30/30，验收范围与本次无 GPS 六组不同。旧队列入口为 `./run_acceptance.sh status`，流程见[手动验收指南](docs/manual_acceptance.md)和[历史修复记录](docs/acceptance_history.md)。

</details>

<a id="legacy"></a>

## 键盘与 A* 独立演示

下面的命令使用 `run_obstacle_scene.sh` 和原有定位配置，适合手动控制、相机显示及给定航点的避障演示。运行前请关闭自主任务和对应场景。三雷达无 GPS 任务请使用上方的[快速启动](#quick-start)。

### 演示环境准备

在项目根目录执行以下命令。演示使用独立的编译脚本。

```bash
./scripts/build_planner.sh
source install/setup.bash
```

只运行旧版 MID-360 演示时，可通过 `./scripts/setup_mid360_sim.sh` 准备 RGL。上方三雷达安装脚本已包含此步骤。详见[可视化功能包说明](uav_sim_visualization/README.md)。

### 航点规划与避障演示

Walls 场景使用静态碰撞地图进行三维 A* 规划，由七次 B 样条生成轨迹，GanYu 负责跟踪。启用 `--mid360` 后可通过实时点云检测未知障碍物并重规划。

两个终端分别运行：

```bash
# 终端 1：等待 READY
./run_obstacle_scene.sh
```

```bash
# 终端 2：自动起飞、绕墙、依次到达路点、降落
./run_ganyu_planner.sh --start --rviz
```

不加 `--start` 只显示规划，不解锁。MID-360 机型两条启动命令都加 `--mid360`。
RViz 用橙色显示 A* 、青色显示 B 样条、绿色显示实际飞行轨迹，并显示墙体与安全膨胀区域。
默认路点要求绕过两面墙；修改 [waypoints.yaml](uav_path_planner/config/waypoints.yaml) 可指定自己的 ENU 路点。
`Ctrl+C` 会先请求降落再退出。不要同时运行键盘控制入口。
详细原理、约束、日志与话题见 [规划包说明](uav_path_planner/README.md)。

考察未知障碍物触发避障与重规划时，使用以下两条命令：

```bash
# 终端 1，等待 READY
./run_obstacle_scene.sh --mid360 --unknown-obstacles
# 终端 2
./run_ganyu_planner.sh --mid360 --start --rviz
```

三个航段开始跟踪后各生成一根橙红色障碍柱，位置分别为 ENU `(1.33,1.77)`、
`(1.77,9.33)`、`(8,5.5)`，尺寸均为 `0.6×0.6×5 m`，落在原全局规划路线中。
障碍物只通过 Gazebo 服务生成，不写入全局地图，规划器通过 MID-360 点云发现并绕行。
结果保存在 `log/obstacle_scene/latest/unknown_obstacles.json`。

<a id="ganyu-quickstart"></a>

### 键盘演示的仿真环境

在终端 1 启动相机与 MID-360 模型。

```bash
./run_obstacle_scene.sh --mid360
```

等待 `READY` 后保持终端运行。脚本已启动 Gazebo、PX4、Agent、时钟及传感器桥接，
此时飞机未解锁。PX4 命名空间为 `/px4_1`，目标系统 ID 为 `2`。

只使用原相机模型时，将上面的命令替换为：

```bash
./run_obstacle_scene.sh
```

需要无界面运行时追加 `--headless`。两种模型的控制器质量参数不同，见下文。

<a id="manual-start"></a>

### 手动启动 GanYu、键盘和 RViz2

**下面每个新终端都先加载环境：**

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
```

使用下列手动方式时，不要再同时运行 `run_ganyu_keyboard.sh`，同一架飞机只启动一套控制器和键盘。

<a id="ganyu-controller"></a>

#### 1. GanYu 控制器

终端 2：针对相机 + MID-360 模型启动控制节点：

```bash
ros2 run uav_ganyu_control ganyu_controller --ros-args \
  -p px4_namespace:=/px4_1 -p target_system:=2 \
  -p mass:=2.390307692307692
```

节点读取 PX4 里程计，运行 GanYu 位置闭环，向 PX4 发布角速度与推力设定值。
启动节点不会自动解锁，需等待键盘指令。

若终端 1 使用原相机模型，将 `mass` 改为 `2.125307692307692`。
可在同一命令末尾追加 `-p takeoff_height:=2.0 -p keyboard_step:=0.1`，
分别设置起飞高度（m）与单次移动步长（m）；默认值为 1.5 和 0.25。

#### 2. 键盘客户端

终端 3：

```bash
ros2 run uav_ganyu_control ganyu_keyboard
```

保持键盘终端获得焦点，显示“就绪”后按 `t`，无需回车。
客户端默认提供本机仿真地面站心跳；使用外部地面站时，可替换为：

```bash
ros2 run uav_ganyu_control ganyu_keyboard --external-gcs
```

<a id="ganyu-keys"></a>

默认按键：

- `t`：起飞至相对高度 1.5 m。
- `w / s`：北 / 南；`a / d`：西 / 东，每次调整目标 0.25 m。
- `e / q`：上升 / 下降，每次调整目标 0.25 m。
- `空格`：将当前位置设为悬停目标，并平滑制动。
- `l`：请求降落，落地上锁后保留键盘会话。
- `x` / `Ctrl+C`：请求降落，确认未解锁后退出键盘。

方向使用固定世界坐标，不随机头转动。松开按键后保持最后目标；
水平目标范围为起飞点各方向 ±3 m，高度范围为 0.5～3 m。键盘模式没有自动避障；
自动航点避障使用上面的规划入口。

<a id="rviz-sensors"></a>

#### 3. RViz2 相机与点云显示

终端 4：

```bash
ros2 launch uav_sim_visualization sensors.launch.py
```

该命令启动可视化 TF 节点和 RViz2，加载图像与点云显示配置：

- 相机图像：`/camera/image`；相机内参：`/camera/camera_info`。
- 雷达点云：`/lidar/points`，仅 `--mid360` 场景提供。
- 固定坐标系：`odom`；TF 链为 `odom → base_link → mid360_link`。
- 图像、点云订阅使用 Best Effort，显示节点使用仿真时间。

只需要 TF、不打开 RViz2 时，将上述命令替换为：

```bash
ros2 run uav_sim_visualization sensor_frames --ros-args \
  -p use_sim_time:=true -p px4_namespace:=/px4_1
```

TF 节点仅用于显示，不发送飞行控制指令。修改布局可编辑
[sensors.rviz](uav_sim_visualization/config/sensors.rviz)。

<a id="ganyu-topics"></a>

### 键盘演示话题与检查

- `/ganyu/status`：控制阶段、就绪状态、位置和目标，JSON 格式。
- `/ganyu/control_debug`：推力、角速度、参考轨迹及反馈调试数据。
- `/px4_1/fmu/out/vehicle_odometry`：PX4 位置、速度和姿态反馈。
- `/px4_1/fmu/out/vehicle_status_v1`：解锁及飞行模式状态。
- `/clock`：仿真时钟。

加载环境后，可在另一个终端查看：

```bash
ros2 node list
ros2 topic echo /ganyu/status --once
ros2 topic echo /px4_1/fmu/out/vehicle_odometry \
  px4_msgs/msg/VehicleOdometry --qos-reliability best_effort --once
ros2 topic hz /camera/image
ros2 topic hz /lidar/points
```

在旧版演示中，最后一条仅用于带 `--mid360` 的场景。没有图像或点云时，先确认场景已输出 `READY`；
RViz2 提示缺少 TF 时，确认显示节点、PX4 里程计和 `/clock` 正在发布。
场景日志保存在 `log/obstacle_scene/latest/`，手动启动的 ROS 节点日志显示在各自终端。

<a id="ganyu-land-policy"></a>

### 键盘演示退出顺序

1. 在键盘终端按 `x` 或 `Ctrl+C`，等待落地上锁并退出键盘。
2. 确认 `IDLE` 且未解锁后，在控制器终端按 `Ctrl+C`。
3. 结束 RViz2，最后在场景终端按 `Ctrl+C` 关闭本轮仿真。

手动启动时，退出键盘不会自动结束另一个终端中的控制器。
当前 GanYu 的附加自动降落条件已删除，主动降落由键盘请求；PX4 自身保护按原配置执行。

## 更多文档

- [无 GPS 定位实现、故障处理与验收](docs/fast_lio2.md)
- [未知环境任务及高级配置](uav_autonomy/README.md)
- [点云、坐标系与控制接口](docs/autonomy_interfaces.md)
- [自主任务实施记录](docs/autonomy_implementation.md)

- [GanYu 输入输出、参数与验证记录](uav_ganyu_control/README.md)
- [A* + B 样条航点规划](uav_path_planner/README.md)
- [相机与 MID-360 可视化](uav_sim_visualization/README.md)
- [无人机模型](assets/gazebo_models/x500_mid360/README.md)
- [Walls 障碍场景](assets/gazebo_world/README.md)
- [保留的上游实验流程](docs/legacy_upstream_workflows.md)

# Gazebo 单机无人机仿真与控制验证平台

本项目在 ROS 2 Humble、Gazebo Harmonic 和 PX4 SITL 中模拟无人机在未知环境中的自主飞行。**仓库和树林任务从冷启动到降落全程禁用 GPS**。FAST-LIO2 根据激光雷达和 IMU 估计运动，PX4 EKF2 融合后为建图、规划和 GanYu 控制器提供统一的本地状态。

[快速启动](#quick-start) · [首次构建](#setup) · [传感器准备](#sensors) · [接入新雷达](#lidar) · [接入新相机](#camera)

| 任务 | 场景 / 任务参数 | 飞行流程 | 规划与地图 |
|---|---|---|---|
| 仓库建图和巡飞 | `warehouse` / `explore` | 从空白地图探索，保存地图，巡检至少 4 个点，返航降落 | OctoMap、三维前沿探索、EGO-Swarm |
| 树林自主穿越 | `forest_long` / `forest` | 避障飞向 80 m 外的目标，悬停确认后就地降落 | EGO-Planner-v2、MINCO、滚动局部地图 |

两项任务都支持 **Livox MID-360、前向 Livox Avia 和旋转式 64 线 Ouster OS1-64**。仓库建图和巡飞共用同一会话的定位原点。当前验证范围限于仿真，不含飞行中切换 GPS、跨重启地图重定位或实机飞行。

实物设备可独立使用[雷达适配器](uav_lidar_adapter/README.md)和[相机适配器](uav_camera_adapter/README.md)。首次接入请从[新传感器接入与配置](#sensors)开始。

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

<a id="sensors"></a>

## 新传感器接入与配置

实物接入可以单独运行，无需启动 Gazebo、PX4 或自主任务。仿真的 `--lidar` 选择场景中的雷达模型，场景不会读取下方的实物配置。调试实物时请关闭发布同名话题的仿真或旧适配器。

### 首次准备

在 ROS 2 Humble 环境中按需构建。已构建主工程可跳过雷达构建。相机若使用已有 ROS 图像源，可跳过采集库安装。仅用 Aravis 或 V4L2 时可去掉 `--gentl --rgbd`。

```bash
source /opt/ros/humble/setup.bash

# 雷达
colcon build --base-paths uav_lidar_adapter --symlink-install \
  --build-base "$HOME/.cache/gazebo_sim_autonomy/build_lio"

# 相机
./scripts/setup_camera_sources.sh --gentl --rgbd
./scripts/build_camera_adapter.sh
```

首次使用时将[雷达模板](uav_lidar_adapter/config/lidar.yaml)和[相机模板](uav_camera_adapter/config/camera.yaml)复制到用户目录。`cp -n` 保留已有文件。之后只改用户目录中的 YAML，保存后重启对应适配器即可，无需重新编译。

```bash
mkdir -p ~/uav_config
cp -n uav_lidar_adapter/config/lidar.yaml ~/uav_config/lidar.yaml
cp -n uav_camera_adapter/config/camera.yaml ~/uav_config/camera.yaml
```

每个运行或检查终端先加载工作空间。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
```

<a id="lidar"></a>

### 接入新雷达

**1. 确认厂商驱动输出。** 先在厂商驱动中配置设备地址、连接方式和输出模式，启动驱动。以下用 `/vendor/points` 举例，请换成实际话题。

```bash
ros2 topic list -t
ros2 topic info /vendor/points -v
ros2 topic echo /vendor/points --once --field header
ros2 topic echo /vendor/points --once --field fields
ros2 topic hz /vendor/points
```

记录帧名、字段、QoS 和频率。输入须为 `sensor_msgs/msg/PointCloud2`，包含以米为单位的标量 `x`、`y`、`z`，类型为 FLOAT32 或 FLOAT64。私有消息或其他单位需在上游转换。用已知距离的物体复核尺度和坐标轴方向。

**2. 编辑 `~/uav_config/lidar.yaml`。** 假设驱动发布 10 Hz 点云，消息的 `header.frame_id` 为 `front_lidar`。将以下字段合并到模板同名分组，保留其余字段。

```yaml
adapter:
  input: /vendor/points
  points: /lidar/points
  raw: /lidar/raw
  reliable_input: false
cloud:
  frame_id: front_lidar
  rate_hz: 10.0
health:
  timeout_s: 1.0
  min_hz: 8.0
```

- 三个话题名须互异。驱动已发布 `/lidar/points` 时，先重映射驱动输出。`reliable_input: false` 兼容 Best Effort 和 Reliable。
- `device` 记录型号、序列号和驱动版本。填入 `cloud.frame_id` 后，适配器会丢弃帧名不符的消息。`timeout_s` 应大于正常帧间隔。
- 需要机体坐标变换时，将真实发射原点帧填入 `navigation.origin_frame`。已有节点发布该变换时设 `static_tf.base: external`。由适配器发布时设为 `publish`，在 `navigation.base_T_origin` 填写原点在机体系中的位置 `translation_m`（米）和将原点系旋转到机体系的单位四元数 `quaternion_xyzw`。每条 TF 只保留一个发布者。

**3. 检查配置并启动。** 第一条命令只检查配置，检查通过后再执行第二条。

```bash
ros2 run uav_lidar_adapter lidar_profile ~/uav_config/lidar.yaml
ros2 run uav_lidar_adapter lidar_profile ~/uav_config/lidar.yaml --run
```

另开终端检查输出。连续监测命令按 `Ctrl+C` 结束后再运行下一条。

```bash
ros2 topic echo /lidar/health --once
ros2 topic echo /lidar/raw --once --field fields
ros2 topic hz /lidar/points
```

`/lidar/points` 输出过滤后的 FLOAT32 XYZ，`/lidar/raw` 保留原始字段和逐点时间。两路均保留输入时间戳和帧名。确认频率接近驱动输出、健康状态正常，再在 RViz 中将 Fixed Frame 设为点云帧，添加 PointCloud2 查看 `/lidar/points`。

当前 `uav_lio` 只处理仿真瞬时快照。真实滚动扫描还需逐点时间处理、IMU 同步和外参验证。请保留逐点时间字段，按[雷达准入流程](uav_lidar_adapter/ADMISSION.md)分别验证点云、导航和定位。

<a id="camera"></a>

### 接入新相机

**1. 选择采集方式。** 直连设备先关闭占用相机的程序，运行 `./scripts/run_camera_adapter.sh --list` 查看设备和支持的格式。在 `~/uav_config/camera.yaml` 顶层设置 `active`，再修改 `profiles` 下同名预设。由适配器启动采集时保持 `start_driver: true`。

| 设备或来源 | `active` | 重点配置 |
|---|---|---|
| 单台直连相机 | `auto` | 先试自动识别，多台设备时显式选择预设和设备 |
| USB 摄像头 | `uvc` | 在 `parameters` 填 `device`、`fourcc`、`width`、`height`、`fps`，优先使用稳定的 `/dev/v4l/by-id/…` 路径 |
| USB3 Vision / GigE Vision | `industrial` | 按枚举结果填 `serial` 或 `device`，核对 `formats` 和曝光等 `features` |
| RTSP 网络流 | `network` | 在启动终端设置环境变量 `UAV_CAMERA_RTSP_URL`，避免将密码写入仓库 |
| GenTL / 海康 MVS | `gentl` / `hik` | 前者填 `parameters.cti`，后者需安装 MVS SDK 并用 `./scripts/build_camera_adapter.sh --hik` 构建驱动 |
| RealSense D435i / Orbbec Gemini 335 系列 | `d435i` / `gemini335` | 核对彩色和深度话题、光学帧、深度尺度及配准模式。厂商驱动已运行时设 `start_driver: false` |

**2. 接入已有 ROS 2 图像源。** 如新型号已有驱动，用 `ros2 topic list -t` 找到图像和标定话题，用 `ros2 topic echo /vendor/image_raw --once --field header` 核对光学帧。输入应为 `sensor_msgs/msg/Image`，压缩图像需先解码。将下面的顶层选项改到模板中，再把 `front_rgb` 加到已有的 `profiles` 下，替换示例话题和帧名。不要重复创建 `profiles` 键。

```yaml
active: front_rgb
start_driver: false
profiles:
  front_rgb:
    mode: rgb
    driver: external
    parameters: {}
    color:
      topic: /vendor/image_raw
      frame: front_optical_frame
      size: null
      info_topic: /vendor/camera_info
      k: null
      model: plumb_bob
      d: null
    mount:
      mode: external
      parent: base_link
      child: front_optical_frame
```

**3. 核对标定与深度。**

- `color.size` 填 `[宽, 高]` 或用 `null` 接受实际尺寸。`info_topic` 指向同尺寸、同光学帧的 CameraInfo。手填内参时将它设为 `null`，填写 `size`、按行展开的 `k`、畸变模型 `model` 和系数 `d`。缺少标定时仅用于预览。
- 示例由外部节点提供安装 TF。若适配器负责发布，将 `mount.mode` 改为 `publish`，在 `mount` 下填写实测的 `translation_m` 和 `quaternion_xyzw`，方向为子帧到父帧。
- 外部 RGBD 驱动可复制 `d435i` 预设，改用 `driver: external` 和 `start_driver: false`。核对 `depth.topic`、`depth.frame` 和配对容差 `sync_ms`。仅当驱动已将深度对齐到彩色图时设 `depth.aligned: true`。`16UC1` 的 `depth.scale_m` 为每单位对应的米数，`32FC1` 按米读取。

**4. 检查配置并预览。** 第一条命令不会打开设备。无图形界面或只需发布时去掉 `--view`。

```bash
ros2 run uav_camera_adapter camera_profile ~/uav_config/camera.yaml
./scripts/run_camera_adapter.sh --view
```

另开终端按默认 `output: /uav/camera` 检查。确认画面方向、帧率和标定与实际设备一致。RGBD 还需用已知距离核对深度尺度，并查看健康消息中的配对时差和有效深度比例。

```bash
ros2 topic echo /uav/camera/health --once
ros2 topic echo /uav/camera/color/camera_info --once
ros2 topic hz /uav/camera/color/image
# 仅 RGBD
ros2 topic hz /uav/camera/depth/image
```

彩色输出为 `bgr8`，深度输出为米制 `32FC1`。现有视觉节点需显式订阅或重映射到这些话题。更多参数见[相机适配说明](uav_camera_adapter/README.md)和[相机准入流程](uav_camera_adapter/ADMISSION.md)。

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

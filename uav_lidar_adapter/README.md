# uav_lidar_adapter

[雷达准入流程](ADMISSION.md) · [外部 YAML 模板](config/lidar.yaml)

独立 ROS 2 Humble 包，提供 `lidar_adapter` 节点和共享 C++ 头文件
[`uav_lidar_adapter/cloud.hpp`](include/uav_lidar_adapter/cloud.hpp)。使用 ROS 2、Eigen 和 PyYAML，
无需启动 Gazebo、PX4 或自主任务。

| PointCloud2 话题 | 方向 | 用途 |
|---|---|---|
| `/lidar/input` | 输入 | 米制 XYZ，默认 SensorDataQoS，设置 `reliable_input:=true` 可要求 Reliable |
| `/lidar/points` | 输出 | Reliable，紧凑 FLOAT32 XYZ，过滤非有限值和超出 FLOAT32 范围的点 |
| `/lidar/raw` | 输出 | Reliable，通过布局检查的原始消息，保留所有字段、组织结构、无效点与逐点时间 |

两路都保留采样时间戳和 frame_id。节点不改变坐标系、单位或时间基准。
XYZ 支持乱序标量 FLOAT32/FLOAT64、大小端与行填充。缺失 frame_id、非空点云的
XYZ 布局无效、数据越界或超过 400 万点 / 256 MiB 时两路均拒绝。
无有效点时规划话题输出空点云。任务侧的点数和有效率统计对应转换后的输入。

## 换雷达时使用 YAML 入口

先启动能输出米制 PointCloud2 的厂商驱动。首次配置可复制模板，已有文件只需编辑。每次换型后停止原适配节点，修改 YAML 并重新启动，无需重编译。

```bash
cd /home/ake/SJTU/Adapter/gazebo_sim
source /opt/ros/humble/setup.bash
source install/setup.bash
mkdir -p "$HOME/uav_config"
cp -n uav_lidar_adapter/config/lidar.yaml "$HOME/uav_config/lidar.yaml"
ros2 run uav_lidar_adapter lidar_profile "$HOME/uav_config/lidar.yaml" --run
```

另一个终端运行 `ros2 topic echo /lidar/health`。静态 TF、故障状态和换型步骤见[准入流程](ADMISSION.md)。
直接运行 lidar_adapter 只做点云转换。Gazebo 沿用直接启动方式和场景自带的 TF，不加载实物 YAML。

## 独立运行

在主工程中执行 `MAKEFLAGS=-j2 ./scripts/build_autonomy.sh` 会自动构建本包。
若仅需本包，可在新的工作空间将该目录放入 src，执行
`source /opt/ros/humble/setup.bash && colcon build --packages-select uav_lidar_adapter`。

在已构建的工作空间根目录，确认驱动发布的是 PointCloud2 后执行

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run uav_lidar_adapter lidar_adapter --ros-args -r /lidar/input:=/livox/lidar
```

在另一终端加载相同环境，使用 `ros2 topic hz /lidar/points` 和
`ros2 topic info /lidar/raw -v` 检查输出。驱动使用私有消息时，需要先在驱动端转换。
三个话题名必须互异。请避免同时启动其他发布相同输出的适配器或仿真场景。

## 自主仿真

`run_autonomy_scene.sh` 自动启动本节点，桥接输入使用 Reliable。
场景将 FAST-LIO2 的订阅重映射到 `/lidar/raw`，规划沿用 `/lidar/points`。
当前 uav_lio 仅处理瞬时 RGL 快照，带逐点时间的真实扫描仍需专门的定位前处理。
不要通过删除时间字段绕过该限制。IMU 仍由原桥接路径提供。
`run_autonomy.sh --cloud-topic` 可覆盖规划输入，直接使用自定义话题时会绕过该节点。

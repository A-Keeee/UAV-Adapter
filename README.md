# 三雷达仿真源码与通用点云接入

包内包含 `gazebo_sim` 原来的 MID-360、Livox Avia 和 Ouster OS1-64 仿真适配，以及可独立构建的 ROS 2 点云适配节点和 RViz 配置。

- [src/lidar_pointcloud_adapter](src/lidar_pointcloud_adapter/) 是独立 ROS 2 包。雷达驱动的点云经适配节点统一发布到 `/lidar/points`，RViz 直接订阅该话题。
- [gazebo_sim_reference](gazebo_sim_reference/) 保留原项目的三款 Gazebo 模型、RGL 扫描资源安装脚本和 ROS 2 桥接代码。原项目内也使用 `/lidar/points`。

## 编译

使用 Ubuntu 22.04 和 ROS 2 Humble。在解压后的目录运行：

```bash
source /opt/ros/humble/setup.bash
# 已配置 rosdep 时，可在缺少依赖的电脑上先执行下一行。
# rosdep install --from-paths src --ignore-src --rosdistro humble -r -y
colcon build --packages-select lidar_pointcloud_adapter
source install/local_setup.bash
```

适配节点独立运行，使用新雷达时无需启动 Gazebo 或 PX4。新开的终端需要加载 ROS 2 和本包的环境。

## 接入新雷达并在 RViz 查看

1. 启动该雷达的 ROS 2 驱动。下面用 `/vendor/points` 举例，替换成驱动实际输出的话题。驱动需发布带米制 `x/y/z` 的 `sensor_msgs/msg/PointCloud2`。
2. 确认数据类型和点云的坐标系名称：

   ```bash
   ros2 topic type /vendor/points
   ros2 topic echo /vendor/points --field header --once --qos-reliability best_effort
   ```

3. 把下一条里的 `/vendor/points` 和 `lidar_link` 分别换成驱动话题和上一步显示的 `header.frame_id`：

   ```bash
   ros2 launch lidar_pointcloud_adapter adapter.launch.py \
     input_topic:=/vendor/points fixed_frame:=lidar_link
   ```

   RViz 会自动订阅 `/lidar/points`。固定坐标系与点云 frame 一致时，可直接查看传感器坐标下的点云。查看 `base_link`、`odom` 等坐标系时，把 `fixed_frame` 设为相应名称，并由驱动或设备配置发布对应 TF。两台机器之间使用时，驱动、适配节点和 RViz 应处于同一 ROS 域并可相互发现。

统一输出为一行紧凑的 `PointCloud2`，字段为 FLOAT32 `x/y/z`，坐标单位为米。节点兼容乱序字段、混合 FLOAT32/FLOAT64、大小端和行填充，过滤无效坐标，原样保留采样时间和 `frame_id`。输出只包含 XYZ。若厂商驱动只有私有消息或原始数据包，先在驱动侧启用或实现 `PointCloud2` 输出。

已有 `/lidar/points` 的驱动可以直接开启 RViz，用 `relay:=false` 跳过转换节点。只发布点云时可用 `rviz:=false`，在另一台机器单独启动查看。

## 无雷达演示

在两个已加载本包环境的终端分别运行：

```bash
ros2 run lidar_pointcloud_adapter demo_cloud
```

```bash
ros2 launch lidar_pointcloud_adapter adapter.launch.py \
  input_topic:=/demo/points fixed_frame:=demo_lidar
```

演示会把生成的点云经适配节点发布到 `/lidar/points`，在 RViz 中显示。

## 查看原来的三款仿真雷达

在完整的原 `gazebo_sim` 工作区启动场景。下面以 MID-360 为例：

```bash
./run_autonomy_scene.sh --world warehouse --lidar mid360 --headless
```

然后在已加载本包环境的终端打开 RViz，订阅原场景发布的点云：

```bash
ros2 launch lidar_pointcloud_adapter adapter.launch.py \
  relay:=false fixed_frame:=mid360_link use_sim_time:=true
```

- Livox Avia 用 `--lidar avia`，对应 `fixed_frame:=avia_link`。
- Ouster OS1-64 用 `--lidar os1_64`，对应 `fixed_frame:=os1_64_link`。

场景入口只启动仿真和点云桥接。这份包保留相关源码，场景本身依赖完整 `gazebo_sim`、Gazebo Harmonic、PX4 SITL 及 RGL 资源。

需要把新雷达的输出交给原自主飞行任务时，原任务仍需采样时刻可查询的雷达到机体 TF、真实测量原点，以及与点云同步的 PX4 状态。单独在 RViz 看点云只需驱动、适配节点和 RViz。

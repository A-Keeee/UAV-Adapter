# Gazebo 三款激光雷达适配

这份源码包来自 `gazebo_sim`，供查看 MID-360、Livox Avia 和 Ouster OS1-64 在 X500 仿真中的接入方式。源码基于提交 `b758b11`。

## 阅读顺序

1. [Gazebo 模型](assets/gazebo_models/)中，`x500_mid360`、`x500_avia`、`x500_os1_64` 各有自己的 `model.sdf`，可看安装位姿、点云话题和 RGL 扫描预设。
2. [场景脚本](scripts/autonomy_scene.py)中的 `PAYLOADS` 将 `--lidar` 映射到整机质量、雷达安装位置和扫描文件。脚本启动安装 TF，并把 Gazebo 的 `/<型号>/points` 桥接为 ROS 2 的 `/lidar/points`，消息类型为 `sensor_msgs/msg/PointCloud2`。扫描资源由[安装脚本](scripts/setup_autonomy_lidars.sh)获取。
3. [自主任务点云接收片段](docs/autonomy_node_lidar.md)按点云采样时间查询坐标变换并调用 [cloud.hpp](uav_autonomy/include/uav_autonomy/cloud.hpp) 中的 `visitXYZ`。解析器按字段名读取米制 XYZ，兼容 FLOAT32/FLOAT64、大小端和行填充。

## 接入其他雷达

在完整项目中通过 `run_autonomy.sh --cloud-topic` 指定输入。点云需提供米制 XYZ、真实采样时间和正确的 `frame_id`，并与 PX4 状态使用同一时间基准。节点在采样时刻查询 TF。点云已经转换到世界坐标时，用 `--sensor-origin-frame` 指定真实的雷达测量原点。基础接入无需填写扫描线数、视场角或量程，也无需 `intensity`、`ring` 和逐点时间字段。

## 在完整项目中验证

这份包供阅读源码。运行依赖完整 `gazebo_sim` 工作区、ROS 2 Humble、Gazebo Harmonic、PX4 SITL 和 RGL 扫描资源。环境配置好后，可在完整项目根目录检查 OS1-64 的点云与 PX4 里程计。将参数换成 `mid360` 或 `avia` 可检查另外两款。

```bash
./run_autonomy_scene.sh --world warehouse --lidar os1_64 --headless --check
```

`--check` 在检查完成后退出，全程保持未解锁。三款的验证范围为仿真。

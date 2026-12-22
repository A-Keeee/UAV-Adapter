# Gazebo 全程无 GPS 自主任务

适用于当前工作空间的 `run_autonomy_scene.sh` 和 `run_autonomy.sh`。三款雷达共用一条定位链。每组从无 GPS 冷启动开始，到完成任务并落地结束。仓库在同一场景和同一定位原点下建图、存图、巡飞、返航。树林只保留局部地图。本次没有 GPS 中途切换、跨重启重定位或实机验证。原键盘、A* 和其他独立演示入口保持原样。

## 启动

在 `/home/ake/SJTU/Adapter/gazebo_sim` 运行。沿用 [原有仿真依赖和 EGO 后端](../uav_autonomy/README.md#1-环境与构建)，增加 Eigen3、PCL、Python 的 pyulog、NumPy、SciPy。画图需 Matplotlib。首次使用按任务 README 准备 RGL、评分环境、主工程和两个 EGO 后端。已有后端时，升级后重建主工程即可。

```bash
cd /home/ake/SJTU/Adapter/gazebo_sim
MAKEFLAGS=-j2 ./scripts/build_autonomy.sh
python3 -c 'import pyulog, numpy, scipy'
```

每次选择一行，分别在工作空间的两个终端执行。场景端出现 `verified; vehicle remains unarmed.` 后再启动任务。场景初始化期间保持静止。运行 `./view_autonomy.sh` 可以查看地图、轨迹和任务阶段。

| 任务 | 终端 1 | 终端 2 |
|---|---|---|
| 树林 80 m | `./run_autonomy_scene.sh --world forest_long --lidar avia` | `./run_autonomy.sh --task forest --start` |
| 仓库探索和巡飞 | `./run_autonomy_scene.sh --world warehouse --lidar mid360` | `./run_autonomy.sh --task explore --start` |

将场景端雷达名换成 `mid360`、`avia` 或 `os1_64` 即可。沿用 `./run_map_patrol.sh` 向正在运行的仓库任务发出巡检请求。自动流程无需手动触发。任务结束后等待录包压缩校验完成，退出场景，再开始下一次。调试可加 `--no-record`，正式验收保留录包。

## 定位输入与输出

```text
RGL → /lidar/input → uav_lidar_adapter → /lidar/raw + Gazebo /lio/imu
  → uav_lio /lio/odom → external_odometry.py
  → /px4_1/fmu/in/vehicle_visual_odometry → PX4 EKF2
  → PX4 融合状态 → GanYu 和状态桥 → /autonomy/odom、TF、建图与规划
```

[上游源码清单](../third_party/fast_lio2/README.md)列出 FAST-LIO2 和 ikd-Tree 的固定提交。使用上游 IKFoM 状态、IMU 预测、迭代误差状态更新和增量树。项目内 [uav_lio](../uav_lio) 实现 ROS 2 仿真输入、固定外参、近邻平面拟合、局部地图维护和健康检查。RGL 一帧对应一个仿真时刻，按点云时间插值积分 IMU。没有按点序合成时间，也没有对瞬时快照做旋转扫描去畸变。带逐点时间的真实扫描需单独适配。

| 雷达 | 雷达到机体平移 FLU（m） | 下采样体素（m） | 单帧点数上限 |
|---|---|---:|---:|
| MID-360 | (0, 0, 0.12) | 0.17 | 3200 |
| Avia | (0.12, 0, 0.12) | 0.10 | 3600 |
| OS1-64 | (0, 0, 0.15) | 0.20 | 4200 |

外参由场景生成脚本传入，采样参数见 [三份配置](../uav_lio/config)。RGL 原始点云和验收代理使用可靠传输，避免大帧分片丢失。导航仍按实测射线处理未知区域。`--cloud-topic` 只改变导航点云，LIO 始终从仿真原始雷达和 IMU 起算。

- `/lio/odom` 表达机体原点，局部 +X 沿启动时的前方，+Z 向上，速度按机体 FLU 发布。原点和航向无地理含义。桥使用 DDS 时间偏移换算 PX4 采样时刻，将位置转为 (y, x, −z)，姿态同时变换世界和机体轴，速度转为机体 FRD。使用 PX4 的局部 FRD 位姿标识。
- 每次场景单独展开 X500 SDF，移除 NavSat。启动参数包括 `EKF2_GPS_CTRL=0`、`EKF2_EV_CTRL=15`、`EKF2_HGT_REF=3`、`EKF2_BARO_CTRL=0`、`EKF2_MAG_TYPE=5`。不修改 PX4 全局固件。EKF2 使用外部水平位置、高度、速度和航向。外部里程计和 PX4 使用同一仿真 IMU，误差可能相关。
- 场景日志位于 `log/autonomy_scene/<会话>/`，查看 `fast_lio.log`、`external.log`、`px4.log` 和 `px4_parameters.json`。实际融合要查该次 ULog。Gazebo 真值在任务中仅由独立评分器使用，不传给 LIO、EKF2、导航或控制器。

## 异常与恢复

`/lio/status` 记录匹配点数、残差和几何约束。单平面仍能提供法向约束，但沿平面的位移可能漂移。只有已经建立完整约束、仍有有效激光匹配、距上次完整约束不超过 10 秒、位置方差不超过 0.04 m² 时，才允许局部退化更新。树林原地扫描进入持续低约束区时会回扫，用实测数据更新地图。纯 IMU 外推不会作为新鲜雷达里程计输出。

在仓库中，前向雷达面向平行货架时，即使匹配点多，沿货架方向仍可能缺乏约束。探索、巡飞和返航时，若实测回波方向集中度超过 0.75，且平面法向信息矩阵的最小特征值连续超过 0.4 秒低于 0.003，任务会在原有偏航速率限制内转向寻找其他表面，并在当前航段保留改善后的观察方向。平移仍需通过已观测的制动空间检查。事件 `seek_geometry` 可用于复查，目标点保持不变。

`/lio/health` 综合 LIO 时效、连续性、外部里程计发布者数量、PX4 本地状态和 EV 融合标志。正常启动需连续 4 个有效 LIO 样本和健康的 EKF2。LIO 超过 0.25 秒未更新或融合条件丢失时，任务撤销执行参考，制动并丢弃过期点云与异步地图结果。只有本地状态仍有效、无跳变、2.5 秒内重新满足连续样本与融合条件，且新点云通过任务检查，才可继续。定位跳变、原点重置、GPS 融合、本地状态失效或持续超时会使任务失败。健康话题自身中断也有独立超时保护。仿真失败不计为降落成功。

## 六组独立验收

确保没有其他场景或控制会话。首次选择新的批次目录。脚本逐组冷启动，执行场景回波检查、匿名导航点云、真实任务、独立评分、录包和 PX4 审计。

```bash
batch="$PWD/log/lio_acceptance/$(date +%Y%m%d_%H%M%S)"
python3 scripts/run_lio_acceptance.py --output "$batch"
```

已有批次可用下列命令。续跑前应确认软件与参数一致，变更后建议另建批次。

```bash
python3 scripts/run_lio_acceptance.py --output "$batch" --resume
python3 scripts/run_lio_acceptance.py --output "$batch" --retry-failed
python3 scripts/run_lio_acceptance.py --output "$batch" --report-only
```

分别表示补跑缺项、补跑缺项并重试失败项、只汇总。保留每次尝试，仅按最新记录判定。看批次根目录的 **lio_summary.json**。通用矩阵的 `verified_summary.json` 仍按原 18 组统计，旧的 30/30 记录属于改造前的软件和不同速度配置。

- 原门槛保持 [evaluation_phases.py](../scripts/evaluation_phases.py) 的定义。任务完成、接触数据有效且零障碍碰撞，航段最小间距 ≥ 0.65 m，控制跟踪 RMSE ≤ 0.15 m，目标真值误差 ≤ 0.25 m。仓库还需验证存图、覆盖率 ≥ 90% 及至少 4 个巡检点。树林需验证原生和观测缓存容量固定。当前两任务配置速度上限为 1.0 m/s。
- 每个组合的 `lio_evidence.json` 核对 SDF、PX4 参数、GNSS 融合标志、实际 EV 融合样本和健康状态。原始 ULog 留在相应场景目录。单独检查已退出的场景可运行 `python3 scripts/verify_lio.py log/autonomy_scene/<会话>`。
- `mission/evaluation/localization.json` 分列 FAST-LIO2 和 EKF2 的 ATE、1 秒 RPE、旋转误差、末端漂移、频率、数据间断和仿真时间延迟分位数。按采样时刻插值真值，只在首个重叠位姿对齐。RPE 排除跨中断样本对。延迟按评估器收到消息时最近的仿真时钟计算，受回调排序影响。定位误差仅作统计，不替代任务跟踪和航点真值评分。
- 同目录的 `localization.npz` 保存原始数据，`fast_lio2.csv`、`ekf2.csv` 保存对齐后的轨迹和误差。可用 `python3 scripts/lio_metrics.py <评估目录>` 重算。每组 `mission/run.json` 留有配置、场景路径和软件指纹。
- 离线绘制六组俯视轨迹与三维误差曲线可执行 `python3 scripts/plot_lio_acceptance.py "$batch"`，输出 `localization.png`。树林图横纵坐标按各自范围显示，便于观察横向避障。


## 2026-12-17 基础验收结果

[批次 20261217_c](../log/lio_acceptance/20261217_c/lio_summary.json) 逐组合取最新一次记录，**6/6 通过**。所有任务均从 0° 冷启动，零障碍碰撞，完成降落、录包和校验。仓库每组完成 4 点巡飞。地图覆盖率取独立评估器对已保存 OctoMap 的核验结果，任务自身不接触评分区域。

| 组合与证据 | 最小间距 m | 跟踪 RMSE cm | 最大航点误差 cm | 覆盖率 | LIO ATE cm | EKF2 ATE cm | EKF2 1 s RPE cm | 解锁期间四项融合样本 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| [树林 Avia](../log/lio_acceptance/20261217_c/forest_avia_0/lio_evidence.json) | 1.436 | 5.66 | 11.61 | — | 6.52 | 7.04 | 0.49 | 228 |
| [树林 OS1-64](../log/lio_acceptance/20261217_c/forest_os1_64_0/lio_evidence.json) | 1.544 | 6.87 | 10.54 | — | 2.60 | 7.66 | 0.15 | 393 |
| [树林 MID-360](../log/lio_acceptance/20261217_c/forest_mid360_0/lio_evidence.json) | 1.543 | 3.04 | 5.96 | — | 1.22 | 1.21 | 0.16 | 164 |
| [仓库 Avia](../log/lio_acceptance/20261217_c/explore_avia_0_attempt3/lio_evidence.json) | 1.773 | 3.35 | 14.23 | 98.74% | 3.23 | 3.23 | 0.89 | 1131 |
| [仓库 OS1-64](../log/lio_acceptance/20261217_c/explore_os1_64_0/lio_evidence.json) | 1.940 | 0.83 | 13.68 | 97.25% | 0.61 | 0.70 | 0.10 | 1011 |
| [仓库 MID-360](../log/lio_acceptance/20261217_c/explore_mid360_0/lio_evidence.json) | 1.691 | 0.76 | 14.24 | 99.91% | 0.13 | 0.54 | 0.11 | 475 |

ATE 和 RPE 为三维平移 RMSE。解锁期间的 3,402 个估计器状态样本全部显示外部水平位置、高度、速度和航向同时融合，ULog 无丢段，无 GNSS 消息或融合标志。FAST-LIO2 最大采样间隔 0.10 s。评分器的 EKF2 订阅各组有 1～14 次间隔超过 0.10 s，最长 0.216 s。RPE 已排除跨间隔样本对。各组更详细的角度、漂移和间隔统计见本地批次文件。

![六组平面轨迹及三维定位误差](fast_lio2_results.png)

### 结果边界

- 本批次共有 8 次尝试。Avia 仓库首次完成巡飞但两个点超差，第二次在探索阶段发生原点重置并中止。第三次调整观测方向后通过，四个巡检点为该次自动生成。前两次失败记录保留。该结果不能推算多次重复成功率。
- 六组的 FAST-LIO2 节点二进制相同（SHA-256 前缀 `b7a80b93`）。三组树林与 OS1-64 仓库使用任务节点 `66ddaf85`，MID-360 仓库使用 `e97d777a`，Avia 仓库第三次使用 `7ae8a08d`。期间改进了仓库定向回波下的观测朝向。树林不走该分支，另两款仓库雷达的实测方向集中度低于启用阈值。本表是迭代验收记录，未全量复跑最终版本。
- 退出仿真时有些日志记录了 ROS 2 销毁上下文时的等待集异常。其后为外部里程计桥增加了只在上下文已关闭时生效的异常处理。飞行中的中间件错误仍会抛出。在隔离域完成 5 次 SIGTERM 关闭测试，并在 [Avia 仓库未解锁冷启动](../log/autonomy_scene/20261217_015541_950997/readiness.json) 复查传感器、PX4 融合和退出流程。

## 回归验证

在编译工作空间之后运行。ROS 节点回归使用隔离域和合成输入，不计作 Gazebo 飞行成绩。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ctest --test-dir "$HOME/.cache/gazebo_sim_autonomy/build_lio/uav_lio" --output-on-failure
ROS_DOMAIN_ID=219 ROS_LOCALHOST_ONLY=1 ctest --test-dir "$HOME/.cache/gazebo_sim_autonomy/build_lio/uav_autonomy" --output-on-failure
python3 uav_autonomy/test/reference_liveness_check.py install/uav_autonomy/lib/uav_autonomy/autonomy_node --lio-patrol
python3 scripts/test_evaluation_phases.py
python3 scripts/test_scoring_compatibility.py
```

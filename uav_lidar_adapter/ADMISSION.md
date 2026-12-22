# 雷达适配准入流程 v1

适用于 ROS 2 Humble 的单雷达 PointCloud2 接入。每台设备复制一份 [lidar.yaml](config/lidar.yaml)，保留原始模板。先确定本次用途，再填写对应部分。换安装位置、驱动输出模式或时钟源后，复核受影响的项目。

| 申请用途 | 谁提供什么 | 通过后可做什么 |
|---|---|---|
| A 点云接入 | 设备方提供设备编号、驱动和配置、米制点云、时间与坐标定义、实测频率和 QoS | 在 RViz 查看标准 XYZ，向下游交付原始点云 |
| B 建图与规划 | A 加安装方提供的实际测量原点、机体外参和标定记录，系统方提供同步状态及 TF | 用已有定位做地面回放和规划输入验证 |
| C 激光惯性定位评估 | A 加点时间定义、同步 IMU、雷达与 IMU 外参及采样记录 | 评估定位输入兼容性。当前定位实现仅支持瞬时 RGL 仿真点云 |

B 可使用已有定位，C 可单独评估。三项结论独立记录，不代表飞行许可。A 无需提供线数、视场角、量程、ring、强度、逐点时间或 IMU。厂家和型号仅用于追溯。

## 1. 设备方准备原始输入

先单独启动厂家驱动。以 MID-360S 为例，下面的话题按现场修改。私有消息、UDP 包或毫米坐标应先在驱动侧转成米制 PointCloud2。安装参数写入 YAML 不会改变消息内容。

```bash
source /opt/ros/humble/setup.bash
ros2 topic list -t
ros2 topic info /livox/lidar -v
ros2 topic echo /livox/lidar --once --no-arr --qos-reliability best_effort
ros2 topic echo /livox/lidar --once --field fields --qos-reliability best_effort
ros2 topic hz /livox/lidar
```

核对驱动配置和实测消息后填写 `device`、`adapter`、`cloud`。必须有真实采样时间、非空 frame_id、标量 x/y/z，各轴为 FLOAT32 或 FLOAT64。字段偏移、字节序、行填充由程序解析，无需手填。单帧上限 400 万点、256 MiB。采样时刻的定义和时间基准应由驱动方说明，不能仅凭话题名推断。

## 2. 建立外部配置并启动

工作空间已经构建时，首次复制即可。修改外部文件后重启节点，无需重新编译。下列命令不会启动飞控、驱动或仿真。

```bash
cd /home/ake/SJTU/Adapter/gazebo_sim
source /opt/ros/humble/setup.bash
source install/setup.bash
mkdir -p "$HOME/uav_config"
profile="$HOME/uav_config/lidar.yaml"
cp -n uav_lidar_adapter/config/lidar.yaml "$profile"
nano "$profile"
ros2 run uav_lidar_adapter lidar_profile "$profile"
ros2 run uav_lidar_adapter lidar_profile "$profile" --run
```

省略 `--run` 只检查配置。启动时读取一次，换设备请先停止旧适配节点，再改外部文件并重启。不要用本文件替换驱动网络配置。已运行的 Gazebo 场景有独立的点云和 TF 发布者，测试实物时请使用不同的 ROS_DOMAIN_ID 或先退出仿真。

### 2.1 换型时要修改的字段

| YAML 字段 | 使用方式 |
|---|---|
| adapter.input、reliable_input | 设置厂商话题，Best Effort 驱动使用 false。points、raw 通常保持不变 |
| cloud.frame_id、rate_hz | 填真实点云帧名和预期频率。留空不检查固定帧名或推算最低频率 |
| navigation.base_frame、origin_frame、base_T_origin | 机体帧、真实雷达原点帧及安装外参。点云预先变换过时不要把点云帧当作原点 |
| static_tf.base、static_tf.imu | 分别指定机体到雷达、雷达到 IMU 两条边的发布方式 |
| localization.imu.frame_id、imu_T_origin | 发布 IMU 静态 TF 时填写。不会启动 IMU 驱动或定位 |
| health | 断流、频率、有效率和时钟偏差阈值，按实际设备调整 |

类型和单位为声明约束。设备信息、标定来源、同步方式、逐点时间描述和验收记录供追溯，不会自动校时、补点、标定或解码私有协议。

### 2.2 静态外参

每条边选一种模式。默认机体边为 `auto`，IMU 边为 `external`。

- `auto` 在平移与四元数都为 null 时跳过，填齐后自动发布，只填一项会拒绝启动。
- `publish` 要求完整标定，适合已经完成安装的设备，缺项时拒绝启动。
- `external` 跳过对应外参，由 URDF 或其他节点发布。每条边仅保留一个发布者。

`base_T_origin` 表示 p_base = R × p_origin + t。平移为原点在父帧中的位置，单位米，四元数顺序 xyzw，模长误差不超过 0.001。IMU 表格填写的是 p_imu = R × p_origin + t，程序先取逆，再发布 origin_frame → imu.frame_id。两条边通过 /tf_static 一起发布，晚启动的订阅者也可接收。点云本身不旋转或改名。若切换后曾使用不同的子帧名，重启缓存旧静态 TF 的下游节点。勿把默认空值当作零偏移。

### 2.3 自动健康检查

运行 `ros2 topic echo /lidar/health` 查看 5 Hz 的 diagnostic_msgs/msg/DiagnosticArray。检查对象为适配器收到的雷达数据流。状态按最近一帧及断流时间更新，异常解除后自动恢复。短暂故障可能落在两次发布之间，可检查 rejected、unhealthy 计数和 last_frame_error。

| 级别 | 状态 | 含义 |
|---|---|---|
| 0 | OK | 通过已启用的数据检查 |
| 1 | WAITING、WARMUP、LOW_RATE | 等待首帧、频率样本未满 3 帧或最近最多 20 个有效样本的到达频率过低 |
| 2 | NO_DATA、TIMEOUT | 启动后无输入或运行中断流，以本机单调时钟计时 |
| 2 | FRAME_MISMATCH、Missing frame_id、布局错误说明 | 坐标系不符或无法解析，丢弃该帧，两路均不发布 |
| 2 | INVALID_STAMP、NON_INCREASING_STAMP、CLOCK_SKEW | 时间戳无效、不递增、与本机 ROS 时间偏差过大 |
| 2 | NO_VALID_POINTS、LOW_VALID_RATIO | 没有有效点或有效点占比过低 |

`timeout_s` 要大于正常帧间隔。min_hz 为空时按 rate_hz 的 80% 判断，两者都为空时不判低频。max_age_s 默认为 0，仅在驱动使用与主机相同时基时启用。时间和点质量告警保留原始转发行为，健康消息不直接控制飞行。OK 不证明 TF 标定正确、IMU 正常或整机可飞。适配进程退出时健康消息也会停止，外部消费者需另行检查消息新鲜度。

## 3. 验收 A，确认两路数据

另一终端加载 ROS 环境后检查。下列命令使用模板的默认输出。

```bash
source /opt/ros/humble/setup.bash
ros2 topic info /lidar/points -v
ros2 topic hz /lidar/points
ros2 topic hz /lidar/raw
ros2 topic echo /lidar/points --once --no-arr
ros2 topic echo /lidar/raw --once --field fields
rviz2
```

频率命令观察后按 Ctrl+C 结束。RViz 将 Fixed Frame 设为实际 frame_id，添加 PointCloud2 显示。建议连续录制 60 秒静止和一段移动数据，记录实际时长及异常。以下各项均符合方可将 cloud_result 标为 pass。

- 按相同采样时间配对，输入和两路输出的 stamp、frame_id 一致。连续数据时间递增，无未解释的时钟跳变。
- raw 保留输入字段与数据，points 为紧凑 FLOAT32 XYZ，剔除 NaN、Inf 和溢出点。有效场景下有非空点云。不要用过滤后的点数推算原始无效率。
- 对照已知距离的墙面和不同方向的目标，检查尺度、轴向和镜像。记录实测值，与设备精度及任务约定比较。
- 对照输入与输出的频率、断流情况和驱动预期。现场先约定容许偏差，未确定的指标保留 pending。

## 4. 按用途追加验证

**B 建图与规划**　填写 navigation。平移单位为米，旋转为单位四元数 xyzw。用实际标定结果填写，不能用全零平移或单位旋转代替未知外参。检查 `ros2 run tf2_ros tf2_echo base_link mid360_link`，将末项替换为真实原点帧。该命令只作初查，还需回放确认每帧采样时刻均能查询 odom 到点云帧和测量原点的变换，移动时固定墙面不重影。点已转换到 base_link 或世界系时，任务端另外指定 `--sensor-origin-frame`。不得将累计地图当作单帧观测。定位、TF 或同步证据缺失时不通过 B。

**C 定位评估**　填写 localization。提交同步 IMU、时差测法、外参方向和标定文件。扫描雷达需说明逐点时间字段、类型、单位及相对基准，并用录包核对扫描跨度。当前 uav_lio 只接收小端 FLOAT32 XYZ 瞬时仿真快照，明确拒绝 time、t、offset_time、timestamp 字段。真实扫描即使不含这些字段也不能直接认定兼容。保留 raw，待完成真实扫描预处理、运动补偿和定位验证后再评定，禁止删字段冒充瞬时快照。

## 5. 交付与复核

按现场话题名录包，结束后用 `ros2 bag info` 检查数量和时长。B 追加 /tf、/tf_static 及实际状态话题，C 追加实际 IMU，使用仿真时钟时再加 /clock。

```bash
bag="$HOME/lidar_$(date +%Y%m%d_%H%M%S)"
ros2 bag record -o "$bag" /livox/lidar /lidar/points /lidar/raw
ros2 bag info "$bag"
```

交付填写后的 YAML、驱动配置及版本、原始录包、按用途提供的标定文件、检查报告和 RViz 截图。验收方在 evidence 填入材料路径、版本、人员、日期与各项结论。缺资料记 pending，未申请记 not_requested，确认不符合记 fail 并记录原因，复测通过后留存新旧结果。

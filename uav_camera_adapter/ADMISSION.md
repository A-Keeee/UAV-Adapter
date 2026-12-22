# 相机适配准入流程 v2

适用 ROS 2 Humble 的单台 RGB 或 RGBD 相机。设备方按用途提交 [camera.yaml](config/camera.yaml) 和实测材料，集成方按本文复核，验收方填写末尾的记录表。每次只读取 `active` 选中的设备。驱动安装与构建见 [README](README.md)。

## 1. 先确定申请用途

| 级别 | 申请用途 | 必须通过的检查 | 使用边界 |
|---|---|---|---|
| A 彩色图像 | 预览、录制、二维检测输入 | 彩色图格式、帧率、方向、曝光、时间戳、断流恢复 | 未标定时只用于不依赖相机几何的任务 |
| B 标定与安装 | 视线计算、机体坐标投影 | A 加彩色内参、畸变、安装外参、重投影与 TF | 单目像素只确定一条视线，不能单凭内参得到目标距离 |
| C 深度与配准 | RGBD 测距、三维定位输入 | B 加深度单位、有效范围、时差、空间配准和已知距离实测 | 未对齐数据应由下游完成重投影并单独验证 |

RGB 相机按需申请 A 或 A+B。RGBD 相机申请 C 时先完成 A、B。若只验彩色流，建立独立的 `mode: rgb`、`driver: external` 配置，由外部启动彩色驱动。RGBD 模式等待两路配对，缺少深度时不会单独输出彩色图。

## 2. 设备方准备数据

| 提供方 | 需要交付的内容 | 填写位置 |
|---|---|---|
| 设备与驱动方 | 型号、序列号、固件、驱动版本、连接方式、启动命令和参数文件 | 记录表、所选配置的 `driver` 和 `parameters` |
| 驱动方 | 彩色话题、光学帧名、宽高、编码、实测帧率、QoS、采样时间定义与时钟来源 | `color`、`reliable_input` 和记录表 |
| 成像调试方 | 目标帧率、曝光模式及手动值、增益、白平衡、使用光照与运动条件 | `parameters` 和实拍样张 |
| 标定方 | 标定分辨率、镜头焦距设置、内参、畸变模型与系数、校正状态和标定误差 | `color.info_topic` 或 `color.size/k/model/d/r/p`，附标定报告 |
| 安装方 | 机体父帧、安装子帧、平移、旋转、已有 TF 发布者 | `mount` 和安装示意图 |
| 深度设备方 | 深度话题、光学帧、编码、米制换算系数、有效范围、对齐方式、同步方法和实测时差 | `depth`、`sync_ms`、`queue_size` |
| 未配准设备的标定方 | 独立深度内参、深度到彩色的外参和验证结果 | `depth.info_topic` 或深度标定参数、`color_T_depth` |

**只把已确认的值填入 YAML。** 未知值保留 null。模板中的曝光、深度范围和健康阈值是初始设置。验收前由应用方约定最低有效帧率、允许时差、重投影误差、测距偏差和有效深度比例，写入记录表。无依据的项目保留待验。

### 核对原始输入

优先尝试标准协议。先关闭其他取图程序，接入一台相机，在主工程根目录执行 `./scripts/run_camera_adapter.sh --list`，记录型号、序列号、协议、支持格式、曝光与帧率范围。使用 `active: auto` 和 `start_driver: true` 时，执行 `./scripts/run_camera_adapter.sh --view`。海康 USB3 Vision 可直接使用此路径，无需启动 MVS 节点。通用彩色原始话题默认是 /uav/capture/image_raw。

若有多个候选，指定 serial 或 device。标准协议不可用时，依次核实 CTI、网络流或 ROS 驱动，详见 [接入方式](README.md#选择接入方式)。深度相机先验证预设匹配，再验证彩色和深度流，不用单独的 UVC 画面作为深度验收依据。新设备不沿用其他设备的标定。记录首次出图、拔出后的告警、插回后的首帧时间和设备标识，区分进程重启测试与真实拔插。

使用外部节点时先单独启动驱动，检查原始话题。以下命令以海康专用驱动横图为例。D435i 对彩色和深度各执行一次，话题见下一节。持续统计的命令用 Ctrl+C 停止。

```bash
source /opt/ros/humble/setup.bash
ros2 topic list -t
topic=/camera/image_raw
ros2 topic info "$topic" -v
ros2 topic echo "$topic" --once --no-arr --qos-reliability best_effort
ros2 topic hz "$topic"
```

- 输入类型应为 `sensor_msgs/msg/Image`。彩色支持 rgb8、bgr8、rgba8、bgra8、mono8。灰度只复制通道。支持 8 位 Bayer、YUYV、UYVY。UVC MJPG 由采集端解码。外部压缩话题与厂商私有数据先转为 Image。
- 每路 header.stamp 应为正且连续递增。记录时间戳来自曝光、设备采样还是主机接收。海康参考驱动用主机 ROS 时间。只有在相同时基下才能启用 `health.max_age_s`。
- frame_id 应与配置完全一致。光学帧按 x 向右、y 向下、z 向前检查。确认 step 足以容纳一行像素，数据字节数等于 step × height。

## 3. 配置设备并启动

```bash
cd /home/ake/SJTU/Adapter/gazebo_sim
source /opt/ros/humble/setup.bash
source install/setup.bash
mkdir -p "$HOME/uav_config"
profile="$HOME/uav_config/camera.yaml"
cp -n uav_camera_adapter/config/camera.yaml "$profile"
nano "$profile"
ros2 run uav_camera_adapter camera_profile "$profile"
ros2 run uav_camera_adapter camera_profile "$profile" --run
```

不带 `--run` 时只校验所选配置。已启动厂商驱动时保持 `start_driver: false`，曝光等由外部驱动控制。需要适配包代启驱动时，先停止原驱动，确认对应 ROS 包和 SDK 可用，再设为 true。修改后重启适配器。默认输出前缀为 `/uav/camera`，以下命令按此编写。

### 海康专用 MVS 路径

选择 `active: hik`。本地参考驱动适用于 MV-CB016-10UC-S。多台相机时填写 `serial_number`。手动曝光设置 `exposure_auto: "Off"` 和 `exposure_time_us`，手动增益设置 `gain_auto: "Off"` 和 `gain_db`。自动模式支持带引号的 "Once" 或 "Continuous"。检查 `white_balance_auto`、`frame_rate`、`adc_bits` 和实际图像效果。

| 方向 | color.topic | color.size | color.frame 与直接挂接的 mount.child |
|---|---|---|---|
| 原始横图 | /camera/image_raw | [1440, 1080] | hikrobot_camera_raw_optical_frame |
| 逆时针旋转 90° 的竖图 | /camera/image | [1080, 1440] | hikrobot_camera_optical_frame |

切换方向时同步更新光学帧、内参和安装旋转。不能只交换宽高。

### RealSense D435i 或其他 RGBD 相机

Orbbec Gemini 335/335L 可选择 `active: gemini335`，核对 /camera/color/image_raw、/camera/depth/image_raw、彩色 CameraInfo、深度对齐、实际光学帧和米制比例。

RealSense 选择 `active: d435i`。核对 `rgb_camera.color_profile`、`depth_module.depth_profile` 和两路自动曝光开关。手动曝光、增益按对应驱动原生单位填写。其他型号可复制预设，改为 `driver: external` 和 `start_driver: false`，按现场话题修改。

| 数据 | D435i 默认输入 | 验收要求 |
|---|---|---|
| 彩色图及内参 | /camera/camera/color/image_raw 与 /camera/camera/color/camera_info | 图像和标定的尺寸及光学帧一致 |
| 已对齐深度 | /camera/camera/aligned_depth_to_color/image_raw | aligned 为 true，复用彩色光学帧及内参，depth.k 和 depth.info_topic 留空 |
| 未对齐深度 | /camera/camera/depth/image_rect_raw 与 /camera/camera/depth/camera_info | aligned 为 false，填写独立深度光学帧和内参，核实深度到彩色的 TF |

## 4. 分级验收

### A · 彩色输出与曝光

另开终端运行。建议录制静态标定板、运动目标及明暗变化场景，分别统计帧率。可用 RViz 的 Image 显示检查图像。

```bash
source /opt/ros/humble/setup.bash
ros2 topic echo /uav/camera/health
ros2 topic hz /uav/camera/color/image
ros2 topic echo /uav/camera/color/image --once --no-arr
ros2 topic echo /uav/camera/color/camera_info --once
```

- [ ] 输出为 bgr8，颜色、方向和尺寸正确，无异常裁剪或拉伸。按同一帧核对输入和输出时间戳、frame_id，输出 CameraInfo 的 header 与对应图像一致。
- [ ] 记录目标和实际输出帧率。分别查看暗部细节、过曝区域、运动拖影和白平衡。若申请手动曝光控制，固定光照和增益，切换两档合法曝光值，保存驱动回读或两组实拍对照。
- [ ] 在地面测试中暂停外部图像源，确认超时告警，恢复数据后检查输出恢复。若由适配器代启的驱动进程已退出，适配器也会退出，应重新启动并检查健康消息恢复。
- [ ] 未提供内参时，确认 K[0] 为 0 且出现 UNCALIBRATED。可记录 A 级预览通过，B、C 保留待验。

### B · 内参与安装外参

- [ ] 内参二选一。使用 `info_topic` 时验证驱动 CameraInfo 与当前镜头、分辨率及图像方向一致。适配包使用最近收到的同尺寸同帧标定，变焦或切换模式后应重新核对。
- [ ] 手填时关闭 info_topic，指定 size。K 按行填写 `[fx, 0, cx, 0, fy, cy, 0, 0, 1]`，单位像素。plumb_bob 填 5 项畸变系数，rational_polynomial 填 8 项，equidistant 填 4 项。R、P 分别为可选的 9、12 项，默认单位阵与 [K|0]。适配包不做去畸变。
- [ ] 用独立标定板图像检查中心和边缘的重投影误差，记录平均值和最大值。未实测前不能仅凭参数非零判定通过。
- [ ] 外参满足 `p_parent = R × p_child + t`。平移为子帧原点在父帧中的位置，单位米。四元数顺序为 xyzw。auto 在两项都为空时跳过，publish 要求完整外参，external 由其他节点发布。每条 TF 边仅有一个发布者。

分别按设备执行下列检查，核实从机体到最终光学帧的完整变换。用已知方位目标确认左右、上下和前后方向。

```bash
ros2 run tf2_ros tf2_echo base_link hikrobot_camera_raw_optical_frame
ros2 run tf2_ros tf2_echo base_link camera_color_optical_frame
ros2 run tf2_ros tf2_echo camera_color_optical_frame camera_depth_optical_frame
```

### C · RGBD 同步、尺度与配准

```bash
ros2 topic hz /uav/camera/depth/image
ros2 topic echo /uav/camera/depth/image --once --no-arr
ros2 topic echo /uav/camera/depth/camera_info --once
```

- [ ] 核实深度单位。16UC1 的米值等于原值乘以 scale_m，仅当输入为毫米时使用 0.001。32FC1 输入已经是米。输出为米制 32FC1，零、负数、非有限值和超出范围的样本转为 NaN。
- [ ] 选择近、中、远三个工作距离。让平面正对光轴，记录沿光轴的参考距离、中心区域有效深度中位数和绝对误差。另记录全图有效点比例，避免把斜距当作轴向深度。
- [ ] 比较每对原始时间戳的绝对差与 sync_ms。检查实际输出对频率、skew_ms、drops 和运动边缘错位。程序保留两路各自的时间戳，队列配对不能修正设备时钟漂移。
- [ ] 已对齐模式检查近远边缘是否与彩色轮廓重合。相同尺寸和帧名不足以证明已配准，切换 aligned 不会让适配器执行重投影。
- [ ] 未对齐模式检查独立内参和 color_T_depth。使用深度内参反投影，再变换到彩色光学帧并投影到彩色图。记录下游验证结果。未完成前禁止直接按相同像素取深度。

## 5. 健康状态与排查

健康话题按 5 Hz 发布。状态可能带 color 或 depth 前缀。OK 只反映已启用的数据检查。同步查看 fps、frames、drops、skew_ms、valid_depth_ratio 与 calibrated，并核对健康话题自身是否持续更新。

| 状态 | 优先检查 |
|---|---|
| WAITING、NO_DATA、TIMEOUT | 驱动是否在线、话题名、ROS_DOMAIN_ID、QoS 和断流时间 |
| FRAME_MISMATCH、SIZE_MISMATCH | 光学帧、分辨率和图像方向 |
| COLOR_ENCODING、DEPTH_ENCODING、INVALID_LAYOUT | 解码格式、行跨度和数据长度 |
| INVALID_STAMP、NON_INCREASING_STAMP、CLOCK_SKEW | 时间戳来源、单调性、主机时基及 max_age_s |
| WAIT_INFO、INFO_MISMATCH、BAD_INFO、UNCALIBRATED | 标定话题、尺寸、坐标系、内参数值和当前标定版本 |
| SYNC_TIMEOUT、ALIGNED_SIZE_MISMATCH | 两路时钟、配对窗口、队列和驱动配准设置 |
| LOW_RATE、LOW_DEPTH_RATIO | 曝光、带宽、输出对频率、距离范围和无效深度分布 |

## 6. 交付与复核

录制时同时保留原始和标准输出。下例为已对齐 D435i，海康改用实际彩色输入并移除深度话题。若使用未配准深度，加录原始深度 CameraInfo。检查磁盘余量，高分辨率原始图像占用较大。按 Ctrl+C 停止后核查话题、消息数和时长。

```bash
bag="$HOME/camera_$(date +%Y%m%d_%H%M%S)"
ros2 bag record -o "$bag" /camera/camera/color/image_raw /camera/camera/color/camera_info \
  /camera/camera/aligned_depth_to_color/image_raw /uav/camera/color/image \
  /uav/camera/color/camera_info /uav/camera/depth/image /uav/camera/depth/camera_info \
  /uav/camera/health /tf_static
ros2 bag info "$bag"
```

### 验收记录表（每台设备复制一份）

| 项目 | 约定要求 | 实测或材料路径 |
|---|---|---|
| 型号、序列号、镜头、固件和驱动版本 | | |
| 配置文件、active、启动命令、软件版本 | | |
| 彩色分辨率、编码、QoS、帧率和曝光对照 | | |
| 采样时钟、异常中断及恢复 | | |
| 内参、畸变和重投影误差（px） | | |
| 安装外参、TF 发布者和方向复核 | | |
| 深度单位、有效范围和有效比例 | | |
| 近、中、远参考值 / 实测值 / 偏差（m） | | |
| 同步时差（ms）、输出对频率和配准误差（px） | | |
| 录包、样张、标定报告、遗留问题 | | |
| A / B / C 分项结论 | 通过、未通过、待验、未申请 | |
| 提交人、复核人、日期 | | |

换设备、镜头、分辨率、裁剪或旋转方式后重验受影响的成像与标定项目。重新安装后复核外参，修改同步或配准设置后复核 C。保留变更前后的配置及实测记录。

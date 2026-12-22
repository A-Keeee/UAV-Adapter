# uav_camera_adapter · RGB 与 RGBD 接入

[相机适配准入流程与验收记录表](ADMISSION.md) · [外部 YAML 模板](config/camera.yaml)

ROS 2 Humble 独立功能包。每个进程管理一台相机。支持标准协议直接取图、启动已有厂商驱动或订阅外部 ROS 图像。运行时无需 PX4、Gazebo 或雷达。现有仿真不会自动启动该包。

## 快速启动

本机已完成构建和依赖部署。关闭其他占用相机的程序，接入一台相机，执行

```bash
cd ~/SJTU/Adapter/gazebo_sim
./scripts/run_camera_adapter.sh --list
./scripts/run_camera_adapter.sh --view
```

只需发布数据时省略 `--view`。预览使用 rqt_image_view，需图形桌面。按 Ctrl+C 结束。入口默认读取 `~/uav_config/camera.yaml`，首次缺失时复制模板，保留已有配置。可用 `UAV_CAMERA_CONFIG=/绝对路径/camera.yaml ./scripts/run_camera_adapter.sh` 指定其他文件。旧版配置需手动合并新增预设。

## 新机器部署

面向 Ubuntu 22.04、系统 Python 3.10 和 ROS 2 Humble，需已配置 Ubuntu 与 ROS 软件源，具备 colcon、Python GI、OpenCV、NumPy、YAML、ROS 依赖及 USB 访问权限。以下脚本将通用采集库安装到当前用户的 `~/.local/opt/uav_camera`，不修改系统 USB 权限、网络或 shell 启动文件。其他架构需确认软件源和二进制模块可用。

```bash
cd ~/SJTU/Adapter/gazebo_sim
./scripts/setup_camera_sources.sh --gentl --rgbd
./scripts/build_camera_adapter.sh
```

仅用 Aravis 和 V4L2 时去掉两个可选参数。GenTL 还需安装所用厂商的可信 .cti 及运行库。RGBD 优先使用已加载的 ROS 驱动，其次使用上述本地安装。单独使用已有 ROS 图像源可直接构建。可选的 `./scripts/build_camera_adapter.sh --hik` 会同时构建同级目录 ../hikrobot_camera，依赖海康 MVS SDK。

## 选择接入方式

修改外部配置的 `active` 后重启，无需重新编译。以下预设默认使用 `start_driver: true`。

| active | 适用设备 | 操作 |
|---|---|---|
| auto | 默认，单台 USB3 Vision、GigE Vision 或 UVC 相机 | 用 Aravis 或 V4L2 取图。启用 auto_rgbd 时，启动前已插入的单台 D435i、Gemini 335/335L 按 USB 标识切换至对应预设 |
| industrial | USB3 Vision / GigE Vision | 用 Aravis 直连，按 --list 输出调整 formats 和 features。示例为海康 80 FPS，其他型号先用 auto |
| uvc | 普通 USB 摄像头 | 用 V4L2，选择稳定的 by-id 路径、MJPG 或 YUYV、宽高、帧率和可用控件。以协商回读为准 |
| network | RTSP 网络流 | 将完整地址放入环境变量 UAV_CAMERA_RTSP_URL，OpenCV 使用 FFmpeg 解码。勿把带密码的地址提交至仓库 |
| gentl | 提供 GenTL Producer 的相机 | 设置 parameters.cti，可用 `./scripts/run_camera_adapter.sh --list --cti /opt/MVS/lib/64/MvProducerU3V.cti` 枚举设备 |
| hik | 原海康专用驱动 | 启动 hikrobot_camera/camera_node，保留原横图与旋转图接口 |
| d435i | RealSense D435i | 启动 realsense2_camera_node，使用 /camera 命名空间和 camera 节点名 |
| gemini335 | Orbbec Gemini 335 系列 | 启动 orbbec_camera 的 gemini_330_series.launch.py，启用深度配准，实机复核帧名及尺度 |

厂商节点已运行时，选择对应的 hik、d435i 或 gemini335 并设 `start_driver: false`。其他 ROS 图像源可复制预设，指定 `driver: external` 和 `start_driver: false`。外部驱动自行控制曝光和重启。仅有私有 SDK、无兼容协议或发布节点的设备仍需厂商提供接入方式。

- 多台设备无法唯一确定时不自动选取。工业相机填字符串 serial 或枚举 id 对应的 device。UVC 优先用 /dev/v4l/by-id/ 路径。混合接入时显式选 active。自动模式不将已识别的深度端点当作普通摄像头。RGBD 与 RGB 互换时重新启动适配器。
- 原生采集的中间话题默认为 /uav/capture/image_raw，时间戳是主机收到帧后的 ROS 时间，不能用作曝光硬件时间。外部 Image 保留驱动时间。启用相机进程专用的 Fast DDS 共享内存配置，已有 DDS 配置优先。
- Aravis 和 GenTL 根据 formats 顺序选择可用格式。model_features 按型号提供预览参数，features 可覆盖，null 跳过。海康 MV-CB016-10UC-S 默认 30 FPS、30 ms 曝光、自动增益，其他型号保留原曝光及帧率。启动日志显示回读值，正常退出时尝试恢复临时修改。断电、强杀或其他驱动不保证恢复。
- `reconnect: true` 时，受管驱动退出或任一路原始图像停更超过 max(10 秒, 3 × timeout_s) 后清理队列并在 2 秒后重试，健康告警按 timeout_s 独立生效。关闭重连时发生断流会结束运行。设备缺失时可检查终端中的 NO_DEVICE、AMBIGUOUS 和驱动错误。
- 多实例运行时同时区分原始输入话题、output、相机序列号和光学帧。新设备默认不套用标定。手填原生相机标定时应绑定唯一设备，切换镜头或安装位后重新验收。各预设单独存放内外参。同一预设有多台设备时，复制为不同名称并分别填写序列号和标定。

检查 YAML 或手动运行

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run uav_camera_adapter camera_profile ~/uav_config/camera.yaml
ros2 run uav_camera_adapter camera_profile ~/uav_config/camera.yaml --run
```

不加 --run 只验证选中配置，不打开设备，也不执行自动选择 RGBD。

## 接入时要填写的数据

1. **图像**。确认输入话题、光学 frame、宽高和编码。size 是输入校验值，设置 null 时以实际消息为准。光学帧的 x 向右、y 向下、z 向前。带行填充的 rgb8、bgr8、rgba8、bgra8 和 mono8 均可输入。支持四种 Bayer 8 位排列以及 YUYV、UYVY。UVC MJPEG 由 OpenCV 解码。外部 ROS CompressedImage 需先解码为 Image。
2. **内参**。有 CameraInfo 时填 info_topic，保留 k 为 null。使用最新收到的同尺寸、同光学帧标定，输出 header 与对应图像一致。适用于固定标定，变焦、切换分辨率时需重检标定。手填则关闭 info_topic，填写 size、k、model、d。K 按行展开，焦距和主点单位为像素。plumb_bob 对应 [k1,k2,p1,p2,k3]，rational_polynomial 为 8 项，equidistant 为 4 项。R 和 P 可分别提供 9 和 12 个值。程序只传递标定，不执行去畸变。缺失彩色标定时输出 K[0]=0 和 UNCALIBRATED，仅用于预览。
3. **外参**。mount 表示 p_parent = R × p_child + t。平移单位米，四元数顺序 xyzw，使用实测安装值。auto 在两项均空时跳过，publish 强制校验，external 由其他节点发布。海康默认直接连接 base_link 和光学帧，RealSense 默认连接 base_link 和 camera_link，内部光学帧由厂家驱动提供。每条 TF 边只允许一个发布者。
4. **曝光与增益**。海康 exposure_auto、gain_auto 和 white_balance_auto 的 Off 必须加引号。手动曝光单位微秒，增益单位 dB。海康横图 1440×1080 使用 /camera/image_raw；若改用逆时针旋转的 /camera/image，需同步修改 size 为 [1080,1440]、frame 和 mount.child 为 hikrobot_camera_optical_frame，并使用对应方向的内外参。时间戳为原驱动的主机 ROS 时间。
5. **RGBD**。D435i 预设参考 [RealSense 官方 ROS 2 驱动](https://github.com/realsenseai/realsense-ros)。按实际驱动版本核实参数支持范围。自动曝光关闭时填写对应模块的 exposure，手动参数沿用各模块原生数值，勿直接套用海康单位。可用下列命令单独启动已安装的官方驱动，此时保持 start_driver 为 false。

```bash
ros2 launch realsense2_camera rs_launch.py enable_color:=true enable_depth:=true enable_sync:=true align_depth.enable:=true
```

默认 depth.aligned 为 true，要求厂家完成配准，彩色和深度的尺寸、光学帧必须一致，深度复用彩色内参。不进行重投影。若改为 false，把 depth.topic 换成 /camera/camera/depth/image_rect_raw，frame 换成 camera_depth_optical_frame，info_topic 换成 /camera/camera/depth/camera_info。两路各用自己的内参，不能直接按同一像素取深度。只有驱动没有发布内部 TF 时才填写 color_T_depth，方向为深度光学帧到彩色光学帧。

## 输出与验收

| 默认话题 | 数据约定 |
|---|---|
| /uav/camera/color/image | bgr8，保留输入 Image 的时间戳与坐标系 |
| /uav/camera/color/camera_info | 彩色 CameraInfo |
| /uav/camera/depth/image | RGBD 专用，32FC1 米制轴向深度，零、非有限、超出范围的值为 NaN |
| /uav/camera/depth/camera_info | RGBD 专用，header 对应深度图 |
| /uav/camera/health | 5 Hz DiagnosticArray，包含帧数、丢弃计数、有效深度比例、帧率与配对时差 |
| /tf_static | 按 YAML 发布指定静态变换，不改写图像坐标 |

16UC1 按 scale_m 换算，32FC1 固定按米读取。RGBD 使用有限队列按时间先后配对，超出 sync_ms 的较早帧丢弃，保留两路原始时间戳。默认输入 Best Effort，输出 Reliable。可修改 output 统一更换前缀。已有仿真及视觉节点的话题不会自动改变。

```bash
source /opt/ros/humble/setup.bash
ros2 topic echo /uav/camera/health
ros2 topic hz /uav/camera/color/image
ros2 topic echo /uav/camera/color/camera_info --once
ros2 topic hz /uav/camera/depth/image
ros2 run tf2_ros tf2_echo base_link camera_link
```

持续运行的命令用 Ctrl+C 结束。依次核对 NO_DATA / TIMEOUT、FRAME_MISMATCH、SIZE_MISMATCH、WAIT_INFO、SYNC_TIMEOUT、LOW_DEPTH_RATIO、LOW_RATE 等状态。异常解除后按新数据恢复。实机还需检查曝光是否生效、已知距离平面的深度尺度、重投影误差、实际延迟及断连恢复。健康消息不控制飞行。

自动测试使用合成数据，不连接硬件。加载 ROS 环境后执行

```bash
ctest --test-dir ~/.cache/gazebo_sim_autonomy/build_lio/uav_camera_adapter --output-on-failure
```

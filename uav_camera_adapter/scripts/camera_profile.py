#!/usr/bin/python3
"""Single-profile RGB/RGBD ROS 2 adapter. Driver control is opt-in."""
import os
import json
import signal
import sys
import sysconfig
import argparse
import camera_sources as sources
import cv2
import array
import copy
import math
from pathlib import Path
import subprocess
import tempfile
import time
from collections import deque

import numpy as np
import yaml
import rclpy
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.validate_full_topic_name import validate_full_topic_name
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import StaticTransformBroadcaster


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def numeric(v):
    return type(v) in (float, int) and math.isfinite(v)


def vector(v, n):
    require(isinstance(v, list) and len(v) == n and all(map(numeric, v)), f"需要 {n} 个有限数值")
    return list(map(float, v))


def frame(v):
    require(
        isinstance(v, str) and v and not v.startswith("/") and not any(c.isspace() for c in v),
        "坐标系名无效",
    )
    return v


def camera_info(c, w, h):
    msg = CameraInfo(width=w, height=h)
    if c.get("k") is None:
        return msg
    msg.k = vector(c["k"], 9)
    require(msg.k[0] > 0 and msg.k[4] > 0 and list(msg.k[6:]) == [0, 0, 1], "内参 K 错误")
    msg.distortion_model = c["model"]
    sizes = {"plumb_bob": 5, "rational_polynomial": 8, "equidistant": 4}
    require(c["model"] in sizes, "不支持的畸变模型")
    msg.d = vector(c["d"], sizes[c["model"]])
    msg.r = vector(c["r"], 9) if c.get("r") is not None else np.eye(3).flatten().tolist()
    msg.p = (
        vector(c["p"], 12)
        if c.get("p") is not None
        else np.c_[msg.k.reshape(3, 3), np.zeros(3)].flatten().tolist()
    )
    return msg


def transforms(p):
    result = []
    for name in ("mount", "color_T_depth"):
        tf = p.get(name)
        if tf is None or tf["mode"] == "external":
            continue
        require(tf["mode"] in ("auto", "publish"), "TF 模式错误")
        t, q = tf["translation_m"], tf["quaternion_xyzw"]
        if t is None and q is None and tf["mode"] == "auto":
            continue
        t, q = vector(t, 3), vector(q, 4)
        require(abs(math.hypot(*q) - 1) < 1e-3, "外参必须为单位四元数")
        tr = TransformStamped()
        tr.header.frame_id, tr.child_frame_id = frame(tf["parent"]), frame(tf["child"])
        require(tf["parent"] != tf["child"], "TF 父子帧重复")
        if name == "color_T_depth":
            require(
                p["mode"] == "rgbd"
                and not p["depth"]["aligned"]
                and (tf["parent"], tf["child"]) == (p["color"]["frame"], p["depth"]["frame"]),
                "深度外参帧不匹配",
            )
            require(
                not result
                or tf["child"] not in (result[0].header.frame_id, result[0].child_frame_id),
                "TF 冲突",
            )
        v, r = tr.transform.translation, tr.transform.rotation
        v.x, v.y, v.z = t
        r.x, r.y, r.z, r.w = [x / math.hypot(*q) for x in q]
        result.append(tr)
    return result


def driver_params(p):
    if p["driver"] == "external":
        return {}
    if p["driver"] in sources.NATIVE:
        a = p["parameters"]
        require(p["mode"] == "rgb" and isinstance(a, dict), "原生采集仅支持 RGB")
        if p["driver"] == "gentl":
            require(
                isinstance(a.get("cti"), str) and Path(a["cti"]).is_file(), "需指定已安装的 GenTL .cti"
            )
        if p["driver"] == "rtsp":
            require(isinstance(a.get("url_env"), str) and a["url_env"], "需指定 RTSP 地址环境变量名")
        if p["driver"] in ("auto", "v4l2", "aravis", "gentl"):
            require(not a.get("serial") or isinstance(a["serial"], str), "serial 请用字符串")
            require(not a.get("device") or isinstance(a["device"], str), "device 应为路径或 GUID")
            require(type(a.get("async_usb", True)) is bool, "async_usb 必须为布尔值")
            require(
                not a.get("fourcc") or (isinstance(a["fourcc"], str) and len(a["fourcc"]) == 4),
                "fourcc 长度错误",
            )
            for key in ("width", "height", "fps"):
                if a.get(key) is not None:
                    require(
                        numeric(a[key]) and a[key] > 0 and (key == "fps" or type(a[key]) is int),
                        key + " 无效",
                    )
            require(
                isinstance(a.get("controls", {}), dict)
                and all(
                    isinstance(k, str) and k.isidentifier() and type(v) is int
                    for k, v in a.get("controls", {}).items()
                ),
                "V4L2 控件必须为名称和整数",
            )

            require(
                not a.get("formats") or all(x in sources.FORMATS for x in a["formats"]), "不支持的格式"
            )
            models = a.get("model_features", {})
            require(isinstance(models, dict), "model_features 应为按型号索引的字典")
            for features in [a.get("features") or {}, *models.values()]:
                require(isinstance(features, dict), "features 应为字典")
                for name, value in features.items():
                    kind = sources.FEATURES.get(name)
                    require(kind and name != "PixelFormat", "未知相机特征 " + name)
                    if value is not None:
                        require(
                            (kind == "boolean" and type(value) is bool)
                            or (kind == "integer" and type(value) is int)
                            or (kind == "string" and isinstance(value, str))
                            or (kind == "float" and numeric(value)),
                            name + "类型错误",
                        )
        return a
    if p["driver"] == "orbbec":
        require(
            p["mode"] == "rgbd"
            and type(p["parameters"]["depth_registration"]) is bool
            and p["parameters"]["depth_registration"] == p["depth"]["aligned"],
            "Orbbec 对齐模式不匹配",
        )
        return p["parameters"]
    a = {k: v for k, v in p["parameters"].items() if v is not None}
    if p["driver"] == "hikrobot":
        require(
            p["mode"] == "rgb"
            and a["adc_bits"] in (8, 12)
            and a["bayer_conversion"] in ("opencv", "mvs"),
            "海康模式错误",
        )
        for k in ("exposure_auto", "gain_auto", "white_balance_auto"):
            require(a[k] in ("Off", "Once", "Continuous"), k + " 需要带引号的自动模式")
        for k in ("exposure_time_us", "gain_db", "frame_rate"):
            require(numeric(a[k]), k + " 数值错误")
            a[k] = float(a[k])
        require(a["frame_rate"] >= 0 and a["exposure_time_us"] > 0, "帧率或曝光时间错误")
        require(isinstance(a["serial_number"], str), "序列号需使用字符串")
    else:
        require(p["driver"] == "realsense" and p["mode"] == "rgbd", "不支持的驱动或模式")
        if not a.get("serial_no"):
            a.pop("serial_no", None)
        for module in ("rgb_camera", "depth_module"):
            auto = a[module + ".enable_auto_exposure"]
            require(type(auto) is bool, "自动曝光需为布尔值")
            if auto:
                for option in ("exposure", "gain"):
                    a.pop(module + "." + option, None)
            else:
                value = a.get(module + ".exposure")
                require(numeric(value) and value > 0, module + " 手动曝光值缺失")
        if a.get("rgb_camera.enable_auto_white_balance"):
            a.pop("rgb_camera.white_balance", None)
        a.update(
            {
                "enable_color": True,
                "enable_depth": True,
                "enable_sync": True,
                "align_depth.enable": p["depth"]["aligned"],
            }
        )
    return a


def validate(config):
    require(
        config["version"] == 1
        and type(config["start_driver"]) is bool
        and type(config["reliable_input"]) is bool,
        "版本或开关错误",
    )
    p = config["profiles"][config["active"]]
    require(isinstance(p, dict), "相机配置必须是映射")
    require(p["mode"] in ("rgb", "rgbd"), "mode 应为 rgb 或 rgbd")
    h = config["health"]
    for k in ("timeout_s", "min_fps", "max_age_s", "min_depth_ratio"):
        require(numeric(h[k]) and h[k] >= 0, k + " 超出范围")
    require(h["timeout_s"] > 0 and h["min_depth_ratio"] <= 1, "健康阈值错误")
    root = config["output"]
    validate_full_topic_name(root)
    topics = {root + "/health", "/tf", "/tf_static"}
    streams = ["color"]
    if p["mode"] == "rgbd":
        streams.append("depth")
        d = p["depth"]
        require(
            type(d["aligned"]) is bool
            and all(numeric(d[k]) for k in ("min_m", "max_m", "scale_m"))
            and 0 <= d["min_m"] < d["max_m"]
            and d["scale_m"] > 0,
            "深度配置错误",
        )
        require(
            numeric(p["sync_ms"])
            and p["sync_ms"] >= 0
            and type(p["queue_size"]) is int
            and 1 <= p["queue_size"] <= 32,
            "配对设置错误",
        )
        if d["aligned"]:
            require(
                d["frame"] == p["color"]["frame"]
                and not d.get("info_topic")
                and d.get("k") is None,
                "已配准深度应使用彩色光学帧及彩色内参",
            )
        else:
            require(d.get("info_topic") or d.get("k") is not None, "未对齐时需要独立深度内参")
    for stream in streams:
        c = p[stream]
        frame(c["frame"])
        size = c.get("size")
        if size is not None:
            require(len(size) == 2 and all(type(x) is int and x > 0 for x in size), "分辨率无效")
        if c.get("k") is not None:
            require(size and not c.get("info_topic"), "手填内参需声明分辨率并关闭 info_topic")
            camera_info(c, *size)
        for name in [
            c["topic"],
            root + "/" + stream + "/image",
            root + "/" + stream + "/camera_info",
        ] + ([c["info_topic"]] if c.get("info_topic") else []):
            validate_full_topic_name(name)
            require(name not in topics, "话题冲突 " + name)
            topics.add(name)
    require(not config["start_driver"] or p["driver"] != "external", "external 需单独启动驱动")
    if config["start_driver"] and p["driver"] == "hikrobot":
        require(p["color"]["topic"] in ("/camera/image_raw", "/camera/image"), "海康驱动输出话题错误")
    if config["start_driver"] and p["driver"] == "realsense":
        expected_depth = (
            "aligned_depth_to_color/image_raw" if d["aligned"] else "depth/image_rect_raw"
        )
        require(d["topic"] == "/camera/camera/" + expected_depth, "RealSense 深度话题与对齐模式不匹配")
        require(p["color"]["topic"] == "/camera/camera/color/image_raw", "RealSense 彩色话题错误")
    driver_params(p)
    edges = transforms(p)
    if p["driver"] in sources.NATIVE:
        require(config["start_driver"], "原生采集要求 start_driver: true")
        if p["driver"] in ("auto", "aravis", "v4l2", "gentl") and (edges or p["color"].get("k")):
            require(
                p["parameters"].get("serial") or p["parameters"].get("device"),
                "应用设备标定时须指定 serial 或 device",
            )
    require(type(config.get("reconnect", True)) is bool, "reconnect 必须为布尔值")
    require(type(config.get("auto_rgbd", False)) is bool, "auto_rgbd 必须为布尔值")
    return p


def driver_command(p, folder):
    params = driver_params(p)
    if p["driver"] in sources.NATIVE:
        path = Path(folder) / "capture.yaml"
        path.write_text(yaml.safe_dump(p))
        return [sys.executable, str(Path(__file__).with_name("camera_sources.py")), str(path)]
    if p["driver"] == "orbbec":
        get_package_prefix("orbbec_camera")
        return ["ros2", "launch", "orbbec_camera", "gemini_330_series.launch.py"] + [
            k + ":=" + (str(v).lower() if type(v) is bool else str(v))
            for k, v in params.items()
            if v is not None
        ]
    if p["driver"] == "hikrobot":
        pkg, exe, node = "hikrobot_camera", "camera_node", "hikrobot_camera"
        remaps = []
    else:
        pkg, exe, node = "realsense2_camera", "realsense2_camera_node", "camera"
        remaps = ["-r", "__ns:=/camera"]
    path = Path(get_package_prefix(pkg)) / "lib" / pkg / exe
    require(path.is_file(), f"未找到 {path}")
    param_file = Path(folder) / "driver.yaml"
    param_file.write_text(yaml.safe_dump({"/**": {"ros__parameters": params}}))
    return [
        str(path),
        "--ros-args",
        "-r",
        "__node:=" + node,
        *remaps,
        "--params-file",
        str(param_file),
    ]


DECODE = {
    "bayer_rggb8": cv2.COLOR_BayerBG2BGR,
    "bayer_grbg8": cv2.COLOR_BayerGB2BGR,
    "bayer_bggr8": cv2.COLOR_BayerRG2BGR,
    "bayer_gbrg8": cv2.COLOR_BayerGR2BGR,
    "yuv422_yuy2": cv2.COLOR_YUV2BGR_YUY2,
    "yuv422": cv2.COLOR_YUV2BGR_UYVY,
    "yuyv": cv2.COLOR_YUV2BGR_YUY2,
    "uyvy": cv2.COLOR_YUV2BGR_UYVY,
}
cv2.setNumThreads(2)


def convert(m, stream, c):
    require(m.header.frame_id == c["frame"], "FRAME_MISMATCH")
    require(
        m.width and m.height and (not c.get("size") or c["size"] == [m.width, m.height]),
        "SIZE_MISMATCH",
    )
    if stream == "color" and m.encoding in DECODE:
        bayer = m.encoding.startswith("bayer")
        channels = 1 if bayer else 2
        require(
            (min(m.width, m.height) >= 3 if bayer else m.width % 2 == 0)
            and m.step >= channels * m.width
            and len(m.data) == m.height * m.step,
            "INVALID_LAYOUT",
        )
        view = np.ndarray(
            (m.height, m.width, channels), np.uint8, buffer=m.data, strides=(m.step, channels, 1)
        )
        pixels = cv2.cvtColor(view, DECODE[m.encoding])
        return (
            Image(
                header=m.header,
                width=m.width,
                height=m.height,
                encoding="bgr8",
                step=3 * m.width,
                data=array.array("B", pixels.tobytes()),
            ),
            1.0,
        )
    if stream == "color":
        require(m.encoding in ("rgb8", "bgr8", "rgba8", "bgra8", "mono8"), "COLOR_ENCODING")
        channels = {"rgb8": 3, "bgr8": 3, "rgba8": 4, "bgra8": 4, "mono8": 1}[m.encoding]
        dt = np.dtype("u1")
    else:
        require(m.encoding in ("16UC1", "32FC1"), "DEPTH_ENCODING")
        dt = np.dtype((">" if m.is_bigendian else "<") + ("u2" if m.encoding == "16UC1" else "f4"))
        channels = 1
    stride = dt.itemsize * channels
    require(m.step >= stride * m.width and len(m.data) == m.step * m.height, "INVALID_LAYOUT")
    if m.encoding == "bgr8":
        return m, 1.0
    data = np.ndarray(
        (m.height, m.width, channels), dt, buffer=m.data, strides=(m.step, stride, dt.itemsize)
    )
    if stream == "color":
        pixels = np.repeat(data, 3, axis=2) if channels == 1 else data[:, :, :3]
        if m.encoding.startswith("rgb"):
            pixels = pixels[:, :, ::-1]
        enc, ratio = "bgr8", 1.0
    else:
        pixels = data[:, :, 0].astype("<f4", copy=True)
        if m.encoding == "16UC1":
            pixels *= c["scale_m"]
        valid = np.isfinite(pixels) & (pixels > 0) & (pixels >= c["min_m"]) & (pixels <= c["max_m"])
        pixels[~valid] = np.nan
        ratio = float(valid.mean())
        enc = "32FC1"
    return (
        Image(
            header=m.header,
            height=m.height,
            width=m.width,
            encoding=enc,
            step=m.width * (3 if stream == "color" else 4),
            data=array.array("B", pixels.tobytes()),
        ),
        ratio,
    )


class Camera(Node):
    def __init__(self, config, p):
        super().__init__("uav_camera_adapter")
        self.p = p
        self.limits = config["health"]
        self.started = time.monotonic()
        self.last = {}
        self.stamps = {}
        self.errors = {}
        self.infos = {}
        self.output = {}
        self.queues = {}
        self.times = deque(maxlen=30)
        self.skew = 0.0
        self.ratio = 1.0
        self.drops = 0
        self.frames = 0
        self.calibrated = False
        self.rgbd = p["mode"] == "rgbd"
        self.aligned = self.rgbd and p["depth"]["aligned"]
        root = config["output"]
        qos = QoSProfile(
            depth=3,
            reliability=ReliabilityPolicy.RELIABLE
            if config["reliable_input"]
            else ReliabilityPolicy.BEST_EFFORT,
        )
        for key in ["color", "depth"] if self.rgbd else ["color"]:
            cfg = p[key]
            self.queues[key] = deque()
            self.output[key] = (
                self.create_publisher(Image, root + "/" + key + "/image", 2),
                self.create_publisher(CameraInfo, root + "/" + key + "/camera_info", 2),
            )
            self.create_subscription(
                Image, cfg["topic"], lambda m, k=key: self.input_image(k, m), qos
            )
            if cfg.get("info_topic"):
                self.create_subscription(
                    CameraInfo, cfg["info_topic"], lambda m, k=key: self.infos.update({k: m}), qos
                )
        edges = transforms(p)
        if edges:
            self.broadcaster = StaticTransformBroadcaster(self)
            for edge in edges:
                edge.header.stamp = self.get_clock().now().to_msg()
            self.broadcaster.sendTransform(edges)
        self.health = self.create_publisher(DiagnosticArray, root + "/health", 5)
        self.create_timer(0.2, self.report)

    def info(self, key, m):
        c = self.p[key]
        if c.get("info_topic"):
            i = self.infos.get(key)
            require(i is not None, "WAIT_INFO")
            require(
                (i.width, i.height, i.header.frame_id) == (m.width, m.height, m.header.frame_id),
                "INFO_MISMATCH",
            )
            require(
                np.isfinite(i.k).all()
                and np.isfinite(i.d).all()
                and np.isfinite(i.p).all()
                and np.isfinite(i.r).all()
                and i.k[0] >= 0
                and i.k[4] >= 0,
                "BAD_INFO",
            )
            i = copy.deepcopy(i)
        else:
            i = camera_info(c, m.width, m.height)
        i.header = m.header
        return i

    def input_image(self, key, m):
        now = time.monotonic()
        if key in self.last and now - self.last[key] > self.limits["timeout_s"]:
            for q in self.queues.values():
                q.clear()
            self.times.clear()
            self.stamps.pop(key, None)
        self.last[key] = now
        try:
            stamp = m.header.stamp.sec * 1000000000 + m.header.stamp.nanosec
            require(stamp > 0 and m.header.stamp.nanosec < 1000000000, "INVALID_STAMP")
            require(stamp > self.stamps.get(key, 0), "NON_INCREASING_STAMP")
            age = self.limits["max_age_s"]
            require(
                not age or abs(self.get_clock().now().nanoseconds - stamp) <= age * 1e9,
                "CLOCK_SKEW",
            )
            img, ratio = convert(m, key, self.p[key])
            info = None if key == "depth" and self.aligned else self.info(key, img)
            self.stamps[key] = stamp
            self.errors.pop(key, None)
            q = self.queues[key]
            q.append((stamp, img, info, ratio, now))
            while len(q) > self.p.get("queue_size", 1):
                q.popleft()
                self.drops += 1
            self.match(now)
        except (ValueError, cv2.error) as exc:
            self.errors[key] = str(exc)
            self.drops += 1

    def match(self, now):
        color = self.queues["color"]
        if self.rgbd:
            depth = self.queues["depth"]
            while color and depth:
                delta = color[0][0] - depth[0][0]
                if (
                    abs(delta) <= self.p["sync_ms"] * 1e6
                    and now - min(color[0][4], depth[0][4]) <= self.limits["timeout_s"]
                ):
                    break
                (color if delta < 0 else depth).popleft()
                self.drops += 1
            if not color or not depth:
                return
            self.skew = abs(delta) / 1e6
        _, rgb, ci, _, _ = color.popleft()
        batch = [("color", rgb, ci)]
        if self.rgbd:
            _, z, di, self.ratio, _ = depth.popleft()
            if self.aligned:
                require((rgb.width, rgb.height) == (z.width, z.height), "ALIGNED_SIZE_MISMATCH")
                di = copy.deepcopy(ci)
                di.header = z.header
            batch.append(("depth", z, di))
        self.calibrated = all(i.k[0] > 0 and i.k[4] > 0 for _, _, i in batch)
        for name, image, info in batch:
            images, infos = self.output[name]
            infos.publish(info)
            images.publish(image)
        self.frames += 1
        self.times.append(now)

    def report(self):
        now = time.monotonic()
        timeout = self.limits["timeout_s"]
        fps = (
            (len(self.times) - 1) / (self.times[-1] - self.times[0]) if len(self.times) > 1 else 0.0
        )
        if not self.times or now - self.times[-1] > timeout:
            fps = 0.0
        state, level = "OK", 0
        for name in self.queues:
            if now - self.last.get(name, self.started) > timeout:
                state, level = name + (":TIMEOUT" if name in self.last else ":NO_DATA"), 2
                break
            if name in self.errors:
                state, level = name + ":" + self.errors[name], 2
                break
        else:
            if now - (self.times[-1] if self.times else self.started) > timeout:
                state, level = "SYNC_TIMEOUT", 2
            elif not self.times:
                state, level = "WAITING", 1
            elif self.ratio < self.limits["min_depth_ratio"]:
                state, level = "LOW_DEPTH_RATIO", 2
            elif not self.calibrated:
                state, level = "UNCALIBRATED", 1
            elif len(self.times) > 2 and fps < self.limits["min_fps"]:
                state, level = "LOW_RATE", 1
        values = dict(
            frames=self.frames,
            drops=self.drops,
            fps=round(fps, 2),
            calibrated=self.calibrated,
            skew_ms=self.skew,
            valid_depth_ratio=round(self.ratio, 4),
        )
        status = DiagnosticStatus(
            name="uav_camera_adapter",
            hardware_id=self.p["driver"],
            message=state,
            level=bytes([level]),
            values=[KeyValue(key=k, value=str(v)) for k, v in values.items()],
        )
        msg = DiagnosticArray(status=[status])
        msg.header.stamp = self.get_clock().now().to_msg()
        self.health.publish(msg)


def stop_child(child):
    if not child or child.poll() is not None:
        return
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
        try:
            os.killpg(child.pid, sig)
            child.wait(timeout=2)
            return
        except ProcessLookupError:
            return
        except subprocess.TimeoutExpired:
            continue


def detect_profile(config, p):
    if p["driver"] != "auto" or not config.get("auto_rgbd"):
        return p
    if p["parameters"].get("serial") or p["parameters"].get("device"):
        return p
    devices = sources.depth_devices()
    if not devices:
        return p
    # Do not silently choose a depth camera over another visible camera.
    cmd = [
        sys.executable,
        str(Path(__file__).with_name("camera_sources.py")),
        "--list",
        "--ids-only",
    ]
    rgb = json.loads(subprocess.check_output(cmd, env=sources.env(), timeout=15))
    require(len(devices) == 1 and not rgb, "发现多台相机，请指定 active 或设备序列号")
    profile = devices[0]["profile"]
    selected = validate(dict(config, active=profile))
    require(selected["driver"] == devices[0]["driver"], "RGBD 预设与设备不匹配")
    require(
        not transforms(selected) and not selected["color"].get("k"), "带安装标定的 RGBD 请显式指定 active 和序列号"
    )
    print("USB 识别 RGBD", devices[0], flush=True)
    return selected


def rgbd_environment(driver):
    package = {"realsense": "realsense2_camera", "orbbec": "orbbec_camera"}[driver]
    # Prefer an already sourced ROS installation. Fall back to the user-local bundle.
    from ament_index_python.packages import PackageNotFoundError

    try:
        get_package_prefix(package)
        return
    except PackageNotFoundError:
        pass
    base = sources.ROOT / "rgbd"
    prefix = base / "opt/ros/humble"
    require(
        (prefix / "share" / package).is_dir(),
        f"缺少 {package}，请执行 ./scripts/setup_camera_sources.sh --rgbd 或加载驱动环境",
    )
    for key, path in (
        ("AMENT_PREFIX_PATH", prefix),
        ("LD_LIBRARY_PATH", prefix / "lib"),
        ("LD_LIBRARY_PATH", prefix / "lib" / sysconfig.get_config_var("MULTIARCH")),
        ("PYTHONPATH", base / "usr/lib/python3/dist-packages"),
        ("PYTHONPATH", prefix / "local/lib/python3.10/dist-packages"),
    ):
        os.environ[key] = str(path) + (":" + os.environ[key] if os.environ.get(key) else "")


def run(config, p, view=False):
    if config["start_driver"] and p["driver"] in ("realsense", "orbbec"):
        rgbd_environment(p["driver"])
    viewer = None
    child = None
    node = None
    retry_at = 0.0
    with tempfile.TemporaryDirectory() as folder:
        cmd = driver_command(p, folder) if config["start_driver"] else None
        if (
            (
                p["driver"] in sources.NATIVE
                or (p["driver"] == "hikrobot" and config["start_driver"])
            )
            and not any(
                k in os.environ
                for k in (
                    "FASTRTPS_DEFAULT_PROFILES_FILE",
                    "FASTDDS_DEFAULT_PROFILES_FILE",
                    "SKIP_DEFAULT_XML",
                )
            )
            and not any(
                Path(f).exists()
                for f in ("DEFAULT_FASTRTPS_PROFILES.xml", "DEFAULT_FASTDDS_PROFILES.xml")
            )
        ):
            os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"] = str(
                Path(get_package_share_directory("uav_camera_adapter"))
                / "config/fastdds_camera.xml"
            )
        rclpy.init(args=[])
        try:
            node = Camera(config, p)
            if view:
                viewer = subprocess.Popen(
                    [
                        "ros2",
                        "run",
                        "rqt_image_view",
                        "rqt_image_view",
                        config["output"] + "/color/image",
                    ],
                    start_new_session=True,
                )
            while rclpy.ok():
                if viewer is not None and viewer.poll() is not None:
                    require(viewer.returncode == 0, "rqt_image_view 已异常退出，请检查桌面环境")
                    break
                now = time.monotonic()
                if child:
                    stalled = now - max(
                        started, min(node.last.get(key, 0) for key in node.queues)
                    ) > max(10, 3 * node.limits["timeout_s"])
                    if child.poll() is not None or stalled:
                        stop_child(child)
                        child = None
                        if not config.get("reconnect", True):
                            raise RuntimeError("驱动退出或断流")
                        node.get_logger().warning("驱动退出或断流，2 秒后重新发现")
                        node.infos.clear()
                        node.last.clear()
                        node.calibrated = False
                        node.skew = 0.0
                        node.stamps.clear()
                        node.times.clear()
                        node.errors.clear()
                        for q in node.queues.values():
                            q.clear()
                        retry_at = now + 2
                if cmd and not child and now >= retry_at:
                    started = now
                    child = subprocess.Popen(
                        cmd,
                        start_new_session=True,
                        env=sources.env() if p["driver"] in sources.NATIVE else None,
                    )
                rclpy.spin_once(node, timeout_sec=0.1)
        finally:
            stop_child(viewer)
            stop_child(child)
            if node:
                node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("yaml", type=Path, nargs="?")
    parser.add_argument("--list", action="store_true", help="列出通用相机与采集能力")
    parser.add_argument("--cti", help="枚举指定 GenTL producer")
    parser.add_argument("--run", action="store_true")
    parser.add_argument("--view", action="store_true", help="运行时打开 rqt 图像预览")
    args = parser.parse_args()
    if args.list:
        cmd = [sys.executable, str(Path(__file__).with_name("camera_sources.py")), "--list"]
        if args.cti:
            cmd += ["--cti", args.cti]
        sys.exit(subprocess.call(cmd, env=sources.env()))
    if not args.yaml:
        parser.error("需要 YAML 配置路径")
    try:
        config = yaml.safe_load(args.yaml.read_text())
        p = validate(config)
        if args.run:
            p = detect_profile(config, p)
        print(
            "配置通过",
            config["active"],
            p["driver"],
            p["mode"],
            "启动驱动",
            config["start_driver"],
            "静态 TF 数量",
            len(transforms(p)),
            flush=True,
        )
        if not p["color"].get("info_topic") and p["color"].get("k") is None:
            print("未提供彩色内参，将输出未标定 CameraInfo (K[0]=0)", flush=True)
        if args.run:
            run(config, p, args.view)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except (
        OSError,
        subprocess.SubprocessError,
        AttributeError,
        yaml.YAMLError,
        KeyError,
        ValueError,
        TypeError,
        RuntimeError,
        OverflowError,
    ) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()

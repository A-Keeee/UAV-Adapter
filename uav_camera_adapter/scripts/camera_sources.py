#!/usr/bin/python3
"""Isolated capture process. No vendor-specific API on the Aravis path."""
import argparse
import array
import contextlib
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import sysconfig
import time

import cv2
import numpy as np
import yaml

ROOT = Path.home() / ".local/opt/uav_camera"
NATIVE = {"auto", "aravis", "v4l2", "gentl", "rtsp"}
BAYER = {
    "BayerRG8": "bayer_rggb8",
    "BayerGR8": "bayer_grbg8",
    "BayerGB8": "bayer_gbrg8",
    "BayerBG8": "bayer_bggr8",
}
FORMATS = {
    **BAYER,
    "Mono8": "mono8",
    "RGB8": "rgb8",
    "RGB8Packed": "rgb8",
    "BGR8": "bgr8",
    "BGR8Packed": "bgr8",
    "YUV422Packed": "yuv422",
    "YUV422_YUYV_Packed": "yuv422_yuy2",
}


def env():
    e = os.environ.copy()
    lib = ROOT / "usr/lib" / sysconfig.get_config_var("MULTIARCH")
    for key, path in [
        ("LD_LIBRARY_PATH", lib),
        ("GI_TYPELIB_PATH", lib / "girepository-1.0"),
        ("PATH", ROOT / "usr/bin"),
    ]:
        if path.exists():
            e[key] = str(path) + (":" + e[key] if e.get(key) else "")
    return e


def aravis():
    import gi

    gi.require_version("Aravis", "0.8")
    from gi.repository import Aravis

    return Aravis


def ar_devices():
    a = aravis()
    a.update_device_list()
    return [
        dict(
            driver="aravis",
            id=a.get_device_id(i),
            serial=a.get_device_serial_nbr(i),
            model=a.get_device_model(i),
            protocol=a.get_device_protocol(i),
        )
        for i in range(a.get_n_devices())
    ]


def ctl(dev, *args):
    return subprocess.check_output(
        ["v4l2-ctl", "-d", dev, *args],
        text=True,
        timeout=4,
        env=dict(os.environ, LC_ALL="C"),
        stderr=subprocess.STDOUT,
    )


def depth_devices(root=Path("/sys/bus/usb/devices")):
    devices = []
    for dev in root.glob("*"):
        try:
            vid = (dev / "idVendor").read_text().strip()
            if vid not in ("8086", "2bc5"):
                continue
            pid = (dev / "idProduct").read_text().strip()
            model = (dev / "product").read_text().strip() if (dev / "product").exists() else ""
            if vid == "8086" and (pid == "0b3a" or "d435i" in model.lower()):
                profile, driver = "d435i", "realsense"
            elif vid == "2bc5" and pid in ("0800", "0804"):
                profile, driver = "gemini335", "orbbec"
            else:
                continue
            serial = (dev / "serial").read_text().strip() if (dev / "serial").exists() else ""
            devices.append(
                dict(driver=driver, model=model, serial=serial, id=dev.name, profile=profile)
            )
        except OSError:
            continue
    return devices


def videos():
    result = []
    for path in sorted(Path("/sys/class/video4linux").glob("video*")):
        target = path.resolve()
        if (path / "device/driver").resolve().name != "uvcvideo":
            continue
        usb = next((d for d in target.parents if (d / "idVendor").exists()), None)
        if not usb:
            continue
        # A depth device's infrared and RGB endpoints are not independent webcams.
        if (usb / "idVendor").read_text().strip() in ("8086", "2bc5", "03e7"):
            continue
        dev = "/dev/" + path.name
        try:
            if "Video Capture" not in ctl(dev, "--list-formats-ext"):
                continue
        except (OSError, subprocess.SubprocessError) as exc:
            print("V4L2 query failed", dev, exc, file=sys.stderr)
            continue
        serial = (usb / "serial").read_text().strip() if (usb / "serial").exists() else ""
        result.append(
            dict(driver="v4l2", id=dev, serial=serial, model=(path / "name").read_text().strip())
        )
    return result


def discover(kind):
    devices = []
    if kind in ("auto", "aravis"):
        try:
            devices += ar_devices()
        except (ImportError, ValueError) as e:
            if kind == "aravis":
                raise
            print("Aravis unavailable:", e, file=sys.stderr)
    if kind in ("auto", "v4l2"):
        devices += videos()
    return devices


def select(devices, cfg):
    matches = [
        d
        for d in devices
        if (not cfg.get("serial") or d["serial"] == cfg["serial"])
        and (
            not cfg.get("device")
            or d["id"] == os.path.realpath(cfg["device"])
            or d["id"] == cfg["device"]
        )
    ]
    if not matches:
        raise RuntimeError("NO_DEVICE: no matching camera")
    if len(matches) > 1:
        raise RuntimeError("AMBIGUOUS: specify serial or device")
    return matches[0]


def capabilities(c):
    result = {"formats": list(c.dup_available_pixel_formats_as_strings())}
    for k, kind in FEATURES.items():
        try:
            value = getattr(c, "get_" + kind)(k)
            result[k] = dict(value=value)
            if kind in ("integer", "float"):
                result[k]["range"] = list(getattr(c, "get_" + kind + "_bounds")(k))
        except Exception:
            pass
    return result


FEATURES = {
    "PixelFormat": "string",
    "Width": "integer",
    "Height": "integer",
    "AcquisitionMode": "string",
    "TriggerMode": "string",
    "ExposureMode": "string",
    "ExposureAuto": "string",
    "ExposureTime": "float",
    "GainAuto": "string",
    "Gain": "float",
    "BalanceWhiteAuto": "string",
    "AcquisitionFrameRateEnable": "boolean",
    "AcquisitionFrameRate": "float",
}


def configure(cfg, formats, get, set_value, stack):
    params = cfg.get("features") or {}
    prefs = cfg.get("formats") or list(FORMATS)
    fmt = next((f for f in prefs if f in formats and f in FORMATS), None)
    if not fmt:
        raise ValueError(f"Unsupported pixel formats: {formats}")

    def restore(k, v):
        try:
            set_value(k, v)
        except Exception as exc:
            print("restore failed", k, exc, file=sys.stderr)

    for k in FEATURES:
        v = fmt if k == "PixelFormat" else params.get(k)
        if v is None:
            continue
        old = get(k)
        if old != v:
            if k in ("ExposureAuto", "GainAuto") and old == "Off":
                manual = "Gain" if k == "GainAuto" else "ExposureTime"
                stack.callback(restore, manual, get(manual))
            set_value(k, v)
            stack.callback(restore, k, old)
        print(k, get(k), flush=True)
    return FORMATS[get("PixelFormat")]


def for_model(cfg, device):
    defaults = cfg.get("model_features", {}).get(device["model"], {})
    return dict(cfg, features={**defaults, **(cfg.get("features") or {})})


def arv_stream(device, cfg):
    a = aravis()
    c = a.Camera.new(device["id"])
    if device["protocol"].startswith("USB") and cfg.get("async_usb", True):
        c.uv_set_usb_mode(a.UvUsbMode.ASYNC)

    def get(k):
        return getattr(c, "get_" + FEATURES[k])(k)

    def put(k, v):
        getattr(c, "set_" + FEATURES[k])(k, v)

    with contextlib.ExitStack() as stack:
        encoding = configure(cfg, c.dup_available_pixel_formats_as_strings(), get, put, stack)
        stream = c.create_stream(None, None)
        for _ in range(8):
            stream.push_buffer(a.Buffer.new_allocate(c.get_payload()))
        c.start_acquisition()
        stack.callback(c.stop_acquisition)
        failures = 0
        while True:
            b = stream.timeout_pop_buffer(1500000)
            if b is None:
                raise RuntimeError("Aravis frame timeout")
            try:
                if b.get_status() != a.BufferStatus.SUCCESS:
                    failures += 1
                    if failures >= 8:
                        raise RuntimeError(str(b.get_status()))
                    continue
                failures = 0
                yield b.get_image_width(), b.get_image_height(), encoding, b.get_data()
            finally:
                stream.push_buffer(b)


def gentl(cfg, listing=False):
    sys.path.append(str(ROOT / "python"))
    from harvesters.core import Harvester

    with contextlib.ExitStack() as stack:
        h = Harvester()
        stack.callback(h.reset)
        h.add_file(cfg["cti"], check_existence=True, check_validity=True)
        h.update()
        devices = [
            dict(driver="gentl", id=x.id_, serial=x.serial_number, model=x.model)
            for x in h.device_info_list
        ]
        if listing:
            print(json.dumps(devices, ensure_ascii=False, indent=2))
            return
        selected = select(devices, cfg)
        print(selected, flush=True)
        # Harvesters installs its own SIGINT hook which destroys the handle mid-fetch.
        previous = signal.getsignal(signal.SIGINT)
        try:
            ia = h.create(devices.index(selected))
        finally:
            signal.signal(signal.SIGINT, previous)
        stack.callback(ia.destroy)
        tree = ia.remote_device.node_map
        enc = configure(
            for_model(cfg, selected),
            tree.PixelFormat.symbolics,
            lambda k: getattr(tree, k).value,
            lambda k, v: setattr(getattr(tree, k), "value", v),
            stack,
        )
        ia.start()
        stack.callback(ia.stop)
        while True:
            with ia.fetch(timeout=2.0) as b:
                x = b.payload.components[0]
                if FORMATS.get(x.data_format) != enc:
                    raise ValueError("GenTL pixel format changed")
                yield x.width, x.height, enc, x.data.tobytes()


def video(source, cfg, rtsp):
    if rtsp:
        cap = cv2.VideoCapture(
            source,
            cv2.CAP_FFMPEG,
            [cv2.CAP_PROP_OPEN_TIMEOUT_MSEC, 4000, cv2.CAP_PROP_READ_TIMEOUT_MSEC, 3000],
        )
    else:
        cap = cv2.VideoCapture(source, cv2.CAP_V4L2)
    try:
        if not cap.isOpened():
            raise RuntimeError("Video source open failed")
        if not rtsp:
            if cfg.get("fourcc"):
                cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*cfg["fourcc"]))
            for prop, k in [
                (cv2.CAP_PROP_FRAME_WIDTH, "width"),
                (cv2.CAP_PROP_FRAME_HEIGHT, "height"),
                (cv2.CAP_PROP_FPS, "fps"),
            ]:
                if cfg.get(k):
                    cap.set(prop, cfg[k])
            for k, v in cfg.get("controls", {}).items():
                ctl(source, "--set-ctrl", f"{k}={v}")
                print(ctl(source, "--get-ctrl", k).strip(), flush=True)
            print("V4L2 actual width, height, fps:", [cap.get(x) for x in (3, 4, 5)], flush=True)
        while True:
            ok, img = cap.read()
            if not ok or img.ndim != 3 or img.shape[2] != 3:
                raise RuntimeError("Video read failed")
            yield img.shape[1], img.shape[0], "bgr8", img.tobytes()
    finally:
        cap.release()


def capture(p):
    backend = p["driver"]
    cfg = p["parameters"]
    if backend == "rtsp":
        url = os.environ.get(cfg["url_env"], "")
        if not url.startswith(("rtsp://", "rtsps://")):
            raise ValueError("Set the configured RTSP environment variable")
        return video(url, cfg, True)
    if backend == "gentl":
        return gentl(cfg)
    device = select(discover(backend), cfg)
    print("Connected", device, flush=True)
    if device["driver"] == "aravis":
        return arv_stream(device, for_model(cfg, device))
    return video(device["id"], cfg, False)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("profile", nargs="?")
    parser.add_argument("--list", action="store_true")
    parser.add_argument("--cti")
    parser.add_argument("--ids-only", action="store_true")
    args = parser.parse_args()
    if args.list:
        if args.cti:
            list(gentl({"cti": args.cti}, True))
            return
        devices = discover("auto")
        if args.ids_only:
            print(json.dumps(devices))
            return
        for dev in devices:
            try:
                if dev["driver"] == "aravis":
                    dev.update(capabilities(aravis().Camera.new(dev["id"])))
                else:
                    dev["formats_and_controls"] = ctl(
                        dev["id"], "--list-formats-ext", "--list-ctrls"
                    )
            except Exception as exc:
                dev["query_error"] = str(exc)
        print(json.dumps(devices + depth_devices(), ensure_ascii=False, indent=2))
        return
    import rclpy
    from sensor_msgs.msg import Image

    p = yaml.safe_load(Path(args.profile).read_text())
    from rclpy.signals import SignalHandlerOptions

    stopping = False

    def shutdown(*_):
        nonlocal stopping
        stopping = True

    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, shutdown)
    signal.signal(signal.SIGTERM, shutdown)
    node = rclpy.create_node("uav_camera_capture")
    pub = node.create_publisher(Image, p["color"]["topic"], 2)
    try:
        with contextlib.closing(capture(p)) as frames:
            for w, h, enc, data in frames:
                if stopping or not rclpy.ok():
                    break
                if w <= 0 or h <= 0 or len(data) % h:
                    raise RuntimeError("INVALID_LAYOUT: unexpected frame size")
                m = Image(
                    width=w,
                    height=h,
                    encoding=enc,
                    step=len(data) // h,
                    data=array.array("B", data),
                )
                m.header.frame_id = p["color"]["frame"]
                m.header.stamp = node.get_clock().now().to_msg()
                pub.publish(m)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
    except Exception as e:
        print("camera capture:", e, file=sys.stderr)
        sys.exit(1)

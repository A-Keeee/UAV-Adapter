"""ROS loopback tests, no cameras or vendor SDK required."""
import copy
from pathlib import Path
import struct
import sys
import time
import unittest
from unittest.mock import patch
import tempfile

import numpy as np
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo
from diagnostic_msgs.msg import DiagnosticArray
from tf2_msgs.msg import TFMessage
import yaml

root = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(root / "scripts"))
import camera_profile as cp


def image(frame, stamp, encoding="rgb8", buf=b"\x01\x02\x03\x04\x05\x06", big=0):
    m = Image(width=2, height=1, encoding=encoding, is_bigendian=big, step=len(buf), data=buf)
    m.header.frame_id = frame
    m.header.stamp.sec, m.header.stamp.nanosec = divmod(stamp * 1000000, 1000000000)
    return m


class Check(unittest.TestCase):
    def setUp(self):
        self.cfg = yaml.safe_load((root / "config/camera.yaml").read_text())
        self.cfg.update(active="hik", start_driver=False)
        self.hik = self.cfg["profiles"]["hik"]
        self.rs = self.cfg["profiles"]["d435i"]
        self.cfg["health"].update(timeout_s=0.7, min_fps=0)
        self.out = {}
        self.cal = dict(
            k=[200, 0, 1, 0, 201, 0.5, 0, 0, 1], size=[2, 1], model="plumb_bob", d=[0] * 5
        )

    def test_presets(self):
        self.cfg["start_driver"] = True
        self.cfg["profiles"]["gentl"]["parameters"]["cti"] = __file__
        for key in self.cfg["profiles"]:
            with self.subTest(key):
                self.cfg["active"] = key
                cp.validate(self.cfg)
        self.cfg["active"] = "auto"
        p = cp.validate(self.cfg)
        with patch.object(
            cp.sources, "depth_devices", return_value=[dict(profile="d435i", driver="realsense")]
        ), patch.object(cp.subprocess, "check_output", return_value=b"[]") as identify:
            self.assertIs(cp.detect_profile(self.cfg, p), self.rs)
            identify.return_value = b"[{}]"
            with self.assertRaises(ValueError):
                cp.detect_profile(self.cfg, p)
        p["color"].update(self.cal)
        with self.assertRaises(ValueError):
            cp.validate(self.cfg)
        p["parameters"]["serial"] = "abc"
        cp.validate(self.cfg)

    def test_discovery(self):
        devices = [dict(id="a", serial="s1"), dict(id="b", serial="s2")]
        self.assertEqual(cp.sources.select(devices, {"serial": "s2"}), devices[1])
        for cfg in ({}, {"device": "absent"}):
            with self.assertRaises(RuntimeError):
                cp.sources.select(devices, cfg)
        with tempfile.TemporaryDirectory() as folder:
            d = Path(folder) / "usb1"
            d.mkdir()
            (d / "idVendor").write_text("2bc5")
            (d / "idProduct").write_text("0800")
            self.assertEqual(cp.sources.depth_devices(d.parent)[0]["profile"], "gemini335")

    def test_bayer_yuv(self):
        for enc, offsets in [
            ("rggb", (0, 0)),
            ("grbg", (0, 1)),
            ("gbrg", (1, 0)),
            ("bggr", (1, 1)),
        ]:
            buf = np.zeros((6, 8), np.uint8)
            buf[offsets[0] :: 2, offsets[1] :: 2] = 255
            m = image("rgb", 1, "bayer_" + enc + "8", buf.tobytes())
            m.width, m.height, m.step = 6, 6, 8
            result, _ = cp.convert(m, "color", {"frame": "rgb"})
            self.assertEqual(bytes(result.data), bytes([0, 0, 255]) * 36)
        for enc, buf in [("yuv422_yuy2", [16, 128, 235, 128]), ("yuv422", [128, 16, 128, 235])]:
            m = image("rgb", 1, enc, bytes(buf))
            result, _ = cp.convert(m, "color", {"frame": "rgb"})
            self.assertEqual(bytes(result.data), bytes([0, 0, 0, 255, 255, 255]))

    def test_features(self):
        import contextlib

        original = dict(
            PixelFormat="Mono8",
            Gain=1.0,
            GainAuto="Off",
            AcquisitionFrameRateEnable=False,
            AcquisitionFrameRate=80.0,
        )
        values = original.copy()

        def write(k, v):
            if k == "AcquisitionFrameRate":
                self.assertTrue(values["AcquisitionFrameRateEnable"])
            values[k] = v

        with contextlib.ExitStack() as stack:
            enc = cp.sources.configure(
                dict(
                    features={
                        "AcquisitionFrameRate": 30.0,
                        "AcquisitionFrameRateEnable": True,
                        "GainAuto": "Continuous",
                    }
                ),
                ["BayerRG8", "Mono8"],
                values.get,
                write,
                stack,
            )
            values["Gain"] = 2.0
            self.assertEqual(enc, "bayer_rggb8")
        self.assertEqual(original, values)

    def test_uvc(self):
        with patch.object(cp.cv2, "VideoCapture") as open_camera:
            cap = open_camera.return_value
            cap.read.return_value = True, np.zeros((2, 4, 3), np.uint8)
            stream = cp.sources.video("/dev/video42", {"fourcc": "MJPG"}, False)
            self.assertEqual(next(stream)[:3], (4, 2, "bgr8"))
            stream.close()
            cap.release.assert_called_once()
            cap.set.assert_called_once_with(
                cp.cv2.CAP_PROP_FOURCC, cp.cv2.VideoWriter_fourcc(*"MJPG")
            )

    def test_invalid(self):
        for key, value in [("size", [0, 1]), ("topic", "/uav/camera/color/image"), ("k", [0] * 9)]:
            c = copy.deepcopy(self.cfg)
            c["profiles"]["hik"]["color"][key] = value
            with self.assertRaises(ValueError):
                cp.validate(c)
        self.hik["mount"]["translation_m"] = [0, 0, 0]
        with self.assertRaises(ValueError):
            cp.validate(self.cfg)
        self.cfg["active"] = "d435i"
        self.rs["depth"]["scale_m"] = 0
        with self.assertRaises(ValueError):
            cp.validate(self.cfg)

    def test_driver(self):
        for name, p, exe in [
            ("hikrobot_camera", self.hik, "camera_node"),
            ("realsense2_camera", self.rs, "realsense2_camera_node"),
        ]:
            with tempfile.TemporaryDirectory() as folder, patch.object(
                cp, "get_package_prefix", return_value=folder
            ):
                target = Path(folder) / "lib" / name / exe
                target.parent.mkdir(parents=True)
                target.touch()
                command = cp.driver_command(p, folder)
                params = yaml.safe_load(Path(command[-1]).read_text())["/**"]["ros__parameters"]
                self.assertEqual(command[0], str(target))
                if p == self.hik:
                    self.assertEqual(params["exposure_time_us"], 5000.0)
                    self.assertEqual(params["exposure_auto"], "Off")
                else:
                    self.assertTrue(params["align_depth.enable"])
                    self.assertNotIn("rgb_camera.exposure", params)
                    p["parameters"].update(
                        {"rgb_camera.enable_auto_exposure": False, "rgb_camera.exposure": 120}
                    )
                    self.assertEqual(cp.driver_params(p)["rgb_camera.exposure"], 120)

    def start(self):
        p = cp.validate(self.cfg)
        self.cam = cp.Camera(self.cfg, p)
        self.addCleanup(self.cam.destroy_node)
        self.peer = rclpy.create_node("input_test")
        self.addCleanup(self.peer.destroy_node)
        self.pub = {}

        def sub(key, kind, topic, qos=10):
            self.out[key] = []
            self.peer.create_subscription(kind, topic, self.out[key].append, qos)

        sub(
            "tf",
            TFMessage,
            "/tf_static",
            QoSProfile(depth=5, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        sub("health", DiagnosticArray, "/uav/camera/health")
        for key in self.cam.queues:
            self.pub[key] = self.peer.create_publisher(
                Image, p[key]["topic"], qos_profile_sensor_data
            )
            if p[key].get("info_topic"):
                self.pub[key + "_info"] = self.peer.create_publisher(
                    CameraInfo, p[key]["info_topic"], qos_profile_sensor_data
                )
            sub(key, Image, "/uav/camera/" + key + "/image")
            sub(key + "_info", CameraInfo, "/uav/camera/" + key + "/camera_info")
        self.wait(
            lambda: self.out["health"]
            and all(x.get_subscription_count() for x in self.pub.values())
        )

    def wait(self, condition):
        end = time.monotonic() + 4
        while not condition():
            self.assertLess(time.monotonic(), end, str(self.cam.errors))
            rclpy.spin_once(self.cam, timeout_sec=0.005)
            rclpy.spin_once(self.peer, timeout_sec=0.005)

    def state(self, expected):
        self.wait(
            lambda: self.out["health"] and self.out["health"][-1].status[0].message == expected
        )

    def test_uncalibrated(self):
        self.hik["color"]["size"] = [2, 1]
        self.start()
        frame = self.hik["color"]["frame"]
        self.pub["color"].publish(image(frame, 100, "bgr8"))
        self.state("UNCALIBRATED")
        self.assertEqual(self.out["color_info"][0].k[0], 0)
        self.assertFalse(self.out["tf"])
        self.pub["color"].publish(image(frame, 101, "bgr8", b"123"))
        self.state("color:INVALID_LAYOUT")

    def test_rgb(self):
        p = self.hik
        p["color"].update(self.cal)
        p["mount"].update(translation_m=[0.05, 0, 0], quaternion_xyzw=[0, 0, 0, 1])
        self.start()
        self.wait(lambda: self.out["tf"])
        self.assertAlmostEqual(self.out["tf"][-1].transforms[0].transform.translation.x, 0.05)
        self.pub["color"].publish(image("wrong", 10))
        self.state("color:FRAME_MISMATCH")
        self.assertFalse(self.out["color"])
        self.pub["color"].publish(image(p["color"]["frame"], 20))
        self.wait(lambda: self.out["color_info"] and self.out["color"])
        self.assertEqual(self.out["color_info"][0].p[5], 201)
        self.assertEqual(list(self.out["color"][0].data), [3, 2, 1, 6, 5, 4])
        self.state("OK")
        self.state("color:TIMEOUT")
        self.pub["color"].publish(image(p["color"]["frame"], 30))
        self.state("OK")

    def test_rgbd(self):
        self.cfg["active"] = "d435i"
        frame = self.rs["color"]["frame"]
        self.start()
        info = cp.camera_info(self.cal, 2, 1)
        info.header.frame_id = frame
        self.pub["color_info"].publish(info)
        self.wait(lambda: self.cam.infos)
        self.pub["color"].publish(image(frame, 100))
        self.pub["depth"].publish(
            image(frame, 155, "16UC1", struct.pack(">HH", 1500, 0) + b"xx", 1)
        )
        self.wait(lambda: self.cam.drops)
        self.assertFalse(self.out["color"])
        self.pub["color"].publish(image(frame, 160))
        self.wait(lambda: self.out["depth_info"] and self.out["color"] and self.out["depth"])
        z = self.out["depth"][0]
        self.assertEqual(z.encoding, "32FC1")
        self.assertEqual(z.header.stamp.nanosec, 155000000)
        self.assertEqual(self.out["depth_info"][0].header, z.header)
        self.assertEqual(self.out["depth_info"][0].k[0], 200)
        np.testing.assert_allclose(np.frombuffer(z.data, "<f4"), [1.5, np.nan])
        self.state("OK")
        self.pub["depth"].publish(image(frame, 200, "32FC1", struct.pack("<ff", -1, 50)))
        self.pub["color"].publish(image(frame, 200))
        self.state("LOW_DEPTH_RATIO")

    def test_unaligned(self):
        self.cfg["active"] = "d435i"
        p = self.rs
        p["depth"].update(
            self.cal, frame="camera_depth_optical_frame", aligned=False, topic="/fixture/depth"
        )
        p["color"].update(copy.deepcopy(self.cal), info_topic=None)
        p["color"]["k"][0] = 222
        p["color_T_depth"].update(
            mode="publish", translation_m=[0.02, 0, 0], quaternion_xyzw=[0, 0, 0, 1]
        )
        self.start()
        self.pub["color"].publish(image(p["color"]["frame"], 100))
        self.pub["depth"].publish(
            image(p["depth"]["frame"], 100, "32FC1", struct.pack("<ff", 0.5, 2))
        )
        self.wait(lambda: self.out["depth_info"] and self.out["color_info"] and self.out["tf"])
        self.assertEqual(self.out["depth_info"][0].k[0], 200)
        self.assertEqual(self.out["color_info"][0].k[0], 222)
        np.testing.assert_allclose(np.frombuffer(self.out["depth"][0].data, "<f4"), [0.5, 2])


if __name__ == "__main__":
    rclpy.init(args=[])
    try:
        unittest.main(verbosity=2)
    finally:
        rclpy.shutdown()

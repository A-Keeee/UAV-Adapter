"""End-to-end profile, transient static TF, watchdog and YAML-only switch."""
import math
import os
from pathlib import Path
import shutil
import struct
import subprocess
import sys
import tempfile
import time

import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from diagnostic_msgs.msg import DiagnosticArray
from sensor_msgs.msg import PointCloud2, PointField
from tf2_msgs.msg import TFMessage
import yaml

ROOT = Path(__file__).resolve().parents[1]


def exercise(folder, index):
    cfg = yaml.safe_load((ROOT / 'config/lidar.yaml').read_text())
    frame = f'laser_{index}'
    cfg['adapter']['input'] = '/' + frame + '/in'
    cfg['cloud'].update(frame_id=frame, rate_hz=10)
    cfg['health'].update(timeout_s=0.65, min_valid_ratio=0.75, max_age_s=2.)
    cfg['navigation'].update(origin_frame=frame, base_T_origin=dict(
        translation_m=[index, 0, 0.2], quaternion_xyzw=[0, 0, 0, 1]))
    cfg['static_tf']['imu'] = 'publish'
    cfg['localization']['imu'].update(frame_id='imu_' + frame, imu_T_origin=dict(
        translation_m=[1, 0, 0], quaternion_xyzw=[0, 0, math.sqrt(.5), math.sqrt(.5)]))
    profile = folder / 'test.yaml'
    command = [str(folder / 'lidar_profile'), str(profile)]
    if index == 1:
        for key, bad in [('translation_m', [1, 2]), ('quaternion_xyzw', [0]*4),
                         ('translation_m', [1, 2, math.nan])]:
            values = cfg['navigation']['base_T_origin']
            old, values[key] = values[key], bad
            profile.write_text(yaml.safe_dump(cfg))
            result = subprocess.run(command, capture_output=True)
            assert result.returncode == 2 and b'base_T_origin' in result.stderr
            values[key] = old
    if index == 2:
        cfg['static_tf'].update(base='external', imu='external')
    profile.write_text(yaml.safe_dump(cfg))
    proc = subprocess.Popen(command + ['--run'])
    node = rclpy.create_node('profile_reader_' + frame)
    states, frames, outputs = [], {}, []
    pub = node.create_publisher(PointCloud2, cfg['adapter']['input'], qos_profile_sensor_data)
    node.create_subscription(DiagnosticArray, '/lidar/health',
                             lambda m: states.append(m.status[0].message), 10)
    node.create_subscription(PointCloud2, '/lidar/points', outputs.append, 10)
    m = PointCloud2(height=1, width=2, point_step=12, row_step=24)
    m.header.frame_id = frame
    m.fields = [PointField(name=k, datatype=7, count=1, offset=i*4) for i, k in enumerate('xyz')]
    normal = struct.pack('=6f', 1., 2., 3., 4., 5., 6.)
    m.data = normal

    def wait(condition, send=False, interval=.05, stamp=True):
        start = time.monotonic()
        next_send = start
        while not condition():
            now = time.monotonic()
            assert proc.poll() is None and now-start < 5, (states[-6:], frames)
            if send and now >= next_send:
                if stamp:
                    m.header.stamp = node.get_clock().now().to_msg()
                pub.publish(m)
                next_send = now + interval
            rclpy.spin_once(node, timeout_sec=.01)

    def check(state, send=True, **kwargs):
        states.clear()
        wait(lambda: state in states, send, **kwargs)

    try:
        check('NO_DATA', False)
        node.create_subscription(TFMessage, '/tf_static',
            lambda msg: frames.update({t.child_frame_id: t for t in msg.transforms}),
            QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        if index == 1:
            wait(lambda: len(frames) == 2)
            assert frames[frame].header.frame_id == 'base_link'
            assert frames[frame].transform.translation.x == index
            imu = frames['imu_' + frame]
            assert imu.header.frame_id == frame
            assert abs(imu.transform.translation.y - 1) < 1e-6
            assert abs(imu.transform.rotation.z + math.sqrt(.5)) < 1e-6
        check('OK')
        assert outputs[-1].header.frame_id == frame
        if index == 2:
            assert not frames
            return
        m.header.frame_id = 'wrong'
        check('FRAME_MISMATCH')
        assert all(o.header.frame_id == frame for o in outputs)
        m.header.frame_id = frame
        m.row_step = 2
        check('Malformed or resource-limit-exceeding PointCloud2')
        m.row_step = 24
        m.data = struct.pack('=6f', *([float('nan')] * 6))
        check('NO_VALID_POINTS')
        m.data = normal[:12] + m.data[12:].tobytes()
        check('LOW_VALID_RATIO')
        m.data = normal
        check('NON_INCREASING_STAMP', stamp=False)
        m.header.stamp.sec = m.header.stamp.nanosec = 0
        check('INVALID_STAMP', stamp=False)
        m.header.stamp.sec = 1
        pub.publish(m)
        wait(lambda: 'CLOCK_SKEW' in states or len(states) > 3)
        assert 'CLOCK_SKEW' in states
        check('TIMEOUT', False)
        check('LOW_RATE', interval=.19)
        check('OK')
    finally:
        proc.terminate()
        proc.wait(timeout=5)
        node.destroy_node()


if __name__ == '__main__':
    os.environ.setdefault('ROS_DOMAIN_ID', '98')
    rclpy.init()
    try:
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            shutil.copy(ROOT / 'scripts/lidar_profile.py', folder / 'lidar_profile')
            (folder / 'lidar_adapter').symlink_to(sys.argv[1])
            for index in (1, 2):
                exercise(folder, index)
    finally:
        rclpy.shutdown()

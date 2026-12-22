"""Exercise both ROS outputs with a padded, big-endian hardware-style cloud."""
import os
import struct
import subprocess
import sys
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField


def main():
    rclpy.init()
    node = rclpy.create_node('adapter_test_' + str(os.getpid()))
    prefix = '/' + node.get_name()
    remaps = []
    for name in ('input', 'points', 'raw'):
        remaps.extend(['-r', '/lidar/' + name + ':=' + prefix + '/' + name])
    pub = node.create_publisher(PointCloud2, prefix + '/input', qos_profile_sensor_data)
    xyz, raw = [], []
    sub = node.create_subscription(PointCloud2, prefix + '/points', xyz.append, 5)
    raw_sub = node.create_subscription(PointCloud2, prefix + '/raw', raw.append, 5)
    proc = subprocess.Popen([sys.argv[1], '--ros-args', *remaps])

    def wait(condition):
        limit = time.monotonic() + 10
        while not condition():
            assert proc.poll() is None and time.monotonic() < limit, 'ROS adapter timeout'
            rclpy.spin_once(node, timeout_sec=0.05)

    try:
        wait(lambda: pub.get_subscription_count() and node.count_publishers(sub.topic_name)
             and node.count_publishers(raw_sub.topic_name))
        m = PointCloud2(width=2, height=2, is_bigendian=True, point_step=20, row_step=44)
        m.header.frame_id = 'laser'
        m.header.stamp.sec = 42
        m.fields = [PointField(name=k, offset=o, datatype=t, count=1)
                    for k, o, t in [('z', 0, 7), ('offset_time', 4, 6), ('x', 8, 8), ('y', 16, 7)]]
        for x in (1.5, -2.5):
            for value in (x, float('nan') if x > 0 else 1e100):
                m.data.extend(struct.pack('>fIdf', 3., 1234, value, 2.))
            m.data.extend(b'pad!')
        # Discovery can precede endpoint matching. Warm up both paths first.
        m.header.stamp.sec = 0
        def matched():
            if xyz and raw:
                return True
            pub.publish(m)
            return False
        wait(matched)
        m.header.stamp.sec = 42
        pub.publish(m)
        wait(lambda: xyz[-1].header == m.header and raw[-1].header == m.header)
        xyz[:] = xyz[-1:]
        raw[:] = raw[-1:]
        assert raw[0] == m
        out = xyz[0]
        assert out.header == m.header and (out.width, out.height, out.point_step) == (2, 1, 12)
        assert [(f.name, f.datatype) for f in out.fields] == [(k, 7) for k in 'xyz']
        assert struct.unpack('=6f', out.data) == (1.5, 2., 3., -2.5, 2., 3.)
        m.row_step = 1
        pub.publish(m)
        m.row_step = 44
        m.header.frame_id = ''
        pub.publish(m)
        m.header.frame_id = 'last'
        pub.publish(m)
        wait(lambda: len(xyz) >= 2 and len(raw) >= 2)
        assert xyz[1].header == m.header and raw[1] == m
    finally:
        proc.terminate()
        proc.wait(timeout=5)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

"""Offline sensor, recovery and evaluation regressions. No DDS participant."""
import math
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
from nav_msgs.msg import Odometry
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT/'scripts'), str(ROOT/'uav_lio/scripts')]
from external_odometry import External, convert
from lio_metrics import compare


class Conversion(unittest.TestCase):
    def make_pose(self):
        m = Odometry()
        m.header.stamp.sec = 12
        m.header.stamp.nanosec = 312000000
        p = m.pose.pose.position
        p.x, p.y, p.z = 3., 2., 1.
        v = m.twist.twist.linear
        v.x, v.y, v.z = 2., .3, .1
        return m

    def test_body_and_world_frames_and_dds_offset(self):
        m = self.make_pose()
        rot = Rotation.from_euler('xyz', [.3,-.2,.73])
        q = m.pose.pose.orientation
        q.x, q.y, q.z, q.w = map(float,rot.as_quat())
        v = convert(m,-100000000,12345000000)
        self.assertEqual((v.timestamp_sample,v.timestamp),(112312000,112345000))
        self.assertEqual(v.pose_frame,v.POSE_FRAME_FRD)
        self.assertEqual(v.velocity_frame,v.VELOCITY_FRAME_BODY_FRD)
        np.testing.assert_allclose(v.position,[2,3,-1])
        np.testing.assert_allclose(v.velocity,[2,-.3,-.1])
        actual = Rotation.from_quat(np.roll(v.q,-1)).as_matrix()
        expected = np.array([[0,1,0],[1,0,0],[0,0,-1]])@rot.as_matrix()@np.diag([1,-1,-1])
        np.testing.assert_allclose(actual,expected,atol=1e-6)

    def test_reject_jump_before_publishing(self):
        m = self.make_pose()
        m.pose.pose.orientation.w=1.
        f = SimpleNamespace(now=lambda:12400000000, last=0, offset=0, good=0,
                            previous=None, ev=Mock(), fatal='')
        External.on_lio(f,m)
        m.header.stamp.nanosec+=50000000
        m.pose.pose.position.x+=2.
        External.on_lio(f,m)
        f.ev.publish.assert_called_once()
        self.assertEqual(f.fatal,'lio_discontinuity')

    def test_recovery_and_expiry(self):
        now=10000000000
        f=SimpleNamespace(now=lambda:now,local=now, flags=now, last=now, previous=None,
                          good=6, valid=True, fusing=True, fatal='', started=False,
                          before=None, bad_since=0, ev=Mock(),health=Mock(),
                          count_publishers=lambda _:1, get_logger=Mock())
        External.check(f)
        self.assertEqual(f.before,'ready')
        now+=300000000
        f.local=now
        External.check(f)
        self.assertEqual(f.before,'waiting')
        f.last=now
        f.good=3
        External.check(f)
        self.assertEqual(f.before,'waiting')
        f.good=4
        External.check(f)
        self.assertEqual(f.before,'ready')
        now+=400000000
        f.local=now
        External.check(f)
        now+=2600000000
        f.local=now
        External.check(f)
        self.assertEqual(f.fatal,'recovery_timeout')

    def test_local_position_failure(self):
        f=SimpleNamespace(now=lambda:1000000, started=True, fatal='')
        External.position(f,SimpleNamespace(xy_valid=False,z_valid=True))
        self.assertEqual(f.fatal,'local_position_invalid')


class Metrics(unittest.TestCase):
    def test_initial_transform_drift_and_gaps(self):
        t=np.arange(0.,4.05,.05)
        poses=np.zeros((len(t),9))
        poses[:,0]=poses[:,1]=poses[:,8]=t
        poses[:,7]=1.
        estimate=poses.copy()
        estimate[:,1]=3.
        estimate[:,2]=1.01*t+1.
        estimate[:,6:8]=math.sqrt(.5)
        estimate[:,8]+=.025
        stats,_=compare(poses,estimate[(t<1.25)|(t>1.8)],.25)
        self.assertAlmostEqual(stats['end_drift_m'],.04)
        self.assertAlmostEqual(stats['rpe_rmse_m'],.01)
        self.assertEqual(stats['gap_count'],1)
        self.assertAlmostEqual(stats['sim_latency_ms_p50'],25.)
        self.assertAlmostEqual(stats['orientation_rmse_deg'],0.)

    def test_monotonicity(self):
        poses=np.ones((5,9))
        with self.assertRaises(ValueError):
            compare(poses,poses,.25)


if __name__=='__main__':
    unittest.main()

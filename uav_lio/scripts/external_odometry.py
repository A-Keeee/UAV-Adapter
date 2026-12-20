#!/usr/bin/env python3
"""SITL FAST-LIO2 -> PX4. Keep the arbitrary horizontal datum local to this run."""
import json
import math
import rclpy
from rclpy.node import Node
from rclpy.impl.implementation_singleton import rclpy_implementation as _rclpy
from rclpy.qos import qos_profile_sensor_data as sensor
from nav_msgs.msg import Odometry
from px4_msgs.msg import EstimatorStatusFlags, TimesyncStatus, VehicleLocalPosition, VehicleOdometry
from std_msgs.msg import String


def convert(m, offset, now):
    """Inverse of the state bridge. Start-forward is local +X ENU, not true east."""
    p, q, v = m.pose.pose.position, m.pose.pose.orientation, m.twist.twist.linear
    s = 2 ** -.5
    # q(NED<-ENU) * q(ENU<-FLU) * q(FLU<-FRD); quaternion sign is arbitrary.
    out = VehicleOdometry()
    out.timestamp_sample = m.header.stamp.sec*1000000 + m.header.stamp.nanosec//1000 - offset
    out.timestamp = now//1000 - offset
    out.pose_frame = VehicleOdometry.POSE_FRAME_FRD
    out.position = [p.y, p.x, -p.z]
    out.q = [s*(q.w+q.z), s*(q.x+q.y), s*(q.x-q.y), s*(q.w-q.z)]
    out.velocity_frame = VehicleOdometry.VELOCITY_FRAME_BODY_FRD
    out.velocity = [v.x, -v.y, -v.z]
    out.angular_velocity = [math.nan]*3
    # Conservative noise floors: the external estimator uses the same IMU.
    cov = m.pose.covariance
    out.position_variance = [max(.0025, float(cov[i])) for i in (7, 0, 14)]
    out.orientation_variance = [max(.0025, float(cov[i])) for i in (21, 28, 35)]
    out.velocity_variance = [.01]*3
    out.quality = 100
    return out


class External(Node):
    def __init__(self):
        super().__init__('lio_external')
        base = '/px4_1/fmu/'
        self.ev = self.create_publisher(VehicleOdometry, base+'in/vehicle_visual_odometry', 10)
        self.health = self.create_publisher(String, '/lio/health', 10)
        self.offset = None
        self.last = self.local = self.flags = self.bad_since = 0
        self.fusing = self.valid = self.started = False
        self.fatal = ''
        self.previous = None
        self.before = None
        self.good = 0
        self.create_subscription(TimesyncStatus, base+'out/timesync_status', self.sync, sensor)
        self.create_subscription(VehicleLocalPosition, base+'out/vehicle_local_position', self.position, sensor)
        self.create_subscription(EstimatorStatusFlags, base+'out/estimator_status_flags', self.status, sensor)
        self.create_subscription(Odometry, '/lio/odom', self.on_lio, 10)
        self.create_timer(.05, self.check)

    def now(self):
        return self.get_clock().now().nanoseconds

    def sync(self, m):
        if m.source_protocol == 2:
            self.offset = m.estimated_offset

    def position(self, m):
        self.local = self.now()
        self.valid = m.xy_valid and m.z_valid and m.v_xy_valid and m.v_z_valid
        if self.started and not self.valid:
            self.fatal = 'local_position_invalid'

    def status(self, m):
        self.flags = self.now()
        if m.cs_gnss_pos or m.cs_gnss_vel or m.cs_gps_hgt or m.cs_gnss_yaw:
            self.fatal = 'gps_fusion'
        self.fusing = m.cs_ev_pos and m.cs_ev_hgt and m.cs_ev_yaw and m.cs_ev_vel

    def on_lio(self, m):
        t = m.header.stamp.sec*10**9 + m.header.stamp.nanosec
        now = self.now()
        if self.offset is None or t <= self.last or not -5e7 <= now-t <= 1.8e8:
            return
        ev = convert(m, self.offset, now)
        if not all(map(math.isfinite, [*ev.position, *ev.velocity, *ev.q])):
            return
        if self.previous is not None:
            dt = (t-self.last)*1e-9
            if math.dist(ev.position,self.previous.position) > .15 + 1.7*dt or \
                    abs(sum(x*y for x,y in zip(ev.q,self.previous.q))) < math.cos(min(1.5,.12+dt*1.5)/2):
                self.fatal = 'lio_discontinuity'
            if dt > .25:
                self.good = 0
        if not self.fatal:
            self.last, self.previous = t, ev
            self.good += 1
            self.ev.publish(ev)

    def check(self):
        now = self.now()
        if self.started and (now-self.local > 300000000 or now < self.last-50000000):
            self.fatal = 'local_state_timeout_or_clock_reset'
        valid = (self.valid and self.fusing and self.good >= 4 and
                 now-self.last < 250000000 and now-self.flags < 2000000000 and
                 now-self.local < 300000000 and self.count_publishers(self.ev.topic_name) == 1)
        if not valid and self.started:
            if not self.bad_since:
                self.bad_since = now
                self.good = 0
            if now-self.bad_since > 2500000000:
                self.fatal = 'recovery_timeout'
        if valid:
            self.started = True
            self.bad_since = 0
        state = 'failed' if self.fatal else 'ready' if valid else 'waiting'
        body = json.dumps(dict(state=state, reason=self.fatal, sim_ns=now,
                               last_lio_ns=self.last, local_valid=self.valid, ev_fusion=self.fusing))
        if self.before != state:
            self.get_logger().info(body)
            self.before = state
        self.health.publish(String(data=body))


if __name__ == '__main__':
    rclpy.init()
    node = External()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except _rclpy.RCLError:
        # SIGTERM can invalidate Humble's wait set between executor callbacks.
        # Propagate any middleware error while the context is still live.
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

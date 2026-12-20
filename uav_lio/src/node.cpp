// Snapshot-only ROS 2 front end. No PX4 state, TF, simulator pose or GPS input.
#include "core.hpp"
#include <cstring>
#include <deque>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/string.hpp>
#include <unordered_set>

namespace lio {
using Imu = sensor_msgs::msg::Imu;
using Cloud = sensor_msgs::msg::PointCloud2;
using Odom = nav_msgs::msg::Odometry;
using Status = std_msgs::msg::String;
struct Measurement {
  double t;
  Vec a, w;
};
class FrontEnd : public rclcpp::Node {
  std::deque<Measurement> samples;
  std::deque<Cloud::ConstSharedPtr> frames;
  rclcpp::Publisher<Odom>::SharedPtr odometry;
  rclcpp::Publisher<Status>::SharedPtr health;
  rclcpp::Subscription<Imu>::SharedPtr imu;
  rclcpp::Subscription<Cloud>::SharedPtr cloud;
  Vec extrinsic;
  double leaf, stamp = 0, last_cloud = 0, last_full = 0;
  bool fault = false;
  int budget;
  void report(double t, const std::string &reason) {
    Status s;
    s.data = "{\"stamp\":" + std::to_string(t) + ",\"reason\":\"" + reason +
             "\",\"inliers\":" + std::to_string(match.count) +
             ",\"residual\":" + std::to_string(match.mean) +
             ",\"observability\":" + std::to_string(match.observable) + "}";
    health->publish(s);
    if (reason != "corrected")
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "%s",
                           s.data.c_str());
  }
  Points preprocess(const Cloud &c) {
    // Only accept real, instantaneous, little-endian XYZ fields on the RGL
    // topic.
    int off[3] = {-1, -1, -1};
    for (const auto &f : c.fields) {
      if (f.name == "time" || f.name == "t" || f.name == "offset_time" ||
          f.name == "timestamp")
        throw std::runtime_error(
            "per-point timing requires a timed FAST-LIO input");
      for (int j = 0; j < 3; j++)
        if (f.name == std::string(1, "xyz"[j]) && f.datatype == 7 &&
            f.count == 1 && c.point_step >= 4 && f.offset <= c.point_step - 4)
          off[j] = f.offset;
    }
    if (c.is_bigendian || c.data.size() < size_t(c.height) * c.row_step ||
        size_t(c.width) * c.point_step > c.row_step ||
        *std::min_element(off, off + 3) < 0)
      throw std::runtime_error("unsupported RGL PointCloud2 layout");
    std::unordered_set<int64_t> used;
    Points pts;
    for (size_t r = 0; r < c.height; r++)
      for (size_t i = 0; i < c.width; i++) {
        auto p = &c.data[r * c.row_step + i * c.point_step];
        float v[3];
        for (int j = 0; j < 3; j++)
          std::memcpy(v + j, p + off[j], 4);
        Vec b = Vec(v[0], v[1], v[2]) + extrinsic;
        double d = b.squaredNorm();
        if (!(d > .55 * .55 && d < 32 * 32))
          continue;
        auto key = (b / leaf).array().floor().cast<int64_t>().eval();
        if (used.insert((key[0] * 10000 + key[1]) * 10000 + key[2]).second)
          pts.push_back(b);
      }
    if (int(pts.size()) > budget) {
      for (int i = 0; i < budget; i++)
        pts[i] = pts[i * pts.size() / budget];
      pts.resize(budget);
    }
    return pts;
  }
  void process(const Cloud &c, double t) {
    if (fault)
      return;
    auto pts = preprocess(c);
    if (stamp == 0) {
      while (!samples.empty() && samples.front().t < t - 1.0)
        samples.pop_front();
      if (samples.empty() || samples.front().t > t - .8 || pts.size() < 100)
        return;
      Vec acc = Vec::Zero(), gyro = Vec::Zero();
      int count = 0;
      for (const auto &m : samples)
        if (m.t <= t) {
          acc += m.a;
          gyro += m.w;
          count++;
        }
      if (count < 100)
        return;
      acc /= count;
      gyro /= count;
      if (std::abs(acc.norm() - 9.81) > .2 || gyro.norm() > .04)
        return;
      initialize(acc, gyro);
      auto q = state().q;
      for (auto &p : pts)
        p = q * p;
      build(pts, leaf * .65);
      stamp = t;
      report(t, "initialized");
      return;
    }
    if (t <= stamp)
      return;
    while (samples.size() > 1 && samples[1].t <= stamp)
      samples.pop_front();
    while (stamp < t) {
      if (samples.size() < 2 || samples[1].t - samples[0].t > .1 ||
          samples[0].t > stamp + .001) {
        fault = true;
        report(t, "imu_gap");
        return;
      }
      auto &a = samples[0], &b = samples[1];
      double end = std::min(t, b.t);
      double f = (.5 * (stamp + end) - a.t) / (b.t - a.t);
      predict(end - stamp, a.a + f * (b.a - a.a), a.w + f * (b.w - a.w));
      stamp = end;
      if (end == b.t)
        samples.pop_front();
    }
    if (pts.size() < 60 || !correct(pts)) {
      report(t, "matching_degraded");
      return;
    }
    State s = state();
    const bool partial = match.observable < .0001;
    if (!partial)
      last_full = t;
    // A single plane cannot initialize translation along the plane. During a
    // turn only coast in unobservable directions for a bounded interval.
    if (!last_full || t - last_full > 10.0 ||
        s.covariance.diagonal().head<3>().maxCoeff() > .04) {
      report(t, "geometry_insufficient");
      return;
    }
    Odom out;
    out.header.stamp = c.header.stamp;
    out.header.frame_id = "lio_local";
    out.child_frame_id = "base_link";
    auto &p = out.pose.pose.position;
    p.x = s.p.x();
    p.y = s.p.y();
    p.z = s.p.z();
    auto &q = out.pose.pose.orientation;
    q.x = s.q.x();
    q.y = s.q.y();
    q.z = s.q.z();
    q.w = s.q.w();
    Vec vb = s.q.conjugate() * s.v;
    auto &v = out.twist.twist.linear;
    v.x = vb.x();
    v.y = vb.y();
    v.z = vb.z();
    for (int i = 0; i < 6; i++)
      for (int j = 0; j < 6; j++)
        out.pose.covariance[6 * i + j] = s.covariance(i, j);
    odometry->publish(out);
    report(t, partial ? "partial_geometry" : "corrected");
    insert(pts, s);
  }
  void drain() {
    while (!frames.empty() && !samples.empty()) {
      double t = rclcpp::Time(frames.front()->header.stamp).seconds();
      if (samples.back().t < t)
        return;
      process(*frames.front(), t);
      frames.pop_front();
    }
  }

public:
  FrontEnd() : Node("fast_lio_node") {
    auto tr =
        declare_parameter<std::vector<double>>("translation", {0., 0., .12});
    if (tr.size() != 3)
      throw std::runtime_error("invalid extrinsic");
    extrinsic = Vec(tr[0], tr[1], tr[2]);
    leaf = declare_parameter("leaf", .16);
    budget = declare_parameter("budget", 3200);
    if (!std::isfinite(leaf) || leaf < .04 || budget < 100)
      throw std::runtime_error("invalid scan sampling");
    odometry = create_publisher<Odom>("/lio/odom", 10);
    health = create_publisher<Status>("/lio/status", 10);
    imu = create_subscription<Imu>(
        "/lio/imu", rclcpp::SensorDataQoS().keep_last(300),
        [this](Imu::ConstSharedPtr m) {
          const auto &a = m->linear_acceleration, &w = m->angular_velocity;
          Measurement y{rclcpp::Time(m->header.stamp).seconds(),
                        Vec(a.x, a.y, a.z), Vec(w.x, w.y, w.z)};
          if (!y.a.allFinite() || !y.w.allFinite())
            return;
          if (!samples.empty() && y.t <= samples.back().t)
            return;
          samples.push_back(y);
          if (samples.size() > 1500)
            samples.pop_front();
          drain();
        });
    cloud = create_subscription<Cloud>(
        "/lidar/points", rclcpp::QoS(5).reliable(),
        [this](Cloud::ConstSharedPtr m) {
          double t = rclcpp::Time(m->header.stamp).seconds();
          if (t <= last_cloud)
            return;
          last_cloud = t;
          frames.push_back(m);
          if (frames.size() > 3)
            frames.pop_front();
          drain();
        });
  }
};
} // namespace lio
int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<lio::FrontEnd>());
  rclcpp::shutdown();
}

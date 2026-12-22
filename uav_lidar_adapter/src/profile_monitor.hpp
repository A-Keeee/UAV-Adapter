#pragma once
#include <Eigen/Geometry>
#include <chrono>
#include <deque>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_ros/static_transform_broadcaster.hpp>

namespace uav_lidar_adapter {
// Created only by the YAML entry point. Use steady time for driver silence
// even if the sensor clock stops or jumps.
class ProfileMonitor {
  using Clock = std::chrono::steady_clock;
  using Array = diagnostic_msgs::msg::DiagnosticArray;
  using Status = diagnostic_msgs::msg::DiagnosticStatus;
  using Transform = geometry_msgs::msg::TransformStamped;
  using Cloud = sensor_msgs::msg::PointCloud2;

public:
  explicit ProfileMonitor(rclcpp::Node &node) : node_(node) {
    expected_ = node.declare_parameter<std::string>("expected_frame", "");
    timeout_ = node.declare_parameter("timeout_s", 1.0);
    min_hz_ = node.declare_parameter("min_hz", 0.0);
    ratio_ = node.declare_parameter("min_valid_ratio", 0.0);
    max_age_ = node.declare_parameter("max_age_s", 0.0);
    const auto base = node.declare_parameter<std::string>("base_frame", "");
    const auto origin = node.declare_parameter<std::string>("origin_frame", "");
    const auto imu = node.declare_parameter<std::string>("imu_frame", "");
    std::vector<Transform> transforms;
    if (!base.empty())
      transforms.push_back(transform(base, origin, "base_T_origin", false));
    if (!imu.empty())
      transforms.push_back(transform(origin, imu, "imu_T_origin", true));
    if (!transforms.empty()) {
      broadcaster_ =
          std::make_unique<tf2_ros::StaticTransformBroadcaster>(&node);
      broadcaster_->sendTransform(transforms);
    }
    publisher_ = node.create_publisher<Array>("/lidar/health", 5);
    timer_ = node.create_wall_timer(std::chrono::milliseconds(200),
                                    [this] { report(); });
  }

  void receive(const Cloud &m) {
    const auto arrival = Clock::now();
    if (seconds(arrival, last_) > timeout_)
      samples_.clear();
    last_ = arrival;
    ++received_;
    frame_ = m.header.frame_id;
    total_ = uint64_t(m.width) * m.height;
    valid_ = 0;
    if (!expected_.empty() && frame_ != expected_)
      throw std::runtime_error("FRAME_MISMATCH");
  }

  void reject(const std::string &reason) {
    ++rejected_;
    fault_ = last_error_ = reason;
  }

  void observe(const Cloud &m, size_t valid) {
    valid_ = valid;
    const auto stamp =
        int64_t(m.header.stamp.sec) * 1000000000LL + m.header.stamp.nanosec;
    fault_.clear();
    if (stamp <= 0 || m.header.stamp.nanosec >= 1000000000u)
      fault_ = "INVALID_STAMP";
    else if (stamp <= stamp_)
      fault_ = "NON_INCREASING_STAMP";
    else if (max_age_ > 0 &&
             std::abs((node_.now().nanoseconds() - stamp) * 1e-9) > max_age_)
      fault_ = "CLOCK_SKEW";
    else if (!valid_)
      fault_ = "NO_VALID_POINTS";
    else if (valid_ < ratio_ * total_)
      fault_ = "LOW_VALID_RATIO";
    stamp_ = stamp;
    if (fault_.empty()) {
      samples_.push_back(last_);
      while (samples_.size() > 20)
        samples_.pop_front();
    } else {
      last_error_ = fault_;
      ++unhealthy_;
    }
  }

private:
  static double seconds(Clock::time_point a, Clock::time_point b) {
    return std::chrono::duration<double>(a - b).count();
  }

  Transform transform(const std::string &parent, const std::string &child,
                      const std::string &key, bool inverse) {
    const auto v = node_.declare_parameter<std::vector<double>>(
        key, std::vector<double>{});
    if (parent.empty() || child.empty() || parent == child || v.size() != 7)
      throw std::invalid_argument("Invalid transform " + key);
    Eigen::Vector3d t(v[0], v[1], v[2]);
    Eigen::Quaterniond q(v[6], v[3], v[4], v[5]);
    if (!t.allFinite() || !q.coeffs().allFinite() ||
        std::abs(q.norm() - 1.) > 1e-3)
      throw std::invalid_argument("Invalid calibration " + key);
    q.normalize();
    if (inverse) {
      q = q.conjugate();
      t = -(q * t);
    }
    Transform msg;
    msg.header.stamp = node_.now();
    msg.header.frame_id = parent;
    msg.child_frame_id = child;
    auto &tr = msg.transform;
    tr.translation.x = t.x();
    tr.translation.y = t.y();
    tr.translation.z = t.z();
    tr.rotation.x = q.x();
    tr.rotation.y = q.y();
    tr.rotation.z = q.z();
    tr.rotation.w = q.w();
    return msg;
  }

  void report() {
    Array out;
    out.header.stamp = node_.now();
    Status s;
    s.name = "uav_lidar_adapter/cloud";
    s.hardware_id = expected_.empty() ? frame_ : expected_;
    const double age = seconds(Clock::now(), last_);
    const double span =
        samples_.size() < 2 ? 0. : seconds(samples_.back(), samples_.front());
    const double hz = span > 0 ? (samples_.size() - 1) / span : 0.;
    s.level = Status::ERROR;
    if (age > timeout_)
      s.message = received_ ? "TIMEOUT" : "NO_DATA";
    else if (!received_) {
      s.level = Status::WARN;
      s.message = "WAITING";
    } else if (!fault_.empty())
      s.message = fault_;
    else if (min_hz_ > 0 && samples_.size() < 3) {
      s.level = Status::WARN;
      s.message = "WARMUP";
    } else if (hz < min_hz_) {
      s.level = Status::WARN;
      s.message = "LOW_RATE";
    } else {
      s.level = Status::OK;
      s.message = "OK";
    }
    auto add = [&](const std::string &key, const std::string &value) {
      diagnostic_msgs::msg::KeyValue kv;
      kv.key = key;
      kv.value = value;
      s.values.push_back(kv);
    };
    add("frame_id", frame_);
    add("last_frame_error", last_error_);
    add("received", std::to_string(received_));
    add("rejected", std::to_string(rejected_));
    add("unhealthy", std::to_string(unhealthy_));
    add("last_rx_age_s", std::to_string(age));
    add("valid_hz",
        std::to_string(samples_.empty() ||
                               seconds(Clock::now(), samples_.back()) > timeout_
                           ? 0.
                           : hz));
    add("valid_points", std::to_string(valid_));
    add("total_points", std::to_string(total_));
    add("valid_ratio", std::to_string(total_ ? double(valid_) / total_ : 0.));
    out.status.push_back(s);
    publisher_->publish(out);
  }

  rclcpp::Node &node_;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> broadcaster_;
  rclcpp::Publisher<Array>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
  Clock::time_point last_ = Clock::now();
  std::deque<Clock::time_point> samples_;
  std::string expected_, frame_, fault_, last_error_;
  double timeout_, min_hz_, ratio_, max_age_;
  int64_t stamp_ = 0;
  uint64_t received_ = 0, rejected_ = 0, unhealthy_ = 0, total_ = 0, valid_ = 0;
};
} // namespace uav_lidar_adapter

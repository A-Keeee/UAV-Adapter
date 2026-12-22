#include "profile_monitor.hpp"
#include <limits>
#include <rclcpp/rclcpp.hpp>
#include <uav_lidar_adapter/cloud.hpp>

namespace uav_lidar_adapter {
using Cloud = sensor_msgs::msg::PointCloud2;

class Adapter : public rclcpp::Node {
public:
  Adapter() : Node("uav_lidar_adapter") {
    auto qos = rclcpp::QoS(5).reliable();
    raw_ = create_publisher<Cloud>("/lidar/raw", qos);
    xyz_ = create_publisher<Cloud>("/lidar/points", qos);
    // Accept best-effort hardware drivers and reliable simulation bridges.
    auto input_qos = rclcpp::SensorDataQoS();
    if (declare_parameter("reliable_input", false))
      input_qos.reliable();
    input_ = create_subscription<Cloud>(
        "/lidar/input", input_qos,
        [this](Cloud::ConstSharedPtr m) { convert(*m); });
    const std::string input = input_->get_topic_name(),
                      raw = raw_->get_topic_name();
    const std::string xyz = xyz_->get_topic_name();
    if (input == raw || input == xyz || xyz == raw)
      throw std::invalid_argument(
          "Lidar input, raw and XYZ topics must be distinct");
    if (declare_parameter("profile_enabled", false))
      monitor_ = std::make_unique<ProfileMonitor>(*this);
  }

private:
  void convert(const Cloud &m) {
    try {
      if (monitor_)
        monitor_->receive(m);
      if (m.header.frame_id.empty())
        throw std::runtime_error("Missing frame_id");
      Points points;
      visitXYZ(m, [&](const Vec &p) {
        if (p.cwiseAbs().maxCoeff() <= std::numeric_limits<float>::max())
          points.push_back(p);
      });
      if (monitor_)
        monitor_->observe(m, points.size());
      // Never strip timing fields on the localization path.
      raw_->publish(m);
      xyz_->publish(xyzMessage(points, m.header));
    } catch (const std::runtime_error &e) {
      if (monitor_)
        monitor_->reject(e.what());
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "%s", e.what());
    }
  }
  std::unique_ptr<ProfileMonitor> monitor_;
  rclcpp::Publisher<Cloud>::SharedPtr raw_, xyz_;
  rclcpp::Subscription<Cloud>::SharedPtr input_;
};
} // namespace uav_lidar_adapter

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<uav_lidar_adapter::Adapter>());
  rclcpp::shutdown();
}

#include "uav_autonomy/cloud.hpp"

#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <cstdlib>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>

namespace {

using Cloud = sensor_msgs::msg::PointCloud2;
constexpr char kOutputTopic[] = "/lidar/points";

class PointCloudAdapter : public rclcpp::Node {
 public:
  PointCloudAdapter() : Node("lidar_pointcloud_adapter") {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.description = "ROS 2 PointCloud2 topic published by the LiDAR driver";
    descriptor.read_only = true;
    const auto input = declare_parameter<std::string>("input_topic", "/driver/points", descriptor);
    const auto topics = get_node_topics_interface();
    if (topics->resolve_topic_name(input) == topics->resolve_topic_name(kOutputTopic)) {
      throw std::invalid_argument("Input resolves to the output topic. If the driver already "
                                  "publishes /lidar/points, use relay:=false to view it directly.");
    }

    auto qos = rclcpp::SensorDataQoS().keep_last(1);
    output_ = create_publisher<Cloud>(kOutputTopic, qos);
    input_ = create_subscription<Cloud>(
        input, qos, [this](Cloud::ConstSharedPtr cloud) { publish_normalized(*cloud); });
    RCLCPP_INFO(get_logger(), "%s -> %s (FLOAT32 XYZ)",
                input_->get_topic_name(), output_->get_topic_name());
  }

 private:
  void publish_normalized(const Cloud &cloud) {
    if (cloud.header.frame_id.empty()) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                           "Discarded cloud with no header.frame_id");
      return;
    }

    try {
      uav_autonomy::Points points;
      uav_autonomy::visitXYZ(cloud, [&points](const uav_autonomy::Vec &point) {
        if (point.cwiseAbs().maxCoeff() <= std::numeric_limits<float>::max()) {
          points.push_back(point);
        }
      });
      output_->publish(uav_autonomy::xyzMessage(points, cloud.header));
    } catch (const std::runtime_error &error) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                           "Discarded invalid PointCloud2: %s", error.what());
    }
  }

  rclcpp::Publisher<Cloud>::SharedPtr output_;
  rclcpp::Subscription<Cloud>::SharedPtr input_;
};

}  // namespace

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  int status = EXIT_SUCCESS;
  try {
    rclcpp::spin(std::make_shared<PointCloudAdapter>());
  } catch (const std::exception &error) {
    RCLCPP_ERROR(rclcpp::get_logger("lidar_pointcloud_adapter"), "%s", error.what());
    status = EXIT_FAILURE;
  }
  rclcpp::shutdown();
  return status;
}

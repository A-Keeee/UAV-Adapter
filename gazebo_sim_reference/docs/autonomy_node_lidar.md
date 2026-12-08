# 自主任务节点点云接收代码

原文件为 `uav_autonomy/src/autonomy_node.cpp`（提交 `b758b11`）。下面保留源码对应片段，用于查看订阅关系、坐标变换和解析器调用。

## 输入话题与测量原点参数（第 40–41 行）

```cpp
    input_ = declare_parameter<std::string>("cloud_topic", "/lidar/points");
    origin_frame_ = declare_parameter<std::string>("sensor_origin_frame", "");
```

## ROS 2 点云订阅（第 90–102 行）

```cpp
    cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        input_, rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr m) {
          raw_pub_->publish(*m);
          double stamp = rclcpp::Time(m->header.stamp).seconds();
          if (last_input_stamp_ > 0 && stamp > last_input_stamp_ &&
              std::abs(stamp - now().seconds()) < .2) {
            period_ = period_samples_++ ? .85 * period_ + .15 * (stamp - last_input_stamp_)
                                        : stamp - last_input_stamp_;
          }
          last_input_stamp_ = stamp;
          input_frame_ = m->header.frame_id;
          pending_ = m;
        });
```

## 采样时间检查、TF 查询与 XYZ 解析（第 290–374 行）

```cpp
    if (!pending_ || !have_home_) return;
    const auto m = pending_;
    const double stamp = rclcpp::Time(m->header.stamp).seconds();
    if (stamp < minimum_cloud_stamp_) {
      pending_.reset();
      return;
    }
    if (m->header.frame_id.empty() || stamp <= 0 || stamp <= last_cloud_) {
      pending_.reset();
      error_ = "cloud_frame_or_timestamp";
      return;
    }
    if (stamp > time + .03) {
      if (stamp > time + 2) {
        pending_.reset();
        error_ = "cloud_clock_mismatch";
      }
      return;
    }
    if (time - stamp > std::max(.5, 4 * period_)) {
      pending_.reset();
      error_ = "stale_cloud";
      return;
    }
    try {
      std::string origin = origin_frame_.empty() ? m->header.frame_id : origin_frame_;
      if (origin == "odom" || origin == "map" || origin == "world" || origin == "earth")
        throw std::runtime_error("World cloud requires sensor_origin_frame");
      auto world_cloud = tf2::transformToEigen(
          tf_.lookupTransform("odom", m->header.frame_id, rclcpp::Time(m->header.stamp)));
      auto world_sensor =
          tf2::transformToEigen(tf_.lookupTransform("odom", origin, rclcpp::Time(m->header.stamp)));
      auto world_body = tf2::transformToEigen(
          tf_.lookupTransform("odom", "base_link", rclcpp::Time(m->header.stamp)));
      // Mapping runs away from the 200 Hz reference timer. Readers retain an
      // immutable snapshot while the next bounded map is built.
      auto previous = map_;
      Vec center = position_;
      mapping_ = std::async(std::launch::async, [m, world_cloud, world_sensor, world_body, previous,
                                                 center, stamp]() {
        auto began = std::chrono::steady_clock::now();
        CloudResult result;
        Points points;
        auto body_world = world_body.inverse(), sensor_world = world_sensor.inverse();
        auto stats = visitXYZ(*m, [&](const Vec &p) {
          Vec w = world_cloud * p, b = body_world * w;
          if ((b.array().abs() < Vec(.39, .39, .21).array()).all()) return;
          Vec ray = world_body.linear().transpose() * (w - world_sensor.translation());
          double horizontal = ray.head<2>().norm();
          if (horizontal > 1e-6) {
            result.bearing_sum.head<2>() += ray.head<2>() / horizontal;
            ++result.bearing_count;
          }
          points.push_back(sensor_world * w);
        });
        double voxel = .15;
        points = spatialSample(points, voxel);
        while (points.size() > 15000) {
          voxel *= 1.5;
          points = spatialSample(points, voxel);
        }
        for (auto &p : points) p = world_sensor * p;
        result.map = std::make_shared<ObservedMap>(*previous);
        result.map->move(center);
        result.map->update(points, world_sensor.translation());
        result.points = std::move(points);
        result.header = m->header;
        result.header.frame_id = "odom";
        result.stamp = stamp;
        result.ratio = stats.total ? double(stats.finite) / stats.total : 0;
        result.input_points = stats.total;
        result.voxel = voxel;
        result.milliseconds =
            std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - began)
                .count();
        return result;
      });
      pending_.reset();
    } catch (const tf2::TransformException &) {
      error_ = "waiting_for_sample_time_tf";
    } catch (const std::exception &e) {
      error_ = e.what();
      pending_.reset();
      event("cloud_rejected", {{"reason", error_}});
    }
```

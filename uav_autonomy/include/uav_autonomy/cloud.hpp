#pragma once
#include <map>
#include <uav_lidar_adapter/cloud.hpp>

namespace uav_autonomy {
using uav_lidar_adapter::Vec;
using uav_lidar_adapter::Points;
using uav_lidar_adapter::CloudStats;
using uav_lidar_adapter::visitXYZ;
using uav_lidar_adapter::xyzMessage;

inline Points spatialSample(const Points &points, double cell) {
  std::map<std::array<int64_t, 3>, Vec> bins;
  for (const auto &p : points) {
    if (!p.allFinite() || (p.array().abs() > 1e7).any()) continue;
    std::array<int64_t, 3> key;
    for (int i = 0; i < 3; ++i) key[i] = int64_t(std::floor(p[i] / cell));
    // Keep a real measurement endpoint, rather than inventing an averaged ray.
    auto it = bins.find(key);
    if (it == bins.end() || p.squaredNorm() < it->second.squaredNorm()) bins[key] = p;
  }
  Points result;
  result.reserve(bins.size());
  for (const auto &entry : bins) result.push_back(entry.second);
  return result;
}

}  // namespace uav_autonomy

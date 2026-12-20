# FAST-LIO2 core used in this workspace

* [hku-mars/FAST_LIO, ROS 2](https://github.com/hku-mars/FAST_LIO/tree/cc3c9e8b1469b33b8072764d6db2348ed6dc597f) at commit `cc3c9e8b1469b33b8072764d6db2348ed6dc597f` supplies `include/IKFoM_toolkit/`, `include/use-ikfom.hpp` and `LICENSE` (GPL v2). Preserve the notices in the source files.
* The associated [hku-mars/ikd-Tree](https://github.com/hku-mars/ikd-Tree/tree/e2e3f4e9d3b95a9e66b1ba83dc98d4a05ed8a3c4) at commit `e2e3f4e9d3b95a9e66b1ba83dc98d4a05ed8a3c4` supplies `include/ikd-Tree/ikd_Tree.{cpp,h}`.

These files are vendored unchanged. `COLCON_IGNORE` prevents duplicate discovery. The [ROS 2 package](../../uav_lio) builds the filter state, inertial dynamics and iterated update with the incremental tree. It adapts FAST-LIO's laserMapping measurement and map update for calibrated rigid extrinsics, PCA planes, bounded map extents and instantaneous Gazebo RGL scans. The ROS node, initialization, scan sampler, health checks and PX4 bridge are specific to this simulation. No Livox driver, synthetic point timestamps, upstream launch files or upstream ROS message definitions are required.

Algorithm reference: Xu et al., [FAST-LIO2: Fast Direct LiDAR-Inertial Odometry](https://arxiv.org/abs/2107.06829).

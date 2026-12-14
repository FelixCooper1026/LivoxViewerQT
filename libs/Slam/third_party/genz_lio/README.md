# GenZ-LIO for LivoxViewerQT

The C++ core and its vendored headers come from [cocel-postech/genz-lio at 51527d0](https://github.com/cocel-postech/genz-lio/tree/51527d09e7826ba6280e027506f04b67e9e61b0a/cpp/genz_lio). The code is distributed under [GPL-2.0-only](LICENSE). See [third-party notices](LICENSES/NOTICE.txt) and the [upstream dependency patches](3rdparty/PATCHES.md).

The `genz_lio` CMake target builds the native odometry library. LivoxViewerQT supplies synchronized frames directly through [GenZOdometry](../../src/Backends/GenZLio/GenZOdometry.cpp). The viewer owns input decoding, IMU coverage checks, the pose graph, rendering and export. No ROS installation is required.

Local integration changes

- Compile the GenZ copy of IKFoM with private names for MTK and esekfom. The FAST-LIO implementation uses a different version of these headers.
- Use portable unsigned integer declarations for MSVC. Expose the measured acceleration scale for the high-rate pose predictor.
- Support deferred voxel map integration. When dynamic removal is enabled, estimate the pose first and integrate the retained deskewed points once.
- Reuse a depth-first list of planar leaves for each updated root voxel. Search point candidates only after the plane search fails. Parallel workers write independent slots and compact matches in scan order.
- Preserve the Eigen evaluation order of the plane normal Jacobian. The scooter recording is sensitive to changes in its rounding.
- Bound the local map with the viewer's configured range. Defer full pruning sweeps until the sensor moves, with the stride limited by the clearance beyond the measurement range.

When updating upstream, repeat the [same-recording tests](../../../../tools/SlamReplayTool/SLAM_Regression.md) with both engines and the two dynamic filters.

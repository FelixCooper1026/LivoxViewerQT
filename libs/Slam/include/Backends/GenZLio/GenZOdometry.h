#pragma once

#include "Core/SlamTypes.h"
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <Eigen/Geometry>
#include <memory>

struct SlamRuntimeConfig;

// No IKFoM types cross this boundary. The two engines vendor different versions.
class GenZOdometry {
public:
    using Cloud = pcl::PointCloud<pcl::PointXYZINormal>;
    explicit GenZOdometry(const SlamRuntimeConfig& config);
    ~GenZOdometry();
    SlamStatusCode process(const SlamInputFrame& frame, Cloud& dense, Cloud& estimation);
    void integrateStaticScan(const Cloud& cloud);
    int voxelCount() const;

    Eigen::Isometry3d bodyPose, bodyFromLidar;
    Eigen::Vector3d velocity, gyroBias, accelBias, gravity;
    Eigen::Matrix<double, 6, 6> covariance;
    double accelerationScale = 1.0;
    int matches = 0;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

#include "core/GenZLIO.hpp"
#include "Backends/GenZLio/GenZOdometry.h"
#include "Core/SlamRuntimeConfig.h"

namespace {
genz_lio::Config nativeConfig(const SlamRuntimeConfig& cfg)
{
    genz_lio::Config c;
    c.max_threads = cfg.numberOfCores;
    c.preprocess.lidar_type = genz_lio::LidarType::Livox;
    c.preprocess.blind_min = cfg.blindMinRangeM;
    c.preprocess.blind_max = cfg.detRangeM;
    c.preprocess.point_filter_num = cfg.pointFilterNum;
    c.mapping.extrinsic_t = Eigen::Map<const Eigen::Vector3d>(cfg.extrinsicT_L_I);
    c.mapping.extrinsic_r = Eigen::Map<const Eigen::Matrix<double,3,3,Eigen::RowMajor>>(cfg.extrinsicR_L_I);
    c.mapping.extrinsic_est_en = cfg.extrinsicEstimationEnabled;
    c.mapping.map_range = cfg.cubeSideLengthM * 0.5;
    c.mapping.max_iteration = cfg.maxIterations;
    c.noise_model.acc_cov = cfg.accCov;
    c.noise_model.gyr_cov = cfg.gyrCov;
    c.noise_model.b_acc_cov = cfg.bAccCov;
    c.noise_model.b_gyr_cov = cfg.bGyrCov;
    return c;
}

void copyCloud(const genz_lio::PointCloud& src, GenZOdometry::Cloud& dst)
{
    dst.resize(src.size());
    for (size_t i = 0; i < src.size(); ++i) {
        auto& p = dst.points[i];
        p.x = float(src[i].position.x());
        p.y = float(src[i].position.y());
        p.z = float(src[i].position.z());
        p.intensity = src[i].intensity;
        p.curvature = src[i].time_offset * 1000.f;
    }
}
}

struct GenZOdometry::Impl {
    explicit Impl(const SlamRuntimeConfig& cfg)
        : engine(nativeConfig(cfg)), deferMapping(cfg.dynamicFilterEnabled && cfg.dynamicPointRemovalEnabled) {}
    genz_lio::GenZLIO engine;
    bool deferMapping;
};

GenZOdometry::GenZOdometry(const SlamRuntimeConfig& cfg) : impl_(std::make_unique<Impl>(cfg)) {}
GenZOdometry::~GenZOdometry() = default;

SlamStatusCode GenZOdometry::process(const SlamInputFrame& frame, Cloud& dense, Cloud& estimation)
{
    genz_lio::RawScan scan;
    scan.timing_prepared = true;
    scan.time_max = (frame.frameEndNs - frame.frameStartNs) * 1e-9;
    scan.points.reserve(frame.points.size());
    for (const auto& p : frame.points)
        scan.points.push_back({{p.x, p.y, p.z}, float(p.reflectivity), float(p.offsetNs * 1e-9)});
    std::vector<genz_lio::ImuSample> imu;
    imu.reserve(frame.imuSamples.size());
    for (const auto& m : frame.imuSamples)
        imu.push_back({m.timestampNs * 1e-9, Eigen::Map<const Eigen::Vector3d>(m.accelRaw),
                       Eigen::Map<const Eigen::Vector3d>(m.gyroRadPerSec)});

    auto& engine = impl_->engine;
    auto result = engine.registerScan(scan, frame.frameStartNs * 1e-9, frame.frameEndNs * 1e-9,
                                      imu, impl_->deferMapping);
    if (!result.valid || result.update_rejected)
        return engine.initialized() ? SlamStatusCode::Degraded : SlamStatusCode::InitializingImu;

    const auto x = engine.state();
    bodyPose.setIdentity();
    bodyPose.linear() = result.pose.rotation;
    bodyPose.translation() = result.pose.translation;
    bodyFromLidar.setIdentity();
    bodyFromLidar.linear() = x.offset_R_L_I.toRotationMatrix();
    bodyFromLidar.translation() = x.offset_T_L_I;
    velocity = x.vel;
    gyroBias = x.bg;
    accelBias = x.ba;
    for (int i = 0; i < 3; ++i) gravity[i] = x.grav[i];
    covariance = engine.covariance().topLeftCorner<6, 6>();
    accelerationScale = engine.accelerationScale();
    matches = result.plane_matches + result.point_matches;
    copyCloud(result.deskewed, dense);
    copyCloud(result.voxelized.empty() ? result.deskewed : result.voxelized, estimation);
    return SlamStatusCode::Running;
}

void GenZOdometry::integrateStaticScan(const Cloud& cloud)
{
    genz_lio::PointCloud retained;
    retained.reserve(cloud.size());
    for (const auto& p : cloud.points)
        retained.push_back({{p.x, p.y, p.z}, p.intensity, p.curvature * 0.001f});
    impl_->engine.integrateStaticScan(retained);
}

int GenZOdometry::voxelCount() const
{
    return int(impl_->engine.map().size());
}

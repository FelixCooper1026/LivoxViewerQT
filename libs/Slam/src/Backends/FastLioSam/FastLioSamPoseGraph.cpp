#include "Backends/FastLioSam/FastLioSamPoseGraph.h"

#include "Backends/FastLioSam/FastLioSamMapBuilder.h"

#include <pcl/common/io.h>
#include <pcl/common/transforms.h>

#include <Eigen/Geometry>

#include <cmath>

namespace {

Eigen::Quaterniond eulerToQuat(float roll, float pitch, float yaw)
{
    Eigen::Quaterniond quaternion =
        Eigen::AngleAxisd(double(yaw), Eigen::Vector3d::UnitZ()) *
        Eigen::AngleAxisd(double(pitch), Eigen::Vector3d::UnitY()) *
        Eigen::AngleAxisd(double(roll), Eigen::Vector3d::UnitX());
    quaternion.normalize();
    return quaternion;
}

SlamTrajectoryPoint optimizedTrajectoryPoint(const PointTypePose& pose)
{
    SlamTrajectoryPoint point;
    point.pose.timestampNs = static_cast<int64_t>(pose.time * 1.0e9);
    point.pose.tx = pose.x;
    point.pose.ty = pose.y;
    point.pose.tz = pose.z;
    const Eigen::Quaterniond quaternion = eulerToQuat(pose.roll, pose.pitch, pose.yaw);
    point.pose.qx = quaternion.x();
    point.pose.qy = quaternion.y();
    point.pose.qz = quaternion.z();
    point.pose.qw = quaternion.w();
    point.pose.poseFrame = QStringLiteral("slam_world");
    return point;
}

void updateIsamWithQueuedFactors(FastLioAlgorithmState& state)
{
    auto& sam = state.sam;
    sam.isam->update(sam.gtSAMgraph, sam.initialEstimate);
    sam.isam->update();
    if (sam.aLoopIsClosed) {
        sam.isam->update();
        sam.isam->update();
        sam.isam->update();
        sam.isam->update();
        sam.isam->update();
    }
    sam.gtSAMgraph.resize(0);
    sam.initialEstimate.clear();
    if (sam.aLoopIsClosed)
        sam.isamCurrentEstimate = sam.isam->calculateBestEstimate();
}

} // namespace

FastLioSamBackendState::FastLioSamBackendState()
    : cloudKeyPoses3D(new pcl::PointCloud<PointType>()),
      cloudKeyPoses6D(new pcl::PointCloud<PointTypePose>()),
      copyCloudKeyPoses3D(new pcl::PointCloud<PointType>()),
      copyCloudKeyPoses6D(new pcl::PointCloud<PointTypePose>())
{
    gtsam::ISAM2Params parameters;
    parameters.relinearizeThreshold = 0.001;
    parameters.relinearizeSkip = 1;
    isam = std::make_unique<gtsam::ISAM2>(parameters);
}

gtsam::Pose3 pclPointTogtsamPose3(const PointTypePose& point)
{
    return gtsam::Pose3(
        gtsam::Rot3::RzRyRx(double(point.roll), double(point.pitch), double(point.yaw)),
        gtsam::Point3(double(point.x), double(point.y), double(point.z)));
}

SlamPose mapCorrection(const gtsam::Pose3& transform, int64_t timestampNs)
{
    SlamPose pose;
    pose.timestampNs = timestampNs;
    pose.tx = transform.x();
    pose.ty = transform.y();
    pose.tz = transform.z();
    const auto q = transform.rotation().toQuaternion();
    pose.qx = q.x();
    pose.qy = q.y();
    pose.qz = q.z();
    pose.qw = q.w();
    return pose;
}

void getCurPose(FastLioAlgorithmState& state)
{
    state.sam.currentOdom = gtsam::Pose3(gtsam::Rot3(state.statePoint.rot.toRotationMatrix()),
                                         gtsam::Point3(state.statePoint.pos));
}

bool saveFrame(FastLioAlgorithmState& state)
{
    auto& sam = state.sam;
    if (sam.cloudKeyPoses3D->empty()) {
        return true;
    }

    const auto delta = sam.odomPoses.back().between(sam.currentOdom);
    return delta.translation().norm() >= state.config.surroundingKeyframeAddingDistThreshold ||
           gtsam::Rot3::Logmap(delta.rotation()).norm() >= state.config.surroundingKeyframeAddingAngleThreshold;
}

void addOdomFactor(FastLioAlgorithmState& state)
{
    auto& sam = state.sam;
    if (sam.cloudKeyPoses3D->empty()) {
        auto priorNoise = gtsam::noiseModel::Diagonal::Variances(
            (gtsam::Vector(6) << 1e-12, 1e-12, 1e-12, 1e-12, 1e-12, 1e-12).finished());
        sam.gtSAMgraph.add(gtsam::PriorFactor<gtsam::Pose3>(
            0, sam.currentOdom, priorNoise));
        sam.initialEstimate.insert(0, sam.currentOdom);
        return;
    }

    auto odometryNoise = gtsam::noiseModel::Diagonal::Variances(
        (gtsam::Vector(6) << 1e-6, 1e-6, 1e-6, 1e-4, 1e-4, 1e-4).finished());
    const auto& poseFrom = sam.odomPoses.back();
    const gtsam::Pose3 poseTo = sam.currentOdom;
    const std::size_t currentIndex = sam.cloudKeyPoses3D->size();
    sam.gtSAMgraph.add(gtsam::BetweenFactor<gtsam::Pose3>(
        currentIndex - 1, currentIndex, poseFrom.between(poseTo), odometryNoise));
    sam.initialEstimate.insert(currentIndex, sam.mapFromOdom.compose(poseTo));
}

void addLoopFactor(FastLioAlgorithmState& state)
{
    auto& sam = state.sam;
    std::lock_guard<std::mutex> lock(sam.loopInfoMutex);
    if (sam.loopIndexQueue.empty()) {
        return;
    }
    for (std::size_t i = 0; i < sam.loopIndexQueue.size(); ++i) {
        const int indexFrom = sam.loopIndexQueue[i].first;
        const int indexTo = sam.loopIndexQueue[i].second;
        sam.gtSAMgraph.add(gtsam::BetweenFactor<gtsam::Pose3>(
            indexFrom, indexTo, sam.loopPoseQueue[i], sam.loopNoiseQueue[i]));
    }
    sam.loopIndexQueue.clear();
    sam.loopPoseQueue.clear();
    sam.loopNoiseQueue.clear();
    sam.aLoopIsClosed = true;
}

void updateOptimizedPath(FastLioAlgorithmState& state, const PointTypePose& pose)
{
    const SlamTrajectoryPoint point = optimizedTrajectoryPoint(pose);
    state.optimizedPath.push_back(point);
    if (!state.config.deterministicOfflineLoopClosure) {
        state.pendingOptimizedTrajectory.push_back(point);
    }
}

namespace {

void saveCurrentFrameAndFactor(FastLioAlgorithmState& state)
{
    auto& sam = state.sam;

    addOdomFactor(state);
    addLoopFactor(state);
    updateIsamWithQueuedFactors(state);

    const auto latestEstimate = sam.isam->calculateEstimate<gtsam::Pose3>(sam.odomPoses.size());
    sam.odomPoses.push_back(sam.currentOdom);
    PointType thisPose3D;
    thisPose3D.x = static_cast<float>(latestEstimate.translation().x());
    thisPose3D.y = static_cast<float>(latestEstimate.translation().y());
    thisPose3D.z = static_cast<float>(latestEstimate.translation().z());
    thisPose3D.intensity = static_cast<float>(sam.cloudKeyPoses3D->size());

    PointTypePose thisPose6D;
    thisPose6D.x = thisPose3D.x;
    thisPose6D.y = thisPose3D.y;
    thisPose6D.z = thisPose3D.z;
    thisPose6D.intensity = thisPose3D.intensity;
    thisPose6D.roll = static_cast<float>(latestEstimate.rotation().roll());
    thisPose6D.pitch = static_cast<float>(latestEstimate.rotation().pitch());
    thisPose6D.yaw = static_cast<float>(latestEstimate.rotation().yaw());
    thisPose6D.time = state.measures.lidar_end_time;

    PointCloudXYZI::Ptr thisSurfKeyFrame(new PointCloudXYZI());
    pcl::VoxelGrid<PointType> keyframeFilter;
    keyframeFilter.setLeafSize(state.config.mappingSurfLeafSize,
                               state.config.mappingSurfLeafSize,
                               state.config.mappingSurfLeafSize);
    keyframeFilter.setInputCloud(state.featsUndistort);
    keyframeFilter.filter(*thisSurfKeyFrame);
    {
        std::lock_guard<std::mutex> lock(sam.poseMutex);
        sam.cloudKeyPoses3D->push_back(thisPose3D);
        sam.cloudKeyPoses6D->push_back(thisPose6D);
        sam.surfCloudKeyFrames.push_back(thisSurfKeyFrame);
        Eigen::Isometry3d extrinsic = Eigen::Isometry3d::Identity();
        extrinsic.linear() = state.statePoint.offset_R_L_I.toRotationMatrix();
        extrinsic.translation() = state.statePoint.offset_T_L_I;
        sam.keyframeExtrinsics.push_back(extrinsic);
    }

    updateOptimizedPath(state, thisPose6D);
}

} // namespace

void saveKeyFramesAndFactor(FastLioAlgorithmState& state)
{
    if (!saveFrame(state)) {
        // The online loop worker can finish while the sensor is stationary.
        if (!state.config.deterministicOfflineLoopClosure)
            flushPendingLoopFactors(state);
        return;
    }
    saveCurrentFrameAndFactor(state);
}

void saveFinalKeyFrameAndFactor(FastLioAlgorithmState& state)
{
    if (!state.sam.cloudKeyPoses6D->empty() &&
        state.sam.cloudKeyPoses6D->back().time == state.measures.lidar_end_time) {
        return;
    }
    saveCurrentFrameAndFactor(state);
}

void correctPoses(FastLioAlgorithmState& state)
{
    auto& sam = state.sam;
    if (sam.cloudKeyPoses3D->empty() || !sam.aLoopIsClosed) {
        return;
    }

    const bool publishOptimization = !state.config.deterministicOfflineLoopClosure;
    state.optimizedPath.clear();
    state.pendingOptimizedTrajectory.clear();
    state.optimizedTrajectoryResetPending = publishOptimization;

    const int numPoses = static_cast<int>(sam.isamCurrentEstimate.size());
    {
        std::lock_guard<std::mutex> lock(sam.poseMutex);
        for (int i = 0; i < numPoses; ++i) {
            const gtsam::Pose3 pose = sam.isamCurrentEstimate.at<gtsam::Pose3>(i);
            sam.cloudKeyPoses3D->points[static_cast<std::size_t>(i)].x =
                static_cast<float>(pose.translation().x());
            sam.cloudKeyPoses3D->points[static_cast<std::size_t>(i)].y =
                static_cast<float>(pose.translation().y());
            sam.cloudKeyPoses3D->points[static_cast<std::size_t>(i)].z =
                static_cast<float>(pose.translation().z());

            PointTypePose& pose6D = sam.cloudKeyPoses6D->points[static_cast<std::size_t>(i)];
            pose6D.x = sam.cloudKeyPoses3D->points[static_cast<std::size_t>(i)].x;
            pose6D.y = sam.cloudKeyPoses3D->points[static_cast<std::size_t>(i)].y;
            pose6D.z = sam.cloudKeyPoses3D->points[static_cast<std::size_t>(i)].z;
            pose6D.roll = static_cast<float>(pose.rotation().roll());
            pose6D.pitch = static_cast<float>(pose.rotation().pitch());
            pose6D.yaw = static_cast<float>(pose.rotation().yaw());
            updateOptimizedPath(state, pose6D);
        }
    }

    const gtsam::Pose3 latestPose =
        sam.isamCurrentEstimate.at<gtsam::Pose3>(sam.isamCurrentEstimate.size() - 1);
    // Keep both estimators, IMU prediction and detection history in continuous odometry.
    // Graph corrections affect published poses, never the filter's local coordinate frame.
    sam.mapFromOdom = latestPose.compose(sam.odomPoses.back().inverse());
    ++state.poseCorrectionEpoch;
    if (!state.finalizing && sam.reconstructKdTree && !state.genz)
        reconstructIKdTree(state);
    sam.aLoopIsClosed = false;
}

bool flushPendingLoopFactors(FastLioAlgorithmState& state)
{
    {
        std::lock_guard<std::mutex> lock(state.sam.loopInfoMutex);
        if (state.sam.loopIndexQueue.empty()) {
            return false;
        }
    }
    addLoopFactor(state);
    updateIsamWithQueuedFactors(state);
    correctPoses(state);
    return true;
}

void appendFastLioSamOutput(FastLioAlgorithmState& state, SlamOutput* output)
{
    if (output == nullptr) {
        return;
    }
    output->optimizedTrajectoryReset = state.optimizedTrajectoryResetPending;
    output->optimizedTrajectory = state.pendingOptimizedTrajectory;
    state.optimizedTrajectoryResetPending = false;
    state.pendingOptimizedTrajectory.clear();

    output->keyframeCorrections.clear();
    if (output->optimizedTrajectoryReset && state.poseCorrectionEpoch > 0) {
        output->keyframeCorrections.reserve(state.sam.odomPoses.size());
        for (size_t i = 0; i < state.sam.odomPoses.size(); ++i) {
            const auto& node = state.sam.cloudKeyPoses6D->points[i];
            const auto correction = pclPointTogtsamPose3(node).compose(state.sam.odomPoses[i].inverse());
            output->keyframeCorrections.push_back(mapCorrection(correction, int64_t(std::llround(node.time * 1e9))));
        }
    }

    output->keyframeCount = static_cast<int>(state.sam.cloudKeyPoses3D->size());
    {
        std::lock_guard<std::mutex> lock(state.sam.loopInfoMutex);
        output->loopClosureEdges = state.sam.pendingLoopClosureEdges;
        state.sam.pendingLoopClosureEdges.clear();
        output->loopClosureCount = static_cast<int>(state.sam.loopIndexContainer.size());
    }
}

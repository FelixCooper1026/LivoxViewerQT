#include "Backends/FastLioSam/FastLioSamLoopClosure.h"

#include "Backends/FastLioSam/FastLioSamMapBuilder.h"
#include "Backends/FastLioSam/FastLioSamPoseGraph.h"

#include <pcl/common/transforms.h>
#include <Eigen/SVD>
#include <algorithm>
#include <limits>
#include <chrono>
#include <cmath>

bool detectLoopClosureDistance(FastLioAlgorithmState& state, int* latestId, int* closestId)
{
    auto& sam = state.sam;
    const int loopKeyCur = static_cast<int>(sam.copyCloudKeyPoses3D->size()) - 1;
    int loopKeyPre = -1;

    {
        std::lock_guard<std::mutex> lock(sam.loopInfoMutex);
        if (sam.loopIndexContainer.find(loopKeyCur) != sam.loopIndexContainer.end()) {
            return false;
        }
    }

    // Allow height drift proportional to travelled distance, without increasing
    // the horizontal search radius or matching recent frames of the same pass.
    const auto& poses = sam.copyCloudKeyPoses6D->points;
    const auto& cur = poses.back();
    const float radius = state.config.historyKeyframeSearchRadius;
    double distance = 0;
    double best = std::numeric_limits<double>::infinity();
    for (int id = loopKeyCur - 1; id >= 0; --id) {
        const auto& p = poses[id];
        distance += pointDistance(sam.copyCloudKeyPoses3D->points[id], sam.copyCloudKeyPoses3D->points[id+1]);
        if (cur.time - p.time <= state.config.historyKeyframeSearchTimeDiff || distance < 2.0)
            continue;
        const double xy = std::hypot(cur.x - p.x, cur.y - p.y);
        const double dz = std::abs(cur.z - p.z);
        if (xy > radius || dz > radius + std::min<double>(radius, 0.04 * distance)) continue;
        const double score = xy * xy + 0.25 * dz * dz;
        if (score < best) {
            best = score;
            loopKeyPre = id;
        }
    }
    if (loopKeyPre == -1 || loopKeyCur == loopKeyPre) {
        return false;
    }

    *latestId = loopKeyCur;
    *closestId = loopKeyPre;
    return true;
}

void loopFindNearKeyframes(FastLioAlgorithmState& state,
                           PointCloudXYZI::Ptr& nearKeyframes,
                           int key,
                           int searchNum)
{
    auto& sam = state.sam;
    nearKeyframes->clear();
    const int poseCount = static_cast<int>(sam.copyCloudKeyPoses6D->size());
    struct KeyframePose {
        PointCloudXYZI::Ptr cloud;
        PointTypePose pose;
        Eigen::Isometry3d extrinsic;
    };
    std::vector<KeyframePose> keyframes;
    std::size_t pointCount = 0;

    {
        std::lock_guard<std::mutex> lock(sam.poseMutex);
        for (int offset = -searchNum; offset <= searchNum; ++offset) {
            const int keyNear = key + offset;
            const int cloudCount = static_cast<int>(sam.surfCloudKeyFrames.size());
            if (keyNear < 0 || keyNear >= poseCount || keyNear >= cloudCount) {
                continue;
            }
            const auto& pose = sam.copyCloudKeyPoses6D->points[keyNear];
            if (key != poseCount - 1 &&
                (sam.copyCloudKeyPoses6D->back().time - pose.time <= state.config.historyKeyframeSearchTimeDiff ||
                 pointDistance(sam.copyCloudKeyPoses3D->points[keyNear], sam.copyCloudKeyPoses3D->points[key]) >
                    2 * state.config.historyKeyframeSearchRadius))
                continue;
            const PointCloudXYZI::Ptr& keyframe =
                sam.surfCloudKeyFrames[static_cast<std::size_t>(keyNear)];
            pointCount += keyframe->size();
            keyframes.push_back(
                {keyframe, pose, sam.keyframeExtrinsics[keyNear]});
        }
    }

    nearKeyframes->reserve(pointCount);
    for (const KeyframePose& keyframe : keyframes) {
        const Eigen::Matrix4f transform = pclPointToAffine3f(keyframe.pose).matrix() *
                                          keyframe.extrinsic.matrix().cast<float>();
        for (const auto& p : keyframe.cloud->points) {
            const auto xyz = (transform * Eigen::Vector4f(p.x, p.y, p.z, 1)).eval();
            PointType q;
            q.x = xyz.x(); q.y = xyz.y(); q.z = xyz.z();
            nearKeyframes->push_back(q);
        }
    }

    if (nearKeyframes->empty()) {
        return;
    }
    PointCloudXYZI::Ptr cloudTemp(new PointCloudXYZI());
    sam.downSizeFilterICP.setInputCloud(nearKeyframes);
    sam.downSizeFilterICP.filter(*cloudTemp);
    nearKeyframes = std::move(cloudTemp);
}

namespace {

struct Registration {
    Eigen::Matrix4f transform = Eigen::Matrix4f::Identity();
    double mse = std::numeric_limits<double>::infinity();
    double overlap = 0;
    bool converged = false;
};

// Cauchy-weighted point-to-point ICP. Estimate in double precision about
// matched centroids. Score a fresh correspondence set after convergence.
Registration registerClouds(const PointCloudXYZI& source, const PointCloudXYZI& target,
                            const pcl::KdTreeFLANN<PointType>& tree, Eigen::Matrix4f seed,
                            double gate, int iterations)
{
    Registration fit;
    fit.transform = seed;
    std::vector<int> ids;
    std::vector<float> distances;
    for (int iter = 0; iter <= iterations; ++iter) {
        Eigen::Vector3d sx = Eigen::Vector3d::Zero(), sy = Eigen::Vector3d::Zero();
        Eigen::Matrix3d cross = Eigen::Matrix3d::Zero();
        double weight = 0, error = 0;
        int count = 0;
        for (const auto& p : source.points) {
            const Eigen::Vector4f a = fit.transform * Eigen::Vector4f(p.x,p.y,p.z,1);
            PointType q;
            q.x = a.x(); q.y = a.y(); q.z = a.z();
            if (!tree.nearestKSearch(q, 1, ids, distances) || distances[0] > gate * gate)
                continue;
            const auto& b = target.points[ids[0]];
            const Eigen::Vector3d x(q.x,q.y,q.z), y(b.x,b.y,b.z);
            const double w = 1.0 / (1.0 + 9.0 * distances[0] / (gate * gate));
            sx += w * x;
            sy += w * y;
            cross.noalias() += w * x * y.transpose();
            weight += w;
            error += distances[0];
            ++count;
        }
        if (count < 30 || count * 3 < int(source.size())) return {};
        const double mse = error / count;
        if (fit.converged || iter == iterations) {
            fit.overlap = double(count) / source.size();
            fit.mse = mse;
            return fit;
        }
        sx /= weight;
        sy /= weight;
        cross.noalias() -= weight * sx * sy.transpose();
        const Eigen::JacobiSVD<Eigen::Matrix3d> svd(cross, Eigen::ComputeFullU | Eigen::ComputeFullV);
        if (svd.singularValues()[1] < 1e-3 * svd.singularValues()[0] || svd.singularValues()[0] < 1e-8)
            return {};
        Eigen::Matrix3d v = svd.matrixV();
        if ((v * svd.matrixU().transpose()).determinant() < 0) v.col(2) *= -1;
        const Eigen::Matrix3d r = v * svd.matrixU().transpose();
        Eigen::Matrix4f step = Eigen::Matrix4f::Identity();
        step.topLeftCorner<3,3>() = r.cast<float>();
        step.topRightCorner<3,1>() = (sy - r * sx).cast<float>();
        fit.transform = step * fit.transform;
        fit.converged = (sy - sx).norm() < 0.002 && (r - Eigen::Matrix3d::Identity()).norm() < 0.0005;
        fit.mse = mse;
    }
    return fit;
}

PointCloudXYZI::Ptr coarseCloud(const PointCloudXYZI::Ptr& input)
{
    pcl::VoxelGrid<PointType> filter;
    filter.setLeafSize(0.7f, 0.7f, 0.7f);
    filter.setInputCloud(input);
    PointCloudXYZI::Ptr cloud(new PointCloudXYZI());
    filter.filter(*cloud);
    return cloud;
}

} // namespace

void performLoopClosure(FastLioAlgorithmState& state)
{
    auto& sam = state.sam;
    {
        std::lock_guard<std::mutex> lock(sam.poseMutex);
        if (sam.cloudKeyPoses3D->empty()) {
            return;
        }
        *sam.copyCloudKeyPoses3D = *sam.cloudKeyPoses3D;
        *sam.copyCloudKeyPoses6D = *sam.cloudKeyPoses6D;
    }

    int loopKeyCur = -1;
    int loopKeyPre = -1;
    if (!detectLoopClosureDistance(state, &loopKeyCur, &loopKeyPre)) {
        return;
    }

    PointCloudXYZI::Ptr currentKeyframeCloud(new PointCloudXYZI());
    PointCloudXYZI::Ptr previousKeyframeCloud(new PointCloudXYZI());
    loopFindNearKeyframes(state, currentKeyframeCloud, loopKeyCur, 0);
    loopFindNearKeyframes(
        state, previousKeyframeCloud, loopKeyPre, state.config.historyKeyframeSearchNum);
    if (currentKeyframeCloud->empty() || previousKeyframeCloud->empty()) {
        return;
    }

    const auto source = coarseCloud(currentKeyframeCloud);
    const auto target = coarseCloud(previousKeyframeCloud);
    pcl::KdTreeFLANN<PointType> tree;
    tree.setInputCloud(target);
    const auto& cur = sam.copyCloudKeyPoses6D->points[loopKeyCur];
    const auto& prev = sam.copyCloudKeyPoses6D->points[loopKeyPre];
    Eigen::Matrix4f seed = Eigen::Matrix4f::Identity();
    if (std::abs(cur.z - prev.z) > 2.0f) seed(2,3) = prev.z - cur.z;
    auto coarse = registerClouds(*source, *target, tree, seed, 3.0, 24);
    if (std::hypot(cur.x - prev.x, cur.y - prev.y) > 1.5 && (coarse.overlap < 0.8 || coarse.mse > 0.25)) {
        seed(0,3) = prev.x - cur.x;
        seed(1,3) = prev.y - cur.y;
        const auto second = registerClouds(*source, *target, tree, seed, 3.0, 24);
        if (second.mse + 2 * (1 - second.overlap) < coarse.mse + 2 * (1 - coarse.overlap))
            coarse = second;
    }
    if (coarse.overlap < 0.5) return;
    tree.setInputCloud(previousKeyframeCloud);
    const auto fine = registerClouds(*currentKeyframeCloud, *previousKeyframeCloud, tree,
                                     coarse.transform, 1.0, 35);
    // Charge unmatched points the full squared distance gate (1 m^2).
    const double fitness = fine.mse * fine.overlap + (1 - fine.overlap);
    // A large jump needs a better fit. Evaluate at the sensor, since the
    // translation of a rotation about a distant map origin can be arbitrarily large.
    const Eigen::Vector4f center(cur.x, cur.y, cur.z, 1.f);
    const bool largeJump = (fine.transform * center - center).squaredNorm() > 4.f;
    const double maxFitness = state.config.historyKeyframeFitnessScore * (largeJump ? 0.6 : 1.0);
    if (!fine.converged || fine.overlap < (largeJump ? 0.90 : 0.80) ||
        fitness > maxFitness ||
        Eigen::AngleAxisf(fine.transform.topLeftCorner<3,3>()).angle() > 0.55f)
        return;
    const Eigen::Affine3f correctionLidarFrame(fine.transform);
    const Eigen::Affine3f tWrong = pclPointToAffine3f(
        sam.copyCloudKeyPoses6D->points[static_cast<std::size_t>(loopKeyCur)]);
    const Eigen::Affine3f tCorrect = correctionLidarFrame * tWrong;

    float x, y, z, roll, pitch, yaw;
    pcl::getTranslationAndEulerAngles(tCorrect, x, y, z, roll, pitch, yaw);
    const gtsam::Pose3 poseFrom(
        gtsam::Rot3::RzRyRx(roll, pitch, yaw), gtsam::Point3(x, y, z));
    const gtsam::Pose3 poseTo = pclPointTogtsamPose3(
        sam.copyCloudKeyPoses6D->points[static_cast<std::size_t>(loopKeyPre)]);

    const double sigma = std::clamp(std::sqrt(fine.mse) / (8 * fine.overlap), 0.02, 0.15);
    const double angleSigma = sigma / 8.0;
    gtsam::Vector6 sigmas;
    sigmas << angleSigma, angleSigma, angleSigma, sigma, sigma, sigma;
    auto constraintNoise = gtsam::noiseModel::Robust::Create(
        gtsam::noiseModel::mEstimator::Huber::Create(6.0),
        gtsam::noiseModel::Diagonal::Sigmas(sigmas));

    {
        std::lock_guard<std::mutex> lock(sam.loopInfoMutex);
        sam.loopIndexQueue.emplace_back(loopKeyCur, loopKeyPre);
        sam.loopPoseQueue.push_back(poseFrom.between(poseTo));
        sam.loopNoiseQueue.push_back(constraintNoise);
        sam.loopIndexContainer[loopKeyCur] = loopKeyPre;
        sam.pendingLoopClosureEdges.push_back({loopKeyCur, loopKeyPre});
    }
}

bool performDeterministicLoopClosure(FastLioAlgorithmState& state, bool forceLatest)
{
    auto& sam = state.sam;
    int latestId = -1;
    double latestTime = 0.0;
    {
        std::lock_guard<std::mutex> lock(sam.poseMutex);
        if (sam.cloudKeyPoses6D->empty()) {
            return false;
        }
        latestId = static_cast<int>(sam.cloudKeyPoses6D->size()) - 1;
        latestTime = sam.cloudKeyPoses6D->back().time;
    }
    if (latestId == sam.lastDeterministicLoopKeyframeId) {
        return false;
    }

    const double periodSec = 1.0 / state.config.loopClosureFrequency;
    if (!forceLatest && sam.lastDeterministicLoopKeyframeId >= 0 &&
        latestTime - sam.lastDeterministicLoopTime < periodSec) {
        return false;
    }

    sam.lastDeterministicLoopKeyframeId = latestId;
    sam.lastDeterministicLoopTime = latestTime;
    performLoopClosure(state);
    return true;
}

void loopClosureThread(FastLioAlgorithmState* state)
{
    if (!state->config.loopClosureEnableFlag) {
        return;
    }
    const double periodSec = 1.0 / state->config.loopClosureFrequency;
    std::unique_lock<std::mutex> lock(state->sam.loopThreadMutex);
    while (!state->sam.loopThreadCondition.wait_for(
        lock,
        std::chrono::duration<double>(periodSec),
        [state]() { return state->sam.stopRequested.load(); })) {
        lock.unlock();
        performDeterministicLoopClosure(*state, true);
        lock.lock();
    }
}

void startLoopClosureThread(FastLioAlgorithmState& state)
{
    if (!state.config.loopClosureEnableFlag || state.config.deterministicOfflineLoopClosure) {
        return;
    }
    state.sam.stopRequested.store(false);
    state.sam.loopThread = std::thread(loopClosureThread, &state);
}

void stopLoopClosureThread(FastLioAlgorithmState& state)
{
    state.sam.stopRequested.store(true);
    state.sam.loopThreadCondition.notify_one();
    if (state.sam.loopThread.joinable()) {
        state.sam.loopThread.join();
    }
}

#include "Backends/FastLioSam/FastLioSamMapBuilder.h"

#include <pcl/common/transforms.h>

#include <cmath>

Eigen::Affine3f pclPointToAffine3f(const PointTypePose& point)
{
    return pcl::getTransformation(
        point.x, point.y, point.z, point.roll, point.pitch, point.yaw);
}

float pointDistance(const PointType& lhs, const PointType& rhs)
{
    const float dx = lhs.x - rhs.x;
    const float dy = lhs.y - rhs.y;
    const float dz = lhs.z - rhs.z;
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

void reconstructIKdTree(FastLioAlgorithmState& state)
{
    auto& sam = state.sam;
    pcl::KdTreeFLANN<PointType>::Ptr kdtreeGlobalMapPoses(
        new pcl::KdTreeFLANN<PointType>());
    PointCloudXYZI::Ptr subMapKeyPoses(new PointCloudXYZI());
    PointCloudXYZI::Ptr subMapKeyPosesDS(new PointCloudXYZI());
    PointCloudXYZI::Ptr subMapKeyFrames(new PointCloudXYZI());
    PointCloudXYZI::Ptr subMapKeyFramesDS(new PointCloudXYZI());
    std::vector<int> pointSearchIndGlobalMap;
    std::vector<float> pointSearchSqDisGlobalMap;

    {
        std::lock_guard<std::mutex> lock(sam.poseMutex);
        kdtreeGlobalMapPoses->setInputCloud(sam.cloudKeyPoses3D);
        kdtreeGlobalMapPoses->radiusSearch(
            sam.cloudKeyPoses3D->back(),
            state.config.globalMapVisualizationSearchRadius,
            pointSearchIndGlobalMap,
            pointSearchSqDisGlobalMap,
            0);
    }

    for (const int index : pointSearchIndGlobalMap) {
        subMapKeyPoses->push_back(
            sam.cloudKeyPoses3D->points[static_cast<std::size_t>(index)]);
    }

    pcl::VoxelGrid<PointType> downSizeFilterSubMapKeyPoses;
    downSizeFilterSubMapKeyPoses.setLeafSize(
        state.config.globalMapVisualizationPoseDensity,
        state.config.globalMapVisualizationPoseDensity,
        state.config.globalMapVisualizationPoseDensity);
    downSizeFilterSubMapKeyPoses.setInputCloud(subMapKeyPoses);
    downSizeFilterSubMapKeyPoses.filter(*subMapKeyPosesDS);

    // A voxel's averaged intensity is not a keyframe ID. Use the nearest real pose.
    const Eigen::Matrix4d odomFromMap = sam.mapFromOdom.inverse().matrix();
    PointCloudXYZI transformed;
    for (const PointType& posePoint : subMapKeyPosesDS->points) {
        kdtreeGlobalMapPoses->nearestKSearch(posePoint, 1, pointSearchIndGlobalMap,
                                            pointSearchSqDisGlobalMap);
        const auto index = static_cast<std::size_t>(pointSearchIndGlobalMap.front());
        const Eigen::Matrix4f odomFromLidar =
            (odomFromMap * pclPointToAffine3f(sam.cloudKeyPoses6D->points[index]).matrix().cast<double>()
             * sam.keyframeExtrinsics[index].matrix()).cast<float>();
        pcl::transformPointCloud(*sam.surfCloudKeyFrames[index], transformed, odomFromLidar);
        *subMapKeyFrames += transformed;
    }

    pcl::VoxelGrid<PointType> downSizeFilterGlobalMap;
    downSizeFilterGlobalMap.setLeafSize(
        state.config.globalMapVisualizationLeafSize,
        state.config.globalMapVisualizationLeafSize,
        state.config.globalMapVisualizationLeafSize);
    downSizeFilterGlobalMap.setInputCloud(subMapKeyFrames);
    downSizeFilterGlobalMap.filter(*subMapKeyFramesDS);
    if (!subMapKeyFramesDS->empty())
        state.localMap->rebuild(subMapKeyFramesDS->points);
}

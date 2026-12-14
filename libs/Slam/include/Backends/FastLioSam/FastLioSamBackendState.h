#ifndef SLAM_BACKENDS_FASTLIOSAM_FASTLIOSAMBACKENDSTATE_H
#define SLAM_BACKENDS_FASTLIOSAM_FASTLIOSAMBACKENDSTATE_H

#include <omp.h>

#include "Backends/FastLioSam/FastLioSamTypes.h"
#include "Backends/GenZLio/GenZOdometry.h"
#include "Core/SlamRuntimeConfig.h"
#include "Core/SlamTypes.h"
#include "DynamicFilterController.h"
#include "IMU_Processing.hpp"
#include "Backends/FastLio/FastLioLocalMap.h"
#include "use-ikfom.hpp"

#include <gtsam/geometry/Pose3.h>
#include <gtsam/geometry/Rot3.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>

#include <pcl/filters/voxel_grid.h>
#include <pcl/kdtree/kdtree_flann.h>

#include <QVector>

#include <atomic>
#include <condition_variable>
#include <map>
#include <memory>
#include <mutex>
#include <thread>
#include <utility>
#include <vector>

struct FastLioSamBackendState {
    FastLioSamBackendState();

    std::vector<PointCloudXYZI::Ptr> surfCloudKeyFrames;

    pcl::PointCloud<PointType>::Ptr cloudKeyPoses3D;
    pcl::PointCloud<PointTypePose>::Ptr cloudKeyPoses6D;
    pcl::PointCloud<PointType>::Ptr copyCloudKeyPoses3D;
    pcl::PointCloud<PointTypePose>::Ptr copyCloudKeyPoses6D;

    gtsam::NonlinearFactorGraph gtSAMgraph;
    gtsam::Values initialEstimate;
    std::unique_ptr<gtsam::ISAM2> isam;
    gtsam::Values isamCurrentEstimate;

    bool aLoopIsClosed = false;
    std::map<int, int> loopIndexContainer;
    std::vector<std::pair<int, int>> loopIndexQueue;
    std::vector<gtsam::Pose3> loopPoseQueue;
    std::vector<gtsam::SharedNoiseModel> loopNoiseQueue;
    gtsam::Pose3 mapFromOdom;
    std::vector<gtsam::Pose3> odomPoses;
    std::vector<Eigen::Isometry3d> keyframeExtrinsics;

    pcl::VoxelGrid<PointType> downSizeFilterICP;

    gtsam::Pose3 currentOdom;
    bool reconstructKdTree = false;

    std::mutex poseMutex;
    std::mutex loopInfoMutex;
    std::mutex loopThreadMutex;
    std::condition_variable loopThreadCondition;
    std::atomic_bool stopRequested{false};
    std::thread loopThread;
    int lastDeterministicLoopKeyframeId = -1;
    double lastDeterministicLoopTime = 0.0;
    QVector<SlamLoopClosureEdge> pendingLoopClosureEdges;
};

struct FastLioAlgorithmState {
    explicit FastLioAlgorithmState(const SlamRuntimeConfig& runtimeConfig);

    SlamRuntimeConfig config;
    std::unique_ptr<GenZOdometry> genz;
    FastLioSamBackendState sam;
    double filterSizeSurf = 0.5;
    double filterSizeMap = 0.5;
    double cubeLen = 200.0;
    float detRange = 300.0f;
    double fovDeg = 180.0;
    double fovDegUsed = 179.9;
    double halfFovCos = 0.0;
    double totalResidual = 0.0;
    double resMeanLast = 0.05;
    double firstLidarTime = 0.0;
    bool firstScan = true;
    bool ekfInited = false;
    bool localMapInitialized = false;
    bool finalizing = false;
    bool lidarOnly = false;
    bool currentFrameHasPointOffsetTime = false;
    bool hasLoReferencePose = false;
    int64_t loReferenceTimestampNs = 0;
    V3D loReferencePosition = Zero3d;
    M3D loReferenceRotation = Eye3d;
    int effectiveFeatureNum = 0;
    int featsDownSize = 0;
    int trajectoryPointCount = 0;
    int globalMapPointCount = 0;
    int unoptimizedPoseFrameCount = 0;
    int poseCorrectionEpoch = 0;

    PointCloudXYZI::Ptr featsFromMap;
    PointCloudXYZI::Ptr featsUndistort;
    PointCloudXYZI::Ptr featsDownBody;
    PointCloudXYZI::Ptr featsDownWorld;
    PointCloudXYZI::Ptr normvec;
    PointCloudXYZI::Ptr laserCloudOri;
    PointCloudXYZI::Ptr corrNormvect;
    pcl::VoxelGrid<PointType> downSizeFilterSurf;
    pcl::VoxelGrid<PointType> downSizeFilterMap;
    std::unique_ptr<FastLioLocalMap> localMap;

    V3F xAxisPointBody;
    V3F xAxisPointWorld;
    V3D eulerCur;
    V3D positionLast;
    V3D lidarTWrImu;
    M3D lidarRWrImu;
    vect3 posLid;
    MeasureGroup measures;
    esekfom::esekf<state_ikfom, 12, input_ikfom> kf;
    state_ikfom statePoint;
    FastLioMapBounds localMapPoints;
    std::vector<PointVector> nearestPoints;
    std::vector<char> pointSelectedSurf;
    std::vector<float> resLast;
    std::unique_ptr<ImuProcess> imuProcessor;
    std::shared_ptr<DynamicFilterController> dynamicFilterController;
    std::int64_t lastDynamicFilterTimestampNs = 0;
    std::uint64_t emittedFreeDomDebugSnapshotVersion = 0;
    std::uint64_t emittedFreeDomMapSnapshotVersion = 0;

    QVector<SlamTrajectoryPoint> optimizedPath;
    QVector<SlamTrajectoryPoint> pendingOptimizedTrajectory;
    bool optimizedTrajectoryResetPending = false;

    static void hShareModel(state_ikfom& s, esekfom::dyn_share_datastruct<double>& ekfomData);
};

#endif // SLAM_BACKENDS_FASTLIOSAM_FASTLIOSAMBACKENDSTATE_H

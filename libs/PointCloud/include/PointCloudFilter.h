#ifndef POINTCLOUD_POINTCLOUDFILTER_H
#define POINTCLOUD_POINTCLOUDFILTER_H

#include "PointCloudTypes.h"

#include <QColor>
#include <QVector>
#include <array>

namespace PointCloudFilter {

struct Range {
    float min;
    float max;
    bool contains(float value) const { return min <= value && value <= max; }
};

struct Box {
    Range x, y, z;
    bool contains(const PointCloudPoint& p) const
    {
        return x.contains(p.x) && y.contains(p.y) && z.contains(p.z);
    }
};

struct FovRegion {
    bool enabled = false;
    int yawStart = 0, yawStop = 360;
    int pitchStart = -10, pitchStop = 60;
};

struct Config {
    bool showNoisePoints = true;
    bool removeNoisePoints = false;
    QVector<uint8_t> noiseTags;
    QColor noiseColor{0xff, 0x07, 0x77};

    bool fovEnabled = false;
    Range horizontal{-180, 180};
    Range vertical{-90, 90};
    bool radialEnabled = false;
    Range radial{0.1f, 10};
    bool boxEnabled = false;
    Box roi{{-10, 10}, {-10, 10}, {-5, 5}};

    std::array<FovRegion, 2> fovRegions{};
    bool passEnabled = false;
    Box pass{{-5, 5}, {-5, 5}, {-5, 5}};
    bool keepInside = true;
    bool statisticalEnabled = false;
    int meanK = 30;
    float stddev = 1;
    bool radiusEnabled = false;
    float radius = 0.2f;
    int minNeighbors = 5;
    bool voxelEnabled = false;
    std::array<float, 3> voxelSize{0.5f, 0.5f, 0.5f};

    bool enabled() const
    {
        return fovRegions[0].enabled || fovRegions[1].enabled || voxelEnabled ||
            ((showNoisePoints || removeNoisePoints) &&
            (!noiseTags.isEmpty() || passEnabled || statisticalEnabled || radiusEnabled));
    }
};

QVector<PointCloudPoint> apply(QVector<PointCloudPoint> points, const Config& config);

} // namespace PointCloudFilter

#endif // POINTCLOUD_POINTCLOUDFILTER_H

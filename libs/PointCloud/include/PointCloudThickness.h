#pragma once

#include "PointCloudTypes.h"
#include <QVector>
#include <array>

namespace PointCloudThickness {

struct Result {
    static constexpr int sideCols = 180, sideRows = 96;
    static constexpr int mapCols = 48, mapRows = 32;
    struct Cell {
        int count = 0;
        double meanMm = 0;
    };
    struct PlanePoint {
        float uM, vM, distanceMm;
    };

    int validCount = 0;
    int fitCount = 0;
    double meanRangeM = 0;
    double width95Mm = 0, width99Mm = 0, fullWidthMm = 0;
    double lower95Mm = 0, upper95Mm = 0, lower99Mm = 0, upper99Mm = 0;
    double maxDeviationMm = 0;
    double sigmaMm = 0, rmsMm = 0, meanMm = 0;
    int outside3Sigma = 0;
    double histogramLimitMm = 0;
    std::array<int, 41> bins{};
    double minU = 0, maxU = 0, minV = 0, maxV = 0;
    double sideLimitMm = 0, mapLimitMm = 0, cdfLimitMm = 0;
    QVector<PlanePoint> projected;
    QVector<int> side;
    QVector<Cell> map;
    static constexpr std::array<int, 3> coverage{90, 95, 99};
    std::array<double, 3> coverageMm{};
    std::array<int, 257> cumulative{};
    double elapsedMs = 0;

    bool canFitNormal() const { return sigmaMm > 1e-6; }
};

Result analyze(const QVector<PointCloudPoint>& points);

} // namespace PointCloudThickness

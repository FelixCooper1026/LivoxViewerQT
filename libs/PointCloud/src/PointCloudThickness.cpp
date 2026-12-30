#include "PointCloudThickness.h"

#include <Eigen/Eigenvalues>
#include <QElapsedTimer>
#include <algorithm>
#include <cmath>
#include <limits>
#include <random>
#include <vector>

namespace PointCloudThickness {
namespace {

using Vec = Eigen::Vector3d;

// Find a robust initial plane on a bounded sample. No fixed noise threshold
// is needed for sensors with different range precision.
struct Plane {
    Vec normal = Vec::Zero();
    double offset = 0;
    double limit = std::numeric_limits<double>::infinity();
};

Plane seedPlane(const std::vector<Vec>& points)
{
    Plane best;
    if (points.size() < 10) return best;
    const size_t n = std::min<size_t>(1024, points.size());
    std::mt19937 random(42);
    std::vector<Vec> sample(n);
    for (size_t i = 0; i < n; ++i) {
        const size_t begin = i * points.size() / n;
        const size_t end = (i + 1) * points.size() / n;
        sample[i] = points[begin + random() % (end - begin)];
    }
    std::vector<double> errors(n);
    auto middle = errors.begin() + n / 2;
    for (int trial = 0; trial < 32; ++trial) {
        const auto& a = sample[random() % n];
        const auto& b = sample[random() % n];
        const auto& c = sample[random() % n];
        Vec normal = (b - a).cross(c - a);
        if (normal.squaredNorm() == 0) continue;
        normal.normalize();
        const double offset = normal.dot(a);
        for (size_t i = 0; i < n; ++i) errors[i] = std::abs(normal.dot(sample[i]) - offset);
        std::nth_element(errors.begin(), middle, errors.end());
        const double limit = 3.0 * 1.4826 * *middle;
        if (limit < best.limit) best = {normal, offset, limit};
    }
    return best;
}

double quantile(std::vector<double>& values, double p)
{
    const double index = p * (values.size() - 1);
    const size_t lo = size_t(index);
    auto upper = values.begin() + lo + 1;
    std::nth_element(values.begin(), upper, values.end());
    const double lower = *std::max_element(values.begin(), upper);
    return lower + (index - lo) * (*upper - lower);
}

int cellIndex(double fraction, int count)
{
    return std::clamp(int(fraction * count), 0, count - 1);
}

} // namespace

Result analyze(const QVector<PointCloudPoint>& points)
{
    QElapsedTimer timer;
    timer.start();
    Result result;
    std::vector<Vec> valid;
    valid.reserve(points.size());
    for (const auto& p : points) {
        const Vec v(p.x, p.y, p.z);
        if (!v.allFinite() || v.squaredNorm() == 0) continue;
        valid.push_back(v);
        result.meanRangeM += v.norm();
    }
    result.validCount = int(valid.size());
    if (valid.size() < 3) return result;
    result.meanRangeM /= valid.size();

    const Plane seed = seedPlane(valid);
    Vec center = Vec::Zero();
    Eigen::Matrix3d scatter = Eigen::Matrix3d::Zero();
    int count = 0;
    for (const Vec& p : valid) {
        const double rounding = std::numeric_limits<float>::epsilon() * p.cwiseAbs().maxCoeff();
        if (std::abs(seed.normal.dot(p) - seed.offset) > seed.limit + rounding) continue;
        const Vec delta = p - center;
        center += delta / double(++count);
        scatter.noalias() += delta * (p - center).transpose();
    }
    if (count < 3) return result;
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(scatter);
    const auto& eigen = solver.eigenvalues();
    if (eigen[1] <= eigen[2] * 1e-12 || eigen[1] - eigen[0] <= eigen[2] * 1e-12) return result;
    result.fitCount = count;
    Vec normal = solver.eigenvectors().col(0);
    if (normal.dot(center) > 0) normal = -normal;
    Vec axisU = solver.eigenvectors().col(2);
    Eigen::Index major;
    axisU.cwiseAbs().maxCoeff(&major);
    if (axisU[major] < 0) axisU = -axisU;
    const Vec axisV = normal.cross(axisU);

    // Only the plane fit rejects outliers. All valid returns contribute to thickness.
    std::vector<double> distances;
    distances.reserve(valid.size());
    double sum = 0, squares = 0;
    for (Vec& p : valid) {
        const Vec relative = p - center;
        const double d = 1000.0 * normal.dot(relative);
        // Keep spatial coordinates paired with the residual while quantile selection reorders distances.
        p = Vec(axisU.dot(relative), axisV.dot(relative), d);
        result.minU = std::min(result.minU, p.x());
        result.maxU = std::max(result.maxU, p.x());
        result.minV = std::min(result.minV, p.y());
        result.maxV = std::max(result.maxV, p.y());
        distances.push_back(d);
        sum += d;
        squares += d * d;
    }
    result.meanMm = sum / valid.size();
    result.rmsMm = std::sqrt(squares / valid.size());
    result.sigmaMm = std::sqrt(std::max(0.0, squares / valid.size() - result.meanMm * result.meanMm));
    const auto ends = std::minmax_element(distances.begin(), distances.end());
    result.fullWidthMm = *ends.second - *ends.first;
    result.maxDeviationMm = std::max(std::abs(*ends.first), std::abs(*ends.second));
    result.lower99Mm = quantile(distances, 0.005);
    result.lower95Mm = quantile(distances, 0.025);
    result.upper95Mm = quantile(distances, 0.975);
    result.width95Mm = result.upper95Mm - result.lower95Mm;
    result.upper99Mm = quantile(distances, 0.995);
    result.width99Mm = result.upper99Mm - result.lower99Mm;
    // The empirical CDF uses the smallest absolute distance reaching each coverage.
    for (double& d : distances) d = std::abs(d);
    auto first = distances.begin();
    for (size_t i = 0; i < Result::coverage.size(); ++i) {
        const auto rank = distances.begin() + (distances.size() * Result::coverage[i] - 1) / 100;
        std::nth_element(first, rank, distances.end());
        result.coverageMm[i] = *rank;
        first = rank;
    }
    result.histogramLimitMm = result.canFitNormal() ? 3.6 * result.sigmaMm : 0.01;
    result.sideLimitMm = std::max(0.01, result.maxDeviationMm * 1.05);
    result.cdfLimitMm = std::max(0.01, std::min(result.maxDeviationMm, 1.5 * result.coverageMm.back()));
    result.projected.reserve(result.validCount);
    result.side.fill(0, Result::sideCols * Result::sideRows);
    result.map.resize(Result::mapCols * Result::mapRows);
    const double scaleU = 1.0 / (result.maxU - result.minU);
    const double scaleV = 1.0 / (result.maxV - result.minV);
    for (const Vec& p : valid) {
        const double d = p.z();
        result.projected.append({float(p.x()), float(p.y()), float(d)});
        const double u = (p.x() - result.minU) * scaleU;
        const double v = (p.y() - result.minV) * scaleV;
        result.outside3Sigma += std::abs(d - result.meanMm) > 3 * result.sigmaMm;
        const double h = std::clamp((d - result.meanMm) / result.histogramLimitMm, -1.0, 1.0);
        ++result.bins[cellIndex((h + 1) * 0.5, int(result.bins.size()))];
        const int row = cellIndex((1 - d / result.sideLimitMm) * 0.5, Result::sideRows);
        ++result.side[row * Result::sideCols + cellIndex(u, Result::sideCols)];
        auto& cell = result.map[cellIndex(1 - v, Result::mapRows) * Result::mapCols + cellIndex(u, Result::mapCols)];
        ++cell.count;
        cell.meanMm += d;
        if (std::abs(d) <= result.cdfLimitMm) {
            const auto index = size_t(std::ceil(std::abs(d) / result.cdfLimitMm * (result.cumulative.size() - 1)));
            ++result.cumulative[index];
        }
    }
    for (auto& cell : result.map) {
        if (!cell.count) continue;
        cell.meanMm /= cell.count;
        result.mapLimitMm = std::max(result.mapLimitMm, std::abs(cell.meanMm));
    }
    result.mapLimitMm = std::max(0.01, result.mapLimitMm);
    for (size_t i = 1; i < result.cumulative.size(); ++i) {
        result.cumulative[i] += result.cumulative[i - 1];
    }
    result.elapsedMs = timer.nsecsElapsed() / 1e6;
    return result;
}

} // namespace PointCloudThickness

#include "PointCloudFilter.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <omp.h>
#include <unordered_map>
#include <vector>

namespace PointCloudFilter {
namespace {

using Position = std::array<float, 3>;
enum PointState : uint8_t { Kept, Noise, Removed };

// Project onto the sector bisector so wide sectors and the 0°/360° boundary
// use the same test, without computing angles for each return.
struct FovSector {
    double axisX, axisY, cosHalfWidth, minSlope, maxSlope;

    explicit FovSector(const FovRegion& region)
    {
        constexpr double rad = 3.14159265358979323846 / 180.0;
        const double center = (region.yawStart + region.yawStop) * 0.5 * rad;
        axisX = std::cos(center);
        axisY = std::sin(center);
        cosHalfWidth = std::cos((region.yawStop - region.yawStart) * 0.5 * rad);
        minSlope = std::tan(region.pitchStart * rad);
        maxSlope = std::tan(region.pitchStop * rad);
    }

    bool contains(const PointCloudPoint& p, double horizontal) const
    {
        const double tolerance = horizontal * std::numeric_limits<float>::epsilon();
        return p.z >= horizontal * minSlope - tolerance && p.z <= horizontal * maxSlope + tolerance &&
               p.x * axisX + p.y * axisY >= horizontal * cosHalfWidth - tolerance;
    }
};

float squaredDistance(const Position& a, const Position& b)
{
    const float x = a[0] - b[0], y = a[1] - b[1], z = a[2] - b[2];
    return x * x + y * y + z * z;
}

bool inRoi(const PointCloudPoint& p, const Config& c)
{
    if (c.boxEnabled && !c.roi.contains(p)) return false;
    const float xy = p.x * p.x + p.y * p.y;
    if (c.radialEnabled) {
        const float d2 = xy + p.z * p.z;
        if (d2 < c.radial.min * c.radial.min || d2 > c.radial.max * c.radial.max) return false;
    }
    if (!c.fovEnabled) return true;
    constexpr float degrees = 180.0f / 3.14159265358979323846f;
    return c.horizontal.contains(std::atan2(p.y, p.x) * degrees) &&
           c.vertical.contains(std::atan2(p.z, std::sqrt(xy)) * degrees);
}

struct Sample {
    Position xyz;
    int index;
};

// Leaves are contiguous. Both queries traverse the same tree, with the radius
// query ignoring points already rejected by the statistical pass.
class Neighborhood {
    struct Node {
        Position low, high;
        int begin, end;
        int left = -1, right = -1;
        int axis = 0;
        float split = 0;

        float distanceSquared(const Position& p) const
        {
            float sum = 0;
            for (int i = 0; i < 3; ++i) {
                const float d = std::max({low[i] - p[i], p[i] - high[i], 0.0f});
                sum += d * d;
            }
            return sum;
        }
    };

    std::vector<Sample>& samples;
    std::vector<Node> nodes;

    int build(int begin, int end)
    {
        const int id = int(nodes.size());
        Node node{samples[begin].xyz, samples[begin].xyz, begin, end};
        for (int i = begin + 1; i < end; ++i) {
            for (int a = 0; a < 3; ++a) {
                node.low[a] = std::min(node.low[a], samples[i].xyz[a]);
                node.high[a] = std::max(node.high[a], samples[i].xyz[a]);
            }
        }
        nodes.push_back(node);
        if (end - begin > 24) {
            int axis = 0;
            for (int a = 1; a < 3; ++a) {
                if (node.high[a] - node.low[a] > node.high[axis] - node.low[axis]) axis = a;
            }
            const int mid = (begin + end) / 2;
            std::nth_element(samples.begin() + begin, samples.begin() + mid, samples.begin() + end,
                             [axis](const Sample& a, const Sample& b) { return a.xyz[axis] < b.xyz[axis]; });
            node.axis = axis;
            node.split = samples[mid].xyz[axis];
            node.left = build(begin, mid);
            node.right = build(mid, end);
            nodes[id] = node;
        }
        return id;
    }

public:
    explicit Neighborhood(std::vector<Sample>& points) : samples(points)
    {
        nodes.reserve(points.size() / 8 + 1);
        build(0, int(points.size()));
    }

    template<class Query>
    void search(const Sample& center, Query& query, int id = 0) const
    {
        const Node& node = nodes[id];
        if (!query.accepts(node.distanceSquared(center.xyz))) return;
        if (node.left < 0) {
            for (int i = node.begin; i < node.end; ++i) {
                const Sample& p = samples[i];
                if (p.index == center.index) continue;
                const float d2 = squaredDistance(center.xyz, p.xyz);
                if (query.accepts(d2)) query.add(p.index, d2);
            }
            return;
        }
        const bool leftFirst = center.xyz[node.axis] < node.split;
        search(center, query, leftFirst ? node.left : node.right);
        search(center, query, leftFirst ? node.right : node.left);
    }
};

struct Nearest {
    int k;
    std::vector<float> distances;

    bool accepts(float d2) const { return int(distances.size()) < k || d2 < distances.front(); }
    void add(int, float d2)
    {
        if (int(distances.size()) < k) {
            distances.push_back(d2);
            if (int(distances.size()) == k) std::make_heap(distances.begin(), distances.end());
        } else {
            std::pop_heap(distances.begin(), distances.end());
            distances.back() = d2;
            std::push_heap(distances.begin(), distances.end());
        }
    }
};

struct RadiusCount {
    float radiusSquared;
    int remaining;
    const std::vector<PointState>& state;

    bool accepts(float d2) const { return remaining > 0 && d2 <= radiusSquared; }
    void add(int index, float) { if (state[index] == Kept) --remaining; }
};

void removeOutliers(std::vector<Sample>& samples, std::vector<PointState>& state, const Config& c)
{
    const int n = int(samples.size());
    const Neighborhood tree(samples);
    const int workers = std::min(omp_get_max_threads(), 1 + n / 512);
    if (c.statisticalEnabled && n > 1) {
        const int k = std::min(c.meanK, n - 1);
        std::vector<float> means(n);
#pragma omp parallel num_threads(workers) if(workers > 1)
        {
            Nearest query{k, {}};
            query.distances.reserve(k);
#pragma omp for schedule(static)
            for (int i = 0; i < n; ++i) {
                query.distances.clear();
                tree.search(samples[i], query);
                double sum = 0;
                for (float d2 : query.distances) sum += std::sqrt(d2);
                means[i] = float(sum / k);
            }
        }
        const double mean = std::accumulate(means.begin(), means.end(), 0.0) / n;
        double variance = 0;
        for (float d : means) variance += (d - mean) * (d - mean);
        const double limit = mean + c.stddev * std::sqrt(variance / (n - 1));
        for (int i = 0; i < n; ++i) {
            if (means[i] > limit) state[samples[i].index] = Noise;
        }
    }
    if (c.radiusEnabled) {
        // Every query must see the same population, independent of traversal order.
        std::vector<uint8_t> isolated(n);
#pragma omp parallel for schedule(static) num_threads(workers) if(workers > 1)
        for (int i = 0; i < n; ++i) {
            if (state[samples[i].index] == Noise) continue;
            RadiusCount query{c.radius * c.radius, c.minNeighbors, state};
            tree.search(samples[i], query);
            isolated[i] = query.remaining > 0;
        }
        for (int i = 0; i < n; ++i) {
            if (isolated[i]) state[samples[i].index] = Noise;
        }
    }
}

using Cell = std::array<int64_t, 3>;

struct CellHash {
    size_t operator()(const Cell& cell) const
    {
        return size_t(cell[0]) * 73856093u ^ size_t(cell[1]) * 19349663u ^ size_t(cell[2]) * 83492791u;
    }
};

void downsample(const std::vector<Sample>& samples, const Position& size, std::vector<PointState>& state)
{
    // Keep the measurement closest to each centroid so Tag, line, depth and
    // angles still describe a single sensor return.
    struct Voxel {
        Position sum{};
        int count = 0;
        float best = std::numeric_limits<float>::infinity();
        int index = -1;
    };
    std::unordered_map<Cell, Voxel, CellHash> grid;
    grid.reserve(samples.size());
    std::vector<Voxel*> cells(samples.size());
    for (size_t i = 0; i < samples.size(); ++i) {
        const auto& p = samples[i];
        if (state[p.index] == Noise) continue;
        Cell cell;
        for (int a = 0; a < 3; ++a) cell[a] = int64_t(std::floor(p.xyz[a] / size[a]));
        auto& voxel = grid[cell];
        cells[i] = &voxel;
        ++voxel.count;
        for (int a = 0; a < 3; ++a) voxel.sum[a] += p.xyz[a];
    }
    for (size_t i = 0; i < samples.size(); ++i) {
        if (!cells[i] || cells[i]->count == 1) continue;
        auto& voxel = *cells[i];
        const auto& p = samples[i];
        Position center;
        for (int a = 0; a < 3; ++a) center[a] = voxel.sum[a] / voxel.count;
        const float d2 = squaredDistance(p.xyz, center);
        if (d2 < voxel.best || (d2 == voxel.best && p.index < voxel.index)) {
            if (voxel.index >= 0) state[voxel.index] = Removed;
            voxel.best = d2;
            voxel.index = p.index;
        } else {
            state[p.index] = Removed;
        }
    }
}

} // namespace

QVector<PointCloudPoint> apply(QVector<PointCloudPoint> points, const Config& c)
{
    if (points.isEmpty() || !c.enabled()) return points;

    std::array<bool, 256> tags{};
    for (uint8_t tag : c.noiseTags) tags[tag] = true;
    std::vector<FovSector> sectors;
    for (const auto& region : c.fovRegions) {
        if (region.enabled) sectors.emplace_back(region);
    }
    const bool filterNoise = c.showNoisePoints || c.removeNoisePoints;
    const bool neighbors = filterNoise && (c.statisticalEnabled || c.radiusEnabled);
    const bool spatial = neighbors || c.voxelEnabled;
    std::vector<Sample> samples;
    if (spatial) samples.reserve(points.size());
    std::vector<PointState> state(points.size(), Kept);
    for (int i = 0; i < points.size(); ++i) {
        const auto& p = points.at(i);
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) || !inRoi(p, c)) continue;
        if (!sectors.empty()) {
            const double horizontal = std::sqrt(double(p.x) * p.x + double(p.y) * p.y);
            if (std::none_of(sectors.begin(), sectors.end(),
                             [&](const FovSector& sector) { return sector.contains(p, horizontal); })) {
                state[i] = Removed;
                continue;
            }
        }
        if (filterNoise && (tags[p.tag] || (c.passEnabled && c.pass.contains(p) != c.keepInside))) {
            state[i] = Noise;
        } else if (spatial) {
            samples.push_back({{p.x, p.y, p.z}, i});
        }
    }
    if (!samples.empty() && neighbors) removeOutliers(samples, state, c);
    if (c.voxelEnabled) downsample(samples, c.voxelSize, state);

    PointCloudPoint* data = points.data();
    const float red = c.noiseColor.redF(), green = c.noiseColor.greenF(), blue = c.noiseColor.blueF();
    int count = 0;
    for (int i = 0; i < points.size(); ++i) {
        if (state[i] == Removed || (state[i] == Noise && c.removeNoisePoints)) continue;
        data[i].highlightedNoise = state[i] == Noise && c.showNoisePoints;
        if (data[i].highlightedNoise) {
            data[i].r = red;
            data[i].g = green;
            data[i].b = blue;
        }
        if (count != i) data[count] = data[i];
        ++count;
    }
    points.resize(count);
    return points;
}

} // namespace PointCloudFilter

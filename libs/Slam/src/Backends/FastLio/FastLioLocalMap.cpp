#include "Backends/FastLio/FastLioLocalMap.h"

#include <algorithm>
#include <cmath>

FastLioLocalMap::FastLioLocalMap(double voxelSize)
    : voxelSize_(voxelSize),
      blockSize_(std::ceil(1.5 / voxelSize) * voxelSize)
{
}

void FastLioLocalMap::rebuild(const PointVector& points)
{
    blocks_.clear();
    pointCount_ = 0;
    insert(points, false);
}

void FastLioLocalMap::insert(const PointVector& points, bool downsample)
{
    for (const auto& p : points) {
        auto& sites = blocks_[Block{int(std::floor(p.x / blockSize_)),
                                    int(std::floor(p.y / blockSize_)),
                                    int(std::floor(p.z / blockSize_))}];
        Site candidate{p.x, p.y, p.z};
        if (downsample && !sites.empty()) {
            // Block boundaries coincide with map voxel boundaries. Keep the
            // sample closest to the centre, including duplicates in the seed scan.
            const double x = std::floor(p.x / voxelSize_) * voxelSize_;
            const double y = std::floor(p.y / voxelSize_) * voxelSize_;
            const double z = std::floor(p.z / voxelSize_) * voxelSize_;
            const Site center{float(x + voxelSize_ / 2), float(y + voxelSize_ / 2), float(z + voxelSize_ / 2)};
            auto end = std::remove_if(sites.begin(), sites.end(), [&](const Site& s) {
                if (s.x < x || s.x >= x + voxelSize_ || s.y < y || s.y >= y + voxelSize_
                    || s.z < z || s.z >= z + voxelSize_) return false;
                if (s.squaredDistance(center) < candidate.squaredDistance(center)) candidate = s;
                return true;
            });
            pointCount_ -= int(sites.end() - end);
            sites.erase(end, sites.end());
        }
        sites.push_back(candidate);
        ++pointCount_;
    }
}

void FastLioLocalMap::retain(const FastLioMapBounds& bounds)
{
    for (auto it = blocks_.begin(); it != blocks_.end();) {
        const auto& key = it.key();
        const double low[] = {key.x * blockSize_, key.y * blockSize_, key.z * blockSize_};
        bool inside = true, outside = false;
        for (int i = 0; i < 3; ++i) {
            inside &= low[i] >= bounds.vertex_min[i] && low[i] + blockSize_ <= bounds.vertex_max[i];
            outside |= low[i] >= bounds.vertex_max[i] || low[i] + blockSize_ <= bounds.vertex_min[i];
        }
        if (inside) {
            ++it;
            continue;
        }
        auto& sites = it.value();
        pointCount_ -= int(sites.size());
        if (!outside) {
            sites.erase(std::remove_if(sites.begin(), sites.end(), [&](const Site& s) {
                return s.x < bounds.vertex_min[0] || s.x >= bounds.vertex_max[0]
                    || s.y < bounds.vertex_min[1] || s.y >= bounds.vertex_max[1]
                    || s.z < bounds.vertex_min[2] || s.z >= bounds.vertex_max[2];
            }), sites.end());
        }
        if (outside || sites.empty()) {
            it = blocks_.erase(it);
        } else {
            pointCount_ += int(sites.size());
            ++it;
        }
    }
}

void FastLioLocalMap::nearest(const PointType& query, PointVector& matches) const
{
    // FAST-LIO accepts a plane only if its fifth neighbour is within sqrt(5) m.
    // A block spans >= 1.5 m, so at most two blocks on either side intersect
    // that sphere. Visit nearby faces first and tighten the bound as we go.
    struct Axis {
        int index[5];
        float distance2[5];
    };
    auto axis = [this](float value) {
        const int i = int(std::floor(value / blockSize_));
        const double offset = value - i * blockSize_;
        const int sign = offset < blockSize_ * 0.5 ? -1 : 1;
        const double a = std::min(offset, blockSize_ - offset), b = blockSize_ - a;
        auto square = [](float d) { return d * d; };
        return Axis{{i, i + sign, i - sign, i + 2 * sign, i - 2 * sign},
                    {0, square(a), square(b), square(blockSize_ + a), square(blockSize_ + b)}};
    };
    const Axis x = axis(query.x), y = axis(query.y), z = axis(query.z);
    const Site q{query.x, query.y, query.z};
    float limit = 5.f;
    float distances[NUM_MATCH_POINTS];
    const Site* best[NUM_MATCH_POINTS];
    int count = 0;
    for (int iz = 0; iz < 5 && z.distance2[iz] <= limit; ++iz) {
        for (int iy = 0; iy < 5; ++iy) {
            const float yz = z.distance2[iz] + y.distance2[iy];
            if (yz > limit) break;
            for (int ix = 0; ix < 5 && yz + x.distance2[ix] <= limit; ++ix) {
                const auto it = blocks_.constFind(Block{x.index[ix], y.index[iy], z.index[iz]});
                if (it == blocks_.cend()) continue;
                for (const Site& s : it.value()) {
                    const float d = q.squaredDistance(s);
                    if (d > limit || (count == NUM_MATCH_POINTS && d == limit)) continue;
                    int j = std::min(count, NUM_MATCH_POINTS - 1);
                    while (j && d < distances[j - 1]) {
                        distances[j] = distances[j - 1];
                        best[j] = best[j - 1];
                        --j;
                    }
                    distances[j] = d;
                    best[j] = &s;
                    if (count < NUM_MATCH_POINTS) ++count;
                    if (count == NUM_MATCH_POINTS) limit = distances[count - 1];
                }
            }
        }
    }
    matches.resize(count);
    for (int i = 0; i < count; ++i) {
        matches[i].x = best[i]->x;
        matches[i].y = best[i]->y;
        matches[i].z = best[i]->z;
    }
}

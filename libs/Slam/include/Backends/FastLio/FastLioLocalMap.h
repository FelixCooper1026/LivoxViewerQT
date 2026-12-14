#pragma once

#include <deque>
#include "common_lib.h"

#include <QHash>
#include <vector>

struct FastLioMapBounds {
    float vertex_min[3];
    float vertex_max[3];
};

// One writer between scans. All IEKF workers query the same immutable blocks.
class FastLioLocalMap {
public:
    explicit FastLioLocalMap(double voxelSize);
    void rebuild(const PointVector& points);
    void insert(const PointVector& points, bool downsample);
    void retain(const FastLioMapBounds& bounds);
    void nearest(const PointType& query, PointVector& matches) const;
    int size() const { return pointCount_; }

private:
    struct Block {
        int x, y, z;
        bool operator==(const Block& other) const {
            return x == other.x && y == other.y && z == other.z;
        }
        friend size_t qHash(const Block& key, size_t seed) {
            return qHashMulti(seed, key.x, key.y, key.z);
        }
    };
    struct Site {
        float x, y, z;
        float squaredDistance(const Site& p) const {
            const float dx = x - p.x, dy = y - p.y, dz = z - p.z;
            return dx * dx + dy * dy + dz * dz;
        }
    };

    const double voxelSize_;
    const double blockSize_;
    QHash<Block, std::vector<Site>> blocks_;
    int pointCount_ = 0;
};

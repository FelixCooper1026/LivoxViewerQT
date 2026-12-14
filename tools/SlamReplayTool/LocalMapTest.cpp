#include "Backends/FastLio/FastLioLocalMap.h"

#include <algorithm>
#include <cstdio>
#include <random>

int testFastLioLocalMap()
{
    std::mt19937 rng(42);
    std::uniform_real_distribution<float> coordinate(-9.f, 9.f);
    auto sample = [&]() {
        PointType p{};
        p.x = coordinate(rng);
        p.y = coordinate(rng);
        p.z = coordinate(rng);
        return p;
    };
    int cases = 0;
    for (double leaf : {0.1, 0.3, 0.5, 0.8, 2.0}) {
        FastLioLocalMap map(leaf);
        PointVector cloud(2500), matches;
        std::generate(cloud.begin(), cloud.end(), sample);
        map.rebuild(cloud);
        const FastLioMapBounds bounds{{-6.5f, -5.f, -3.f}, {3.f, 7.f, 8.f}};
        for (int pass = 0; pass < 2; ++pass) {
            if (pass) {
                map.retain(bounds);
                cloud.erase(std::remove_if(cloud.begin(), cloud.end(), [](const PointType& p) {
                    return p.x < -6.5f || p.x >= 3.f || p.y < -5.f || p.y >= 7.f || p.z < -3.f || p.z >= 8.f;
                }), cloud.end());
            }
            if (map.size() != int(cloud.size())) return 1;
            for (int i = 0; i < 1000; ++i) {
                auto query = sample();
                if (i < 100) query.x = 1.5f * (i % 11 - 5);
                map.nearest(query, matches);
                std::vector<float> reference;
                for (const auto& p : cloud) {
                    const float d = calc_dist(p, query);
                    if (d <= 5.f) reference.push_back(d);
                }
                std::sort(reference.begin(), reference.end());
                if (reference.size() > NUM_MATCH_POINTS) reference.resize(NUM_MATCH_POINTS);
                if (matches.size() != reference.size()) return 2;
                for (size_t j = 0; j < matches.size(); ++j)
                    if (calc_dist(matches[j], query) != reference[j]) return 3;
                ++cases;
            }
        }
    }

    FastLioLocalMap map(0.5);
    PointVector seed(3), matches;
    seed[0].x = -0.49f;
    seed[1].x = -0.01f;
    seed[2].x = 1.f;
    seed[2].y = 2.f;
    map.rebuild(seed);
    PointVector added(1);
    added[0].x = -0.25f;
    map.insert(added, true);
    map.nearest(PointType{}, matches);
    if (map.size() != 2 || matches.size() != 2 || matches[0].x != -0.25f ||
        calc_dist(matches[1], PointType{}) != 5.f) return 4;
    std::printf("LOCAL_MAP_OK bruteForce=%d\n", cases);
    return 0;
}

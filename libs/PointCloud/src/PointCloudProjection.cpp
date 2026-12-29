#include "PointCloudProjection.h"

#include <cmath>

namespace PointCloudProjection {

namespace {

constexpr float kPi = 3.14159265358979323846f;

} // namespace

PointCloudPoint projectSpherical(uint32_t depthRaw,
                                 uint16_t thetaRaw,
                                 uint16_t phiRaw,
                                 uint8_t reflectivity,
                                 uint8_t tag,
                                 const SphericalConfig& config)
{
    PointCloudPoint point{};
    float depth = depthRaw / 1000.0f;
    point.spherical = true;
    point.theta = thetaRaw / 100.0f;
    point.phi = phiRaw / 100.0f;
    point.depth = depth;
    point.reflectivity = reflectivity;
    point.tag = tag;

    if (depthRaw == 0) {
        return point;
    }

    const float theta = thetaRaw / 100.0f * kPi / 180.0f;
    const float phi = phiRaw / 100.0f * kPi / 180.0f;

    if (config.depthProjectionEnabled && config.depthMeters > 0.0f) {
        depth = config.depthMeters;
    }

    if (config.planarProjectionEnabled) {
        float phiDeg = phi * 180.0f / kPi;
        float thetaDeg = theta * 180.0f / kPi;
        if (phiDeg > 180.0f) {
            phiDeg -= 360.0f;
        }
        thetaDeg = 90.0f - thetaDeg;

        point.x = config.planarRadius * phiDeg / 180.0f;
        point.y = config.planarRadius * thetaDeg / 90.0f;
        point.z = 0.0f;
    } else {
        point.x = depth * std::sin(theta) * std::cos(phi);
        point.y = depth * std::sin(theta) * std::sin(phi);
        point.z = depth * std::cos(theta);
    }

    return point;
}

void projectCartesianToSphere(PointCloudPoint* points, std::size_t count, float radius)
{
    for (std::size_t i = 0; i < count; ++i) {
        PointCloudPoint& point = points[i];
        const float distanceSquared = point.x * point.x + point.y * point.y + point.z * point.z;
        if (distanceSquared == 0.0f) {
            continue;
        }

        const float scale = radius / std::sqrt(distanceSquared);
        point.x *= scale;
        point.y *= scale;
        point.z *= scale;
    }
}

void projectCartesianToPlane(PointCloudPoint* points, std::size_t count, float radius)
{
    const float azimuthScale = radius / kPi;
    const float elevationScale = 2.0f * azimuthScale;
    for (std::size_t i = 0; i < count; ++i) {
        PointCloudPoint& point = points[i];
        if (point.spherical) {
            if (point.depth == 0.0f) continue;
            point.x = radius * (point.phi > 180.0f ? point.phi - 360.0f : point.phi) / 180.0f;
            point.y = radius * (90.0f - point.theta) / 90.0f;
            point.z = 0.0f;
            continue;
        }

        const float horizontalSquared = point.x * point.x + point.y * point.y;
        if (horizontalSquared == 0.0f && point.z == 0.0f) {
            continue;
        }

        point.x = azimuthScale * std::atan2(point.y, point.x);
        point.y = elevationScale * std::atan2(point.z, std::sqrt(horizontalSquared));
        point.z = 0.0f;
    }
}

} // namespace PointCloudProjection

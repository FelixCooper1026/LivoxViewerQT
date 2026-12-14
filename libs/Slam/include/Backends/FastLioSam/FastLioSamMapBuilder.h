#ifndef SLAM_BACKENDS_FASTLIOSAM_FASTLIOSAMMAPBUILDER_H
#define SLAM_BACKENDS_FASTLIOSAM_FASTLIOSAMMAPBUILDER_H

#include "Backends/FastLioSam/FastLioSamBackendState.h"

#include <Eigen/Geometry>

Eigen::Affine3f pclPointToAffine3f(const PointTypePose& point);
float pointDistance(const PointType& lhs, const PointType& rhs);
void reconstructIKdTree(FastLioAlgorithmState& state);

#endif // SLAM_BACKENDS_FASTLIOSAM_FASTLIOSAMMAPBUILDER_H

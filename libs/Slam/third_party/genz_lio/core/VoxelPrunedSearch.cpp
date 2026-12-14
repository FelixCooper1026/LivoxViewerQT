// This file is part of GenZ-LIO, released under the GNU GPL v2.
#include "VoxelPrunedSearch.hpp"

#include <algorithm>
#include <cmath>

namespace genz_lio {

void associateEuclidean(const PointWithCov &query, const std::vector<MapPoint> &neighbors,
                        MapPoint &closest_neighbor, double &squared_closest_distance,
                        bool &updated, const double squared_point_sigma_threshold) {
  for (const auto &neighbor : neighbors) {
    const double squared_distance = (neighbor.point - query.point_world).squaredNorm();
    if (squared_distance >= squared_point_sigma_threshold) continue;
    if (squared_closest_distance <= squared_distance) continue;

    closest_neighbor = neighbor;
    squared_closest_distance = squared_distance;
    updated = true;
  }
}

static void considerCenter(const PointWithCov &query, const MapPoint &center,
                           double &closest, bool &updated, double threshold, int &searched) {
  const double distance = (center.point - query.point_world).squaredNorm();
  if (distance < threshold && distance < closest) {
    closest = distance;
    updated = true;
  }
  ++searched;
}

static void buildPlaneResidual(const PointWithCov &pv, const OctoTree *root,
                               double sigma_num, bool &found, double &prob,
                               PointToPlaneMatch &match) {
  const Vec3 &p = pv.point_world;
  for (const OctoTree *cell : root->planar_cells_) {
    const Plane &plane = *cell->plane_ptr_;
    const float distance = std::abs(plane.normal(0) * p(0) + plane.normal(1) * p(1) +
                                    plane.normal(2) * p(2) + plane.d);
    const Vec3 offset = p - plane.center;
    const float squared = offset.x() * offset.x() + offset.y() * offset.y() + offset.z() * offset.z();
    if (!(std::sqrt(squared - distance * distance) <= 3.0 * plane.radius)) continue;
    Eigen::Matrix<double, 1, 6> J;
    J.head<3>() = offset;
    J.tail<3>() = -plane.normal;
    double variance = J * plane.plane_cov * J.transpose();
    variance += plane.normal.transpose() * pv.cov * plane.normal;
    const double sigma = std::sqrt(variance);
    if (!(distance < sigma_num * sigma)) continue;
    found = true;
    const double likelihood = (1.0 / sigma) * std::exp(-0.5 * distance * distance / variance);
    if (likelihood <= prob) continue;
    prob = likelihood;
    match.point = pv.point;
    match.point_world = p;
    match.plane_cov = plane.plane_cov;
    match.normal = plane.normal;
    match.center = plane.center;
    match.d = plane.d;
    match.layer = cell->layer_;
    match.cov_lidar = pv.cov_lidar;
  }
}

void buildPointResidual(const PointWithCov &pv, const OctoTree *current_octo,
                                const double squared_point_sigma_threshold,
                                bool &point_match_found,
                                double &squared_closest_distance, PointToPointMatch &point_match,
                                int &point_search_count) {
  const int current_layer = current_octo->layer_;
  const int max_layer = current_octo->max_layer_;

  Eigen::Vector3d p_w = pv.point_world;
  if (current_octo->plane().is_plane) {
    bool updated = false;

    MapPoint closest_neighbor = current_octo->pv_center;
    considerCenter(pv, closest_neighbor, squared_closest_distance, updated,
                   squared_point_sigma_threshold, point_search_count);
    const auto &neighbors = current_octo->grid_points_;
    associateEuclidean(pv, neighbors, closest_neighbor,
                                        squared_closest_distance, updated,
                                        squared_point_sigma_threshold);
    point_search_count += neighbors.size();

    if (updated) {
      point_match_found = true;
      point_match.point = pv.point;
      point_match.point_world = pv.point_world;
      point_match.cov_lidar = pv.cov_lidar;
      point_match.point_center = closest_neighbor.point;
      point_match.point_cov = closest_neighbor.cov;
    }
    return;
  } else {
    bool updated = false;
    MapPoint closest_neighbor = current_octo->pv_center;
    if (!(current_octo->init_octo_)){ 
      const auto &neighbors = current_octo->temp_points_;
      associateEuclidean(pv, neighbors, closest_neighbor,
                                          squared_closest_distance, updated,
                                          squared_point_sigma_threshold);
      point_search_count += neighbors.size();

    }
    else if(current_layer == max_layer - 1){
      considerCenter(pv, closest_neighbor, squared_closest_distance, updated,
                     squared_point_sigma_threshold, point_search_count);

      const auto &neighbors = current_octo->grid_points_;
      associateEuclidean(pv, neighbors, closest_neighbor,
                                          squared_closest_distance, updated,
                                          squared_point_sigma_threshold);
      point_search_count += neighbors.size();

    }
    if (updated) {  // Either uninitialized or at the deepest layer, so there is nothing below.
      point_match_found = true;
      point_match.point = pv.point;
      point_match.point_world = pv.point_world;
      point_match.cov_lidar = pv.cov_lidar;
      point_match.point_center = closest_neighbor.point;
      point_match.point_cov = closest_neighbor.cov;
      return;
    }

    if (!(current_octo->init_octo_))  return;

    if (current_layer < max_layer-1) {
      for (size_t leafnum = 0; leafnum < 8; leafnum++) {
        if (current_octo->leaves_[leafnum] != nullptr) {

          OctoTree *leaf_octo = current_octo->leaves_[leafnum];
          buildPointResidual(pv, leaf_octo,
                                    squared_point_sigma_threshold,point_match_found,
                                    squared_closest_distance, point_match, point_search_count);
        }
      }
      return;
    } else {
      return;
    }
  }
}

double getDistanceToNeighborVoxel(const Vec3i voxel_shift, const VoxelKey  near_position, const Vec3 loc_xyz, const double voxel_size) {
  double squared_dist_to_near;
  double mag_voxel_shift = std::abs(voxel_shift.x()) + std::abs(voxel_shift.y()) + std::abs(voxel_shift.z());
  Vec3 near_loc_xyz(near_position.x * voxel_size, near_position.y * voxel_size, near_position.z * voxel_size);
  // A neighbour on the negative side is measured from the current cell, so one
// voxel size is added back.
  // For a point at -0.8 inside cell -1 looking towards cell -2, the closest
// approach to that neighbour is the boundary at -1.
  if (voxel_shift.x() == -1) near_loc_xyz.x() += voxel_size;
  if (voxel_shift.y() == -1) near_loc_xyz.y() += voxel_size;
  if (voxel_shift.z() == -1) near_loc_xyz.z() += voxel_size;

  const double dx = near_loc_xyz.x() - loc_xyz.x();
  const double dy = near_loc_xyz.y() - loc_xyz.y();
  const double dz = near_loc_xyz.z() - loc_xyz.z();

  if (mag_voxel_shift == 3) {
    squared_dist_to_near = dx*dx + dy*dy + dz*dz;
  }
  else if(mag_voxel_shift == 2) {
    if (voxel_shift.x() == 0)       squared_dist_to_near = dy*dy + dz*dz;
    else if (voxel_shift.y()== 0)   squared_dist_to_near = dz*dz + dx*dx;
    else                            squared_dist_to_near = dx*dx + dy*dy;

  }
  else {
    if (voxel_shift.x() != 0)       squared_dist_to_near = dx*dx;
    else if (voxel_shift.y() != 0)  squared_dist_to_near = dy*dy;
    else                            squared_dist_to_near = dz*dz;
  }

  return squared_dist_to_near;
}

void buildHybridResidualListPerPointRange(const tsl::robin_map<VoxelKey, OctoTree *, VoxelHash> &voxel_map,
                                          const double voxel_size, 
                                          const double sigma_num,
                                          const double point_sigma_num,
                                          const double initial_threshold,
                                          const double max_range_motion,
                                          const Eigen::Quaterniond &rot, const Vec3 &pos, const int num_samples,
                          const std::vector<PointWithCov> &pv_list,
                                          std::vector<PointToPlaneMatch> &plane_matches,
                                          std::vector<PointToPointMatch> &point_matches) {

  // Workers write disjoint slots. Compact in scan order after the barrier,
  // so the Kalman update sees exactly the same residual order on every run.
  const int count = static_cast<int>(pv_list.size());
  plane_matches.resize(count);
  point_matches.resize(count);
  std::vector<unsigned char> correspondence_type(count);
  const double rot_scale = std::sin(0.5 * Eigen::AngleAxisd(rot).angle());
  const double translation = pos.norm();
#pragma omp parallel for schedule(static)
  for (int i = 0; i < count; ++i) {
    const PointWithCov &pv = pv_list[i];
    const Vec3& loc_xyz = pv.point_world;
    VoxelKey position(loc_xyz / voxel_size);

    auto iter = voxel_map.find(position);

    if (iter != voxel_map.end()) {
      OctoTree *current_octo = iter->second;
      auto &plane_match = plane_matches[i];
      auto &point_match = point_matches[i];
      bool plane_match_found = false, point_match_found = false;
      double prob = 0;
      int point_search_count = 0;

      buildPlaneResidual(pv, current_octo, sigma_num, plane_match_found, prob, plane_match);
      point_match.num_candidate_voxels = 1;

      if (!plane_match_found) {

        VoxelKey nearest_position = position;
        Vec3i max_voxel_shift = Vec3i::Zero();

        const double searching_threshold = current_octo->quater_length_*2.0/3.0;
        for (int j=0; j<3 ; j++) {
          if (loc_xyz(j) > (current_octo->voxel_center_[j] + searching_threshold)) max_voxel_shift(j) = 1;
          else if (loc_xyz(j) < (current_octo->voxel_center_[j] - searching_threshold)) max_voxel_shift(j) = -1;
        }

        double closest_distance_to_surf = voxel_size;
        int near_surf = -1;
        const Vec3i current_position(position.x, position.y, position.z);
        for (int j =0; j<3; j++) {
          if (max_voxel_shift(j) == 0) continue;
          const double dist_to_surf = (max_voxel_shift(j) > 0) ?
            std::abs((current_position(j) + max_voxel_shift(j)) * voxel_size - loc_xyz(j)) :
            std::abs((current_position(j)) * voxel_size - loc_xyz(j));

          if (dist_to_surf < closest_distance_to_surf) {
            closest_distance_to_surf = dist_to_surf;
            near_surf = j;
          }
        }

        if (near_surf == 0)       nearest_position.x += max_voxel_shift.x();
        else if (near_surf == 1)  nearest_position.y += max_voxel_shift.y();
        else if (near_surf == 2)  nearest_position.z += max_voxel_shift.z();

        const OctoTree *nearest = nullptr;
        if (near_surf != -1) {
          auto it = voxel_map.find(nearest_position);
          if (it != voxel_map.end()) {
            nearest = it->second;
            buildPlaneResidual(pv, nearest, sigma_num, plane_match_found, prob, plane_match);
            point_match.num_candidate_voxels++;
          }
        }

        // A valid plane always wins. Only visit point candidates when both
        // plane searches failed, preserving their original order and counts.
        if (!plane_match_found) {
          const double range = std::clamp(pv.point.norm(), 0.1, max_range_motion);
          const double motion = translation + 2.0 * range * rot_scale;
          const double initial = initial_threshold * initial_threshold;
          const double variance = num_samples > 1 ? std::max(initial, motion * motion) : initial;
          const double squared_point_sigma_threshold = point_sigma_num * point_sigma_num * variance;
          double squared_closest_distance = squared_point_sigma_threshold;
          buildPointResidual(pv, current_octo, squared_point_sigma_threshold, point_match_found,
                             squared_closest_distance, point_match, point_search_count);
          if (near_surf != -1) {
            if (nearest && closest_distance_to_surf * closest_distance_to_surf < squared_closest_distance)
              buildPointResidual(pv, nearest, squared_point_sigma_threshold, point_match_found,
                                 squared_closest_distance, point_match, point_search_count);
            // Faces, then edges, then the corner. No per-query vector.
            const int axes = (max_voxel_shift.x() != 0) | ((max_voxel_shift.y() != 0) << 1)
                           | ((max_voxel_shift.z() != 0) << 2);
            for (int mask : {1, 2, 4, 3, 5, 6, 7}) {
              if ((mask & axes) != mask) continue;
              const Vec3i voxel_shift(mask & 1 ? max_voxel_shift.x() : 0,
                                      mask & 2 ? max_voxel_shift.y() : 0,
                                      mask & 4 ? max_voxel_shift.z() : 0);
              VoxelKey near_position = position;
              near_position.x += voxel_shift.x();
              near_position.y += voxel_shift.y();
              near_position.z += voxel_shift.z();

              if (near_position == nearest_position)  continue;
              double squared_dist_to_near = getDistanceToNeighborVoxel(voxel_shift, near_position, loc_xyz, voxel_size);
              if (squared_dist_to_near >= squared_closest_distance || squared_dist_to_near >= squared_point_sigma_threshold) continue;

              auto iter_near = voxel_map.find(near_position);
              if (iter_near != voxel_map.end()) {
                buildPointResidual(pv, iter_near->second,
                                          squared_point_sigma_threshold,point_match_found,
                                          squared_closest_distance, point_match, point_search_count);
                point_match.num_candidate_voxels++;
              }
            }
          }
        }
      }
      point_match.num_neighbors = point_search_count;

      correspondence_type[i] = plane_match_found ? 1 : point_match_found ? 2 : 0;
    }
  }
  int planes = 0, points = 0;
  for (int i = 0; i < count; ++i) {
    if (correspondence_type[i] == 1) {
      if (planes != i) plane_matches[planes] = plane_matches[i];
      ++planes;
    } else if (correspondence_type[i] == 2) {
      if (points != i) point_matches[points] = point_matches[i];
      ++points;
    }
  }
  plane_matches.resize(planes);
  point_matches.resize(points);
}

void buildPlaneResidualList(const tsl::robin_map<VoxelKey, OctoTree *, VoxelHash> &voxel_map,
                          const double voxel_size, const double sigma_num,
                          const std::vector<PointWithCov> &pv_list,
                          std::vector<PointToPlaneMatch> &plane_matches,
                          std::vector<Eigen::Vector3d> &non_match) {
  const int count = static_cast<int>(pv_list.size());
  plane_matches.resize(count);
  non_match.clear();
  std::vector<unsigned char> matched(count);
#pragma omp parallel for schedule(static)
  for (int i = 0; i < count; ++i) {
    const PointWithCov &pv = pv_list[i];
    const Vec3& loc_xyz = pv.point_world;
    VoxelKey position(loc_xyz / voxel_size);
    // The root voxel the query point falls in.
    auto iter = voxel_map.find(position);

    if (iter != voxel_map.end()) {
      OctoTree *current_octo = iter->second;
      auto &plane_match = plane_matches[i];
      bool plane_match_found = false;
      double prob = 0;

      buildPlaneResidual(pv, current_octo, sigma_num,
                                plane_match_found, prob, plane_match);
      if (!plane_match_found) {
        VoxelKey near_position = position;

        Vec3i max_voxel_shift = Vec3i::Zero();

        const double searching_threshold = current_octo->quater_length_;
        for (int j=0; j<3 ; j++) {
          if (loc_xyz(j) > (current_octo->voxel_center_[j] + searching_threshold)) max_voxel_shift(j) = 1;
          else if (loc_xyz(j) < (current_octo->voxel_center_[j] - searching_threshold)) max_voxel_shift(j) = -1;
        }

        double closest_distance_to_surf = voxel_size;
        int near_surf = -1;
        const Vec3i current_position(position.x, position.y, position.z);
        for (int j =0; j<3; j++) {
          if (max_voxel_shift(j) == 0) continue;
          const double dist_to_surf = (max_voxel_shift(j) > 0) ?
            std::abs((current_position(j) + max_voxel_shift(j)) * voxel_size - loc_xyz(j)) :
            std::abs((current_position(j)) * voxel_size - loc_xyz(j));

          if (dist_to_surf < closest_distance_to_surf) {
            closest_distance_to_surf = dist_to_surf;
            near_surf = j;
          }
        }

        if (near_surf == 0)       near_position.x += max_voxel_shift.x();
        else if (near_surf == 1)  near_position.y += max_voxel_shift.y();
        else if (near_surf == 2)  near_position.z += max_voxel_shift.z();

        if (near_surf != -1) {
          auto iter_near = voxel_map.find(near_position);
          if (iter_near != voxel_map.end()) {
            buildPlaneResidual(pv, iter_near->second, sigma_num,
                                      plane_match_found, prob, plane_match);
          }
        }

      }
      matched[i] = plane_match_found;
    }
  }
  int planes = 0;
  for (int i = 0; i < count; ++i) {
    if (matched[i]) {
      if (planes != i) plane_matches[planes] = plane_matches[i];
      ++planes;
    } else {
      non_match.push_back(pv_list[i].point);
    }
  }
  plane_matches.resize(planes);
}

}  // namespace genz_lio

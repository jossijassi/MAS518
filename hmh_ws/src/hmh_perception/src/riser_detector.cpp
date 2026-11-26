#include "hmh_perception/riser_detector.hpp"

#include <cmath>
#include <utility>

namespace hmh_perception
{

namespace
{
double distanceBetween(const Point2D & first, const Point2D & second)
{
  return std::hypot(first.x - second.x, first.y - second.y);
}
}  // namespace

RiserDetector::RiserDetector(const RiserDetectorConfig & config)
: config_(config)
{
}

std::optional<RiserDetection> RiserDetector::detect(
  const std::vector<Point2D> & scan_points,
  const std::optional<RiserDetection> & previous_detection) const
{
  const std::vector<Point2D> points_in_roi = filterRegionOfInterest(scan_points);
  const std::vector<std::vector<Point2D>> clusters = clusterPoints(points_in_roi);

  std::vector<RiserDetection> candidates;
  for (const auto & cluster : clusters) {
    const std::optional<RiserDetection> candidate = fitCircleWithKnownRadius(cluster);
    if (candidate) {
      candidates.push_back(*candidate);
    }
  }
  if (candidates.empty()) {
    return std::nullopt;
  }

  // Tracking: prefer the candidate closest to where the riser was in the last scan
  if (previous_detection) {
    const Point2D previous_center{previous_detection->center_x, previous_detection->center_y};
    const RiserDetection * closest_candidate = nullptr;
    double closest_distance = config_.maximum_jump_between_scans;
    for (const auto & candidate : candidates) {
      const double distance_to_previous =
        distanceBetween({candidate.center_x, candidate.center_y}, previous_center);
      if (distance_to_previous <= closest_distance) {
        closest_distance = distance_to_previous;
        closest_candidate = &candidate;
      }
    }
    if (closest_candidate) {
      return *closest_candidate;
    }
  }

  // No previous position (or it was lost): take the candidate with the best circle fit
  const RiserDetection * best_candidate = &candidates.front();
  for (const auto & candidate : candidates) {
    if (candidate.rms_residual < best_candidate->rms_residual) {
      best_candidate = &candidate;
    }
  }
  return *best_candidate;
}

// Keeps only points inside the region of interest, removing deck, walls etc.
std::vector<Point2D> RiserDetector::filterRegionOfInterest(
  const std::vector<Point2D> & points) const
{
  const Point2D roi_center{config_.roi_center_x, config_.roi_center_y};

  std::vector<Point2D> points_in_roi;
  points_in_roi.reserve(points.size());
  for (const auto & point : points) {
    if (distanceBetween(point, roi_center) <= config_.roi_radius) {
      points_in_roi.push_back(point);
    }
  }
  return points_in_roi;
}

// Breakpoint clustering: walk through the points in scan order and start a
// new cluster wherever the jump to the previous point is larger than cluster_gap.
std::vector<std::vector<Point2D>> RiserDetector::clusterPoints(
  const std::vector<Point2D> & points) const
{
  std::vector<std::vector<Point2D>> clusters;
  if (points.empty()) {
    return clusters;
  }

  clusters.push_back({points.front()});
  for (std::size_t point_index = 1; point_index < points.size(); ++point_index) {
    const double gap_to_previous = distanceBetween(points[point_index], points[point_index - 1]);
    if (gap_to_previous > config_.cluster_gap) {
      clusters.emplace_back();  // start a new, empty cluster
    }
    clusters.back().push_back(points[point_index]);
  }

  // 360° scan: an object across the start/end of the scan is split in two, so merge them
  if (clusters.size() > 1 &&
    distanceBetween(points.back(), points.front()) <= config_.cluster_gap)
  {
    std::vector<Point2D> & last_cluster = clusters.back();
    last_cluster.insert(last_cluster.end(), clusters.front().begin(), clusters.front().end());
    clusters.erase(clusters.begin());
  }

  // Drop clusters that are too small (noise)
  std::vector<std::vector<Point2D>> large_enough_clusters;
  for (auto & cluster : clusters) {
    if (static_cast<int>(cluster.size()) >= config_.minimum_cluster_points) {
      large_enough_clusters.push_back(std::move(cluster));
    }
  }
  return large_enough_clusters;
}

// Least-squares fit of a circle with known radius R. Finds the center that
// minimizes sum((distance(point, center) - R)^2) using Gauss-Newton.
std::optional<RiserDetection> RiserDetector::fitCircleWithKnownRadius(
  const std::vector<Point2D> & cluster) const
{
  const double radius = config_.riser_radius;

  if (static_cast<int>(cluster.size()) < config_.minimum_cluster_points) {
    return std::nullopt;
  }

  // The lidar sees almost half the riser, so the cluster should be close to one diameter
  // wide. Wider = wall. Much narrower = short flat segment, which fits any large circle.
  const double cluster_width = distanceBetween(cluster.front(), cluster.back());
  const double diameter = 2.0 * radius;
  if (cluster_width > diameter * 1.1 || cluster_width < diameter * config_.minimum_width_fraction) {
    return std::nullopt;
  }

  double centroid_x = 0.0;
  double centroid_y = 0.0;
  for (const auto & point : cluster) {
    centroid_x += point.x;
    centroid_y += point.y;
  }
  centroid_x /= static_cast<double>(cluster.size());
  centroid_y /= static_cast<double>(cluster.size());

  const double centroid_distance_from_lidar = std::hypot(centroid_x, centroid_y);
  if (centroid_distance_from_lidar < 1e-6) {
    return std::nullopt;
  }

  // Initial guess: one radius behind the centroid, seen from the lidar.
  // An arc has two possible centers; starting behind it picks the right one.
  double center_x = centroid_x + radius * centroid_x / centroid_distance_from_lidar;
  double center_y = centroid_y + radius * centroid_y / centroid_distance_from_lidar;

  constexpr int maximum_iterations = 20;
  constexpr double convergence_threshold = 1e-6;  // [m]

  for (int iteration = 0; iteration < maximum_iterations; ++iteration) {
    // Build the normal equations (J^T J) * step = -(J^T r)
    double jtj_xx = 0.0;
    double jtj_xy = 0.0;
    double jtj_yy = 0.0;
    double jtr_x = 0.0;
    double jtr_y = 0.0;

    for (const auto & point : cluster) {
      const double offset_x = point.x - center_x;
      const double offset_y = point.y - center_y;
      const double distance_to_center = std::hypot(offset_x, offset_y);
      if (distance_to_center < 1e-9) {
        continue;
      }
      const double residual = distance_to_center - radius;

      // Derivative of the residual with respect to the center
      const double derivative_x = -offset_x / distance_to_center;
      const double derivative_y = -offset_y / distance_to_center;

      jtj_xx += derivative_x * derivative_x;
      jtj_xy += derivative_x * derivative_y;
      jtj_yy += derivative_y * derivative_y;
      jtr_x += derivative_x * residual;
      jtr_y += derivative_y * residual;
    }

    // Solve the 2x2 system with the closed-form inverse
    const double determinant = jtj_xx * jtj_yy - jtj_xy * jtj_xy;
    if (std::abs(determinant) < 1e-12) {
      break;  // points on a straight line, no curvature to fit
    }
    const double step_x = -(jtj_yy * jtr_x - jtj_xy * jtr_y) / determinant;
    const double step_y = -(-jtj_xy * jtr_x + jtj_xx * jtr_y) / determinant;
    center_x += step_x;
    center_y += step_y;

    if (std::hypot(step_x, step_y) < convergence_threshold) {
      break;
    }
  }

  double sum_of_squared_residuals = 0.0;
  for (const auto & point : cluster) {
    const double residual = std::hypot(point.x - center_x, point.y - center_y) - radius;
    sum_of_squared_residuals += residual * residual;
  }
  const double rms_residual =
    std::sqrt(sum_of_squared_residuals / static_cast<double>(cluster.size()));

  // Reject if the points don't lie on a circle of the riser's radius
  if (rms_residual > config_.maximum_rms_residual) {
    return std::nullopt;
  }

  // Reject if the center ended up in front of the measured surface (wrong solution)
  if (std::hypot(center_x, center_y) < centroid_distance_from_lidar) {
    return std::nullopt;
  }

  return RiserDetection{center_x, center_y, rms_residual, cluster.size()};
}

}  // namespace hmh_perception
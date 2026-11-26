#pragma once

#include <cstddef>
#include <optional>
#include <vector>

namespace hmh_perception
{

// Outer diameter of the riser at the lidar's scan height [m] (1549.4 mm)
constexpr double cRiserDiameter = 1.5494;

// A point in the lidar frame [m]. The lidar is at the origin, x forward, y left.
struct Point2D
{
  double x;
  double y;
};

// Detector settings. All lengths in meters, in the lidar frame.
struct RiserDetectorConfig
{
  double riser_radius = cRiserDiameter / 2.0;  // known radius, so only the center is estimated
  double roi_center_x = 0.0;                   // center of the area where the riser can be
  double roi_center_y = 0.0;
  double roi_radius = 5.0;                     // points further away than this are ignored
  double cluster_gap = 0.10;                   // larger jump between neighbours = new object
  int minimum_cluster_points = 5;              // smaller clusters are treated as noise
  double maximum_rms_residual = 0.02;          // max allowed deviation from the fitted circle
  double minimum_width_fraction = 0.5;         // seen riser is ~1 diameter wide; short segments are not risers
  double maximum_jump_between_scans = 0.5;     // max movement between scans to count as the same riser
};

struct RiserDetection
{
  double center_x;          // riser center in the lidar frame [m]
  double center_y;
  double rms_residual;      // how well the points fit the circle [m]
  std::size_t point_count;  // number of points that hit the riser
};

// Finds a cylindrical riser in a 2D lidar scan. Plain C++ with no ROS
// dependencies, so it can be tested and reused on its own.
class RiserDetector
{
public:
  explicit RiserDetector(const RiserDetectorConfig & config);

  // Full pipeline: ROI -> clustering -> circle fit -> pick the best candidate.
  // Points must be in scan order (sorted by angle). Returns nullopt if no riser is found.
  // If previous_detection is given, the candidate closest to it is preferred.
  std::optional<RiserDetection> detect(
    const std::vector<Point2D> & scan_points,
    const std::optional<RiserDetection> & previous_detection = std::nullopt) const;

  // The individual steps, public so they can be tested separately
  std::vector<Point2D> filterRegionOfInterest(const std::vector<Point2D> & points) const;
  std::vector<std::vector<Point2D>> clusterPoints(const std::vector<Point2D> & points) const;
  std::optional<RiserDetection> fitCircleWithKnownRadius(
    const std::vector<Point2D> & cluster) const;

private:
  RiserDetectorConfig config_;
};

}  // namespace hmh_perception
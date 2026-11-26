// ROS 2 node: /scan -> RiserDetector -> /riser/position and /riser/marker (RViz)

#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <vector>

#include <geometry_msgs/msg/point_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/header.hpp>
#include <visualization_msgs/msg/marker.hpp>

#include "hmh_perception/riser_detector.hpp"

using hmh_perception::Point2D;
using hmh_perception::RiserDetection;
using hmh_perception::RiserDetector;
using hmh_perception::RiserDetectorConfig;

class RiserDetectorNode : public rclcpp::Node
{
public:
  RiserDetectorNode()
  : Node("riser_detector"),
    config_(loadConfigFromParameters()),
    riser_detector_(config_)
  {
    // Best-effort QoS to match sensor publishers; "reliable" would receive nothing
    scan_subscription_ = create_subscription<sensor_msgs::msg::LaserScan>(
      "/scan", rclcpp::SensorDataQoS(),
      std::bind(&RiserDetectorNode::onScanReceived, this, std::placeholders::_1));

    position_publisher_ =
      create_publisher<geometry_msgs::msg::PointStamped>("/riser/position", 10);
    marker_publisher_ =
      create_publisher<visualization_msgs::msg::Marker>("/riser/marker", 10);

    RCLCPP_INFO(
      get_logger(), "riser_detector started (riser diameter %.3f m), waiting for /scan ...",
      2.0 * config_.riser_radius);
  }

private:
  // Settings can be overridden at runtime, e.g. --ros-args -p roi_radius:=8.0
  RiserDetectorConfig loadConfigFromParameters()
  {
    RiserDetectorConfig config;
    config.riser_radius =
      declare_parameter<double>("riser_diameter", hmh_perception::cRiserDiameter) / 2.0;
    config.roi_center_x = declare_parameter<double>("roi_center_x", 0.0);
    config.roi_center_y = declare_parameter<double>("roi_center_y", 0.0);
    config.roi_radius = declare_parameter<double>("roi_radius", 5.0);
    config.cluster_gap = declare_parameter<double>("cluster_gap", 0.10);
    config.minimum_cluster_points =
      static_cast<int>(declare_parameter<int64_t>("minimum_cluster_points", 5));
    config.maximum_rms_residual = declare_parameter<double>("maximum_rms_residual", 0.02);
    config.minimum_width_fraction = declare_parameter<double>("minimum_width_fraction", 0.5);
    config.maximum_jump_between_scans =
      declare_parameter<double>("maximum_jump_between_scans", 0.5);
    return config;
  }

  // Called by ROS for every new scan
  void onScanReceived(const sensor_msgs::msg::LaserScan::SharedPtr scan)
  {
    const std::vector<Point2D> valid_points = convertScanToPoints(*scan);
    const std::optional<RiserDetection> detection =
      riser_detector_.detect(valid_points, previous_detection_);

    if (!detection) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "No riser found in scan (%zu valid points)", valid_points.size());
      return;
    }

    previous_detection_ = detection;

    // Reuse the scan header so the result has the same timestamp and frame
    publishPosition(scan->header, *detection);
    publishMarker(scan->header, *detection);

    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 1000,
      "Riser found: x = %.3f m, y = %.3f m (RMS residual %.1f mm, %zu points)",
      detection->center_x, detection->center_y,
      detection->rms_residual * 1000.0, detection->point_count);
  }

  void publishPosition(const std_msgs::msg::Header & scan_header, const RiserDetection & detection)
  {
    geometry_msgs::msg::PointStamped position_message;
    position_message.header = scan_header;
    position_message.point.x = detection.center_x;
    position_message.point.y = detection.center_y;
    position_message.point.z = 0.0;  // 2D lidar, no height information
    position_publisher_->publish(position_message);
  }

  // Green cylinder at the detected riser position, for checking in RViz
  void publishMarker(const std_msgs::msg::Header & scan_header, const RiserDetection & detection)
  {
    visualization_msgs::msg::Marker marker;
    marker.header = scan_header;
    marker.ns = "riser";
    marker.id = 0;
    marker.type = visualization_msgs::msg::Marker::CYLINDER;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose.position.x = detection.center_x;
    marker.pose.position.y = detection.center_y;
    marker.pose.position.z = 0.0;
    marker.pose.orientation.w = 1.0;
    marker.scale.x = 2.0 * config_.riser_radius;  // diameter
    marker.scale.y = 2.0 * config_.riser_radius;
    marker.scale.z = 1.0;                         // height
    marker.color.r = 0.1f;
    marker.color.g = 0.8f;
    marker.color.b = 0.2f;
    marker.color.a = 0.6f;
    marker.lifetime = rclcpp::Duration::from_seconds(0.5);  // disappears if detection is lost
    marker_publisher_->publish(marker);
  }

  // Polar (range, angle) -> Cartesian (x, y), skipping invalid beams. Keeps scan order.
  static std::vector<Point2D> convertScanToPoints(const sensor_msgs::msg::LaserScan & scan)
  {
    std::vector<Point2D> points;
    points.reserve(scan.ranges.size());

    for (std::size_t beam_index = 0; beam_index < scan.ranges.size(); ++beam_index) {
      const double measured_range = scan.ranges[beam_index];

      // inf = no hit, NaN = failed measurement
      const bool range_is_valid =
        std::isfinite(measured_range) &&
        measured_range >= scan.range_min &&
        measured_range <= scan.range_max;
      if (!range_is_valid) {
        continue;
      }

      const double beam_angle = scan.angle_min + beam_index * scan.angle_increment;
      points.push_back({measured_range * std::cos(beam_angle),
                        measured_range * std::sin(beam_angle)});
    }
    return points;
  }

  // config_ must be declared before riser_detector_, which is built from it
  RiserDetectorConfig config_;
  RiserDetector riser_detector_;
  std::optional<RiserDetection> previous_detection_;  // used for tracking between scans

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_subscription_;
  rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr position_publisher_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_publisher_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RiserDetectorNode>());  // runs until Ctrl+C
  rclcpp::shutdown();
  return 0;
}
#pragma once

#include <atomic>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_broadcaster.h>
#include <visualization_msgs/msg/marker_array.hpp>

#include "metrox_ros2/calibration.hpp"
#include "metrox_ros2/driver_interface.hpp"
#include "metrox_ros2/laser_triangulation_pipeline.hpp"
#include "metrox_ros2/marker_tracker.hpp"
#include "metrox_ros2/stereo_depth_pipeline.hpp"

namespace metrox_ros2 {

/// ROS 2 driver wrapper node for the Revopoint MetroX 3D scanner.
///
/// Supports:
///   - `scan_mode := full_field` -> publishes time-synchronized `/metrox/rgb/*` and `/metrox/depth/*`
///   - `scan_mode := laser`      -> publishes 3D triangulated `/metrox/laser/points` (+ optional markers)
class MetroxNode : public rclcpp::Node {
public:
  explicit MetroxNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~MetroxNode() override;

  /// Optional external frame injection hook when using `driver_backend:=stub` with `synthetic_mode:=false`.
  void pushExternalFrame(MetroXFrame && frame);

private:
  void declareAllParameters();
  bool loadCalibrationAndInitPipelines();
  void publishStaticCalibratedTf();

  void onDriverFrame(MetroXFrame && frame);
  void processingWorker();

  void publishFullField(const MetroXFrame & frame, const rclcpp::Time & stamp);
  void publishLaser(const MetroXFrame & frame, const rclcpp::Time & stamp);

  static sensor_msgs::msg::CameraInfo makeCameraInfo(
    const rclcpp::Time & stamp,
    const std::string & frame_id,
    int width,
    int height,
    double fx,
    double fy,
    double cx,
    double cy);

  static sensor_msgs::msg::PointCloud2 makeLaserPointCloud2(
    const std::vector<LaserPoint3D> & pts,
    const rclcpp::Time & stamp,
    const std::string & frame_id);

  static sensor_msgs::msg::PointCloud2 makeMarkersPointCloud2(
    const std::vector<Point3D> & markers,
    const rclcpp::Time & stamp,
    const std::string & frame_id);

  rcl_interfaces::msg::SetParametersResult onParameterChange(
    const std::vector<rclcpp::Parameter> & params);

  // Configuration
  ScanMode scan_mode_{ScanMode::FULL_FIELD};
  std::string driver_backend_{"v4l2_libusb"};
  bool synthetic_mode_{false};
  bool synthetic_crossed_laser_{true};
  std::string calibration_file_;

  int width_{800};
  int height_{600};
  int rgb_output_width_{800};
  int rgb_output_height_{600};
  int exposure_us_{1350};
  int gain_{8};
  int laser_power_{255};
  double target_fps_{15.0};
  std::string depth_device_;
  std::string rgb_device_;

  std::string depth_encoding_{"32FC1"};
  bool use_rgb_camera_{true};
  bool register_depth_to_rgb_{true};
  bool detect_markers_{true};
  bool publish_marker_odom_{false};
  bool broadcast_marker_tf_{false};
  bool colorize_laser_cloud_{false};
  int min_points_per_frame_{10};
  bool publish_calibrated_rgb_tf_{true};

  std::string base_frame_id_{"metrox_link"};
  std::string rgb_frame_id_{"metrox_rgb_optical_frame"};
  std::string depth_frame_id_{"metrox_depth_optical_frame"};
  std::string laser_frame_id_{"metrox_laser_optical_frame"};
  std::string marker_odom_frame_id_{"marker_odom"};

  // Core components
  MetroXCalibration calib_;
  std::unique_ptr<IMetroXDriver> driver_;
  StereoDepthPipeline depth_pipeline_;
  LaserTriangulationPipeline laser_pipeline_;
  MarkerTracker marker_tracker_;
  LaserCoreConfig laser_cfg_;

  // Single-slot latest-frame handoff (keeps capture thread decoupled from processing)
  std::mutex queue_mutex_;
  std::condition_variable queue_cv_;
  MetroXFrame latest_frame_;
  bool has_latest_frame_{false};
  std::atomic<bool> stop_worker_{false};
  std::thread worker_thread_;

  // ROS 2 publishers & broadcasters
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr rgb_pub_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr rgb_info_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr depth_pub_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr depth_info_pub_;

  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr laser_cloud_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr marker_cloud_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_array_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr marker_odom_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr laser_debug_pub_;

  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_broadcaster_;
  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;

  uint64_t published_frames_{0};
};

}  // namespace metrox_ros2

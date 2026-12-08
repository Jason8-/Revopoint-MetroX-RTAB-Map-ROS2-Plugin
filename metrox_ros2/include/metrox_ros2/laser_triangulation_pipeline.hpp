#pragma once

#include <opencv2/core.hpp>

#include "metrox_ros2/calibration.hpp"
#include "metrox_ros2/driver_interface.hpp"
#include "metrox_ros2/laser_core.hpp"

namespace metrox_ros2 {

enum class TriangulationMethod {
  Q_MATRIX = 0,           ///< Reproject matched (u, v, disp) via calibration Q matrix
  TRIANGULATE_POINTS = 1  ///< Triangulate matched stereo rays via cv::triangulatePoints(P1, P2)
};

struct LaserOutput {
  std::vector<LaserPoint3D> points;
  std::vector<Point3D> markers_3d;
  std::vector<Marker2D> markers_left_2d;
  std::vector<Marker2D> markers_right_2d;
  cv::Mat debug_bgr;
  int curves_left{0};
  int curves_right{0};
};

/// Mode 2 pipeline: Real-time 7-parallel / 14-cross blue laser stereo triangulation + marker extraction.
class LaserTriangulationPipeline {
public:
  struct Config {
    int width{800};
    int height{600};
    LaserCoreConfig laser_cfg;
    TriangulationMethod triangulation_method{TriangulationMethod::Q_MATRIX};
    bool detect_markers{true};
    bool colorize_from_rgb{false};
    bool build_debug_image{false};
  };

  LaserTriangulationPipeline() = default;

  bool initialize(const MetroXCalibration & calib, const Config & cfg, std::string & err);

  /// Update extraction/threshold config dynamically (e.g., via ROS 2 parameter callback).
  void updateLaserConfig(const LaserCoreConfig & laser_cfg) { cfg_.laser_cfg = laser_cfg; }
  void setBuildDebugImage(bool enabled) { cfg_.build_debug_image = enabled; }

  LaserOutput process(const MetroXFrame & frame);

  /// Detect high-contrast circular reflective markers and build dilated exclusion mask.
  static void detectMarkersAndMask(
    const cv::Mat & img_u8,
    std::vector<Marker2D> & markers_out,
    cv::Mat & exclude_mask_out);

private:
  std::vector<LaserPoint3D> triangulateWithCvPoints(
    const std::vector<LaserCurve> & curves_l,
    const std::vector<LaserCurve> & curves_r,
    int w,
    int h) const;

  void colorizePointsFromRgb(
    const cv::Mat & rgb_bgr,
    std::vector<LaserPoint3D> & pts) const;

  MetroXCalibration calib_;
  StereoCalibration active_calib_;
  Config cfg_;
  bool initialized_{false};

  cv::Mat map1_l_, map2_l_, map1_r_, map2_r_;
  cv::Mat p1_scaled_, p2_scaled_;
  Mat3x3 r1_{1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
};

}  // namespace metrox_ros2

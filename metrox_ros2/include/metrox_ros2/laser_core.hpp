#pragma once

#include <cstdint>
#include <vector>

#include "metrox_ros2/calibration.hpp"

namespace metrox_ros2 {

enum class LaserCenterlineMethod {
  ZERO_FLANK_CENTROID = 0,  ///< 4-tap outer median background + zero-flank-bounded centroid
  STEGER = 1,               ///< 1D Gaussian derivative G', G'' zero-crossing ridge detector
  GAUSSIAN_PEAK = 2         ///< 3-point log-Gaussian sub-pixel estimator
};

enum class LaserMatchingMode {
  CURVE_1TO1 = 0,   ///< Slope-aware continuous curve linking + strict 1-to-1 curve matching
  EPIPOLAR_DP = 1   ///< Per-scanline monotone dynamic programming epipolar matching
};

struct LaserPeak {
  int scanline{0};     ///< Column index x (vertical stereo) or row index y (horizontal stereo)
  float pos_sub{0.0f}; ///< Sub-pixel coordinate along the epipolar scanline
  float response{0.0f};
};

struct LaserCurve {
  std::vector<int> scanlines;
  std::vector<float> positions;  ///< Parallel to scanlines (1-to-1 ordered)
};

struct MatchedLaserSample {
  double u_l{0.0};
  double v_l{0.0};
  double u_r{0.0};
  double v_r{0.0};
  double disp{0.0};
  double x_m{0.0};
  double y_m{0.0};
  double z_m{0.0};
};

struct LaserPoint3D {
  float x{0.0f};
  float y{0.0f};
  float z{0.0f};
  float intensity{0.0f};
  uint8_t r{50};
  uint8_t g{180};
  uint8_t b{255};
  bool has_rgb{false};
};

struct Marker2D {
  float x{0.0f};
  float y{0.0f};
  float area{0.0f};
};

struct Point3D {
  double x{0.0};
  double y{0.0};
  double z{0.0};
};

struct LaserCoreConfig {
  LaserCenterlineMethod centerline_method{LaserCenterlineMethod::ZERO_FLANK_CENTROID};
  LaserMatchingMode matching_mode{LaserMatchingMode::CURVE_1TO1};

  double threshold{22.0};              ///< Minimum background-subtracted ridge response
  int min_raw{30};                     ///< Minimum raw intensity (0..255)
  double two_sided_floor_diff{5.0};    ///< Minimum jump above two-sided outer background
  double steger_sigma{1.2};            ///< Gaussian sigma (pixels) for STEGER mode
  double steger_hessian_thresh{2.0};   ///< Minimum -G'' curvature for STEGER mode

  double min_depth_m{0.12};
  double max_depth_m{0.55};
  double max_curve_jump_m{0.0035};     ///< Reject intra-curve 3D step spikes > 3.5 mm
  int min_curve_span{4};               ///< Minimum scanlines to form a continuous curve
  int min_match_cols{8};               ///< Minimum matched scanlines per stereo curve pair
  double min_curve_overlap{0.45};      ///< Minimum overlap fraction between L/R curves
};

/// Extract sub-pixel laser peaks along epipolar scanlines (columns if vertical_epipolar=true).
/// exclude_mask (optional, same WxH stride or tightly packed) masks out circular markers (>0).
std::vector<LaserPeak> extractLaserPeaks(
  const uint8_t * img,
  int width,
  int height,
  int stride,
  const uint8_t * exclude_mask,
  int mask_stride,
  const LaserCoreConfig & cfg,
  bool vertical_epipolar = true);

/// Link extracted peaks into smooth, slope-tracked curves (handles both 7 parallel and 14 crossed lines).
std::vector<LaserCurve> linkPeaksIntoCurves(
  const std::vector<LaserPeak> & peaks,
  int image_width,
  const LaserCoreConfig & cfg);

/// Match left/right continuous curves strictly 1-to-1 (Hungarian + 2-opt epipolar ordering)
/// and return surviving matched stereo correspondences in [min_depth_m, max_depth_m].
std::vector<MatchedLaserSample> matchLaserCurveCorrespondences(
  const std::vector<LaserCurve> & curves_l,
  const std::vector<LaserCurve> & curves_r,
  const StereoCalibration & calib,
  int width,
  int height,
  const LaserCoreConfig & cfg);

/// Match left/right continuous curves strictly 1-to-1 and triangulate via calib.triangulateQ.
std::vector<LaserPoint3D> matchLaserCurves1to1(
  const std::vector<LaserCurve> & curves_l,
  const std::vector<LaserCurve> & curves_r,
  const StereoCalibration & calib,
  int width,
  int height,
  const LaserCoreConfig & cfg);

/// Match left/right peaks per scanline via monotone epipolar dynamic programming.
std::vector<LaserPoint3D> matchLaserPeaksEpipolarDP(
  const std::vector<LaserPeak> & peaks_l,
  const std::vector<LaserPeak> & peaks_r,
  const StereoCalibration & calib,
  int width,
  int height,
  const LaserCoreConfig & cfg);

/// Match 2D retro-reflective circular markers across stereo views along epipolar lines
/// using seeded disparity-plane RANSAC (with densest-cluster fallback) and triangulate to meters.
std::vector<Point3D> matchStereoMarkers(
  const std::vector<Marker2D> & markers_l,
  const std::vector<Marker2D> & markers_r,
  const StereoCalibration & calib,
  int width,
  int height,
  double z_min_m = 0.12,
  double z_max_m = 0.55);

/// Reject flying depth-edge discontinuities and apply 3x3 masked bilateral smoothing on raw uint16 depth.
std::vector<uint16_t> cleanFullFieldDepthU16(
  const uint16_t * depth_in,
  int width,
  int height,
  double depth_scale_m = 1e-5,
  double z_min_m = 0.12,
  double z_max_m = 0.55,
  double edge_thresh_m = 0.0035);

/// Reproject depth map (meters, float) from depth optical frame to undistorted RGB optical frame
/// using a fast z-buffer test. Output buffer is resized to (rgb_w * rgb_h) with 0.0f for invalid pixels.
void registerDepthToRgb(
  const float * depth_m_in,
  int depth_w,
  int depth_h,
  double fx_d,
  double fy_d,
  double cx_d,
  double cy_d,
  const Mat3x3 & r_depth_to_rgb,
  const Vec3 & t_depth_to_rgb_m,
  int rgb_w,
  int rgb_h,
  double fx_r,
  double fy_r,
  double cx_r,
  double cy_r,
  int splat_radius,
  std::vector<float> & depth_m_out);

}  // namespace metrox_ros2

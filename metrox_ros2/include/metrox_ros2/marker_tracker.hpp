#pragma once

#include <vector>

#include "metrox_ros2/calibration.hpp"
#include "metrox_ros2/laser_core.hpp"

namespace metrox_ros2 {

struct MarkerAlignmentResult {
  bool ok{false};
  Mat3x3 r{1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
  Vec3 t{0.0, 0.0, 0.0};
  int inliers{0};
  double rmse_m{0.0};
};

/// Compute rigid SE(3) transform (R, t) mapping src_pts -> dst_pts (minimizing sum ||R*p + t - q||^2).
/// Handles rank-2 coplanar marker configurations safely via Jacobi SVD + cross product completion.
bool kabschRigidTransform(
  const std::vector<Point3D> & src_pts,
  const std::vector<Point3D> & dst_pts,
  Mat3x3 & r_out,
  Vec3 & t_out);

/// Align 3D marker sets src -> ref via triangle-congruence RANSAC + Kabsch refinement.
MarkerAlignmentResult alignMarkersRansac(
  const std::vector<Point3D> & src,
  const std::vector<Point3D> & ref,
  const Mat3x3 & init_r,
  const Vec3 & init_t,
  bool has_init,
  double inlier_thresh_m = 0.0025,
  double max_step_deg = 40.0);

/// Compute rotation angle (degrees) between two rotation matrices.
double rotationStepDegrees(const Mat3x3 & r_a, const Mat3x3 & r_b);

/// Maintains a rolling global 3D retro-reflective marker map for featureless-surface laser odometry.
class MarkerTracker {
public:
  struct Config {
    double inlier_thresh_m{0.0025};
    double merge_radius_m{0.003};
    double max_step_deg{40.0};
    size_t max_global_markers{512};
  };

  explicit MarkerTracker(const Config & cfg);
  MarkerTracker() : MarkerTracker(Config{}) {}

  void reset();

  /// Update sensor pose T_world_sensor using current frame's 3D markers in sensor frame.
  /// Returns true when pose initialized/updated cleanly; false if tracking degraded/lost.
  bool update(
    const std::vector<Point3D> & frame_markers_sensor,
    Mat3x3 & r_world_sensor_out,
    Vec3 & t_world_sensor_out,
    int & inliers_out,
    double & rmse_m_out);

  bool isInitialized() const { return initialized_; }
  const std::vector<Point3D> & globalMarkers() const { return global_markers_; }

private:
  Config cfg_;
  bool initialized_{false};
  Mat3x3 r_world_sensor_{1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
  Vec3 t_world_sensor_{0.0, 0.0, 0.0};
  std::vector<Point3D> global_markers_;
};

}  // namespace metrox_ros2

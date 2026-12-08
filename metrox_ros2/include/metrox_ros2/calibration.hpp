#pragma once

#include <array>
#include <string>
#include <utility>
#include <vector>

namespace metrox_ros2 {

using Mat3x3 = std::array<double, 9>;
using Mat3x4 = std::array<double, 12>;
using Mat4x4 = std::array<double, 16>;
using Vec3 = std::array<double, 3>;

struct StereoCalibration {
  std::string device_id;
  std::string last_time;
  int width{1600};
  int height{1200};

  /// Scale factor converting calibration translation/Q coordinates to meters (0.001 for mm, 1.0 for m).
  double unit_scale_to_m{0.001};

  /// Scale factor converting onboard uint16 depth values to meters (1e-5 m/unit = 0.01 mm/unit).
  double depth_unit_scale_m{1e-5};

  /// True when incoming V4L2/driver IR frames are already rectified on-board by the ISP.
  bool frames_pre_rectified{true};

  Mat3x3 camera_matrix_l{};
  std::vector<double> dist_coeff_l;
  Mat3x3 camera_matrix_r{};
  std::vector<double> dist_coeff_r;

  Mat3x3 stereo_rotation{};
  Vec3 stereo_translation{};  ///< Stored in calibration native units (convert via unit_scale_to_m).

  Mat3x3 r1{};
  Mat3x3 r2{};
  bool has_r1_r2{false};

  Mat3x4 p_l{};
  Mat3x4 p_r{};
  bool has_p1_p2{false};

  Mat4x4 q_matrix{};
  bool has_q{false};

  /// Return true when stereo cameras are stacked vertically (|Ty| > |Tx|), as on MetroX.
  bool isVerticalBaseline() const;

  /// Return rectified left-camera intrinsics (fx, fy, cx, cy) scaled to (out_w, out_h).
  void rectifiedIntrinsics(
    int out_w,
    int out_h,
    double & fx,
    double & fy,
    double & cx,
    double & cy) const;

  /// Compute valid disparity bounds (d_lo, d_hi) at image size (w, h) for [z_min_m, z_max_m].
  std::pair<double, double> disparityBounds(
    int w,
    int h,
    double z_min_m,
    double z_max_m) const;

  /// Triangulate a rectified (u, v, disp) sample at resolution (w, h) into metric meters (x, y, z).
  bool triangulateQ(
    double u,
    double v,
    double disp,
    int w,
    int h,
    double & x_m,
    double & y_m,
    double & z_m) const;
};

struct RgbCalibration {
  bool valid{false};
  int width{1600};
  int height{1200};
  double unit_scale_to_m{0.001};

  Mat3x3 camera_matrix{};
  std::vector<double> dist_coeffs;

  /// Transform mapping Left-IR (unrectified) points into RGB optical coordinates:
  /// P_rgb = R_left_to_rgb * P_left + t_left_to_rgb * unit_scale_to_m.
  Mat3x3 r_left_to_rgb{};
  Vec3 t_left_to_rgb{};

  /// Return scaled RGB intrinsics (fx, fy, cx, cy) for an output image of size (out_w, out_h).
  void scaledIntrinsics(
    int out_w,
    int out_h,
    double & fx,
    double & fy,
    double & cx,
    double & cy) const;
};

struct MetroXCalibration {
  StereoCalibration stereo;
  RgbCalibration rgb;
};

/// Parse a calibration file (metrox_calibration.yaml or factory camparam.yaml).
/// Also checks the parent directory for LC_RT.bin, Prgb.bin, and Distort.bin if RGB calib is absent.
bool loadCalibrationFromYamlFile(
  const std::string & path,
  MetroXCalibration & out,
  std::string & err);

/// Parse calibration YAML text directly from memory.
bool loadCalibrationFromYamlString(
  const std::string & text,
  MetroXCalibration & out,
  std::string & err);

/// Load binary RGB calibration files (LC_RT.bin, Prgb.bin, Distort.bin) from calib_dir.
bool loadRgbCalibrationFromBinDir(
  const std::string & calib_dir,
  RgbCalibration & out,
  int width = 1600,
  int height = 1200);

/// Compute Depth(rectified Left-IR) -> RGB transform:
/// P_rgb = R_d2r * P_rect_left + t_d2r_m, given R1 (unrectified->rectified left) and
/// Left-IR -> RGB extrinsic.
void computeDepthToRgbExtrinsic(
  const Mat3x3 & r1,
  const RgbCalibration & rgb,
  Mat3x3 & r_d2r_out,
  Vec3 & t_d2r_m_out);

/// Invert rigid transform (R, t) -> (R^T, -R^T * t).
void invertRigidTransform(
  const Mat3x3 & r,
  const Vec3 & t,
  Mat3x3 & r_inv,
  Vec3 & t_inv);

/// Convert a 3x3 rotation matrix to a unit quaternion (qx, qy, qz, qw) using Shepperd's method.
void rotationMatrixToQuaternion(
  const Mat3x3 & r,
  double & qx,
  double & qy,
  double & qz,
  double & qw);

/// Multiply two 3x3 row-major matrices: C = A * B.
Mat3x3 mat3Mul(const Mat3x3 & a, const Mat3x3 & b);

/// Multiply 3x3 matrix transpose by vector: y = A^T * x.
Vec3 mat3MulVec(const Mat3x3 & a, const Vec3 & x);

/// Multiply 3x3 matrix transpose by 3x3 matrix: C = A * B^T.
Mat3x3 mat3MulTransposeB(const Mat3x3 & a, const Mat3x3 & b);

}  // namespace metrox_ros2

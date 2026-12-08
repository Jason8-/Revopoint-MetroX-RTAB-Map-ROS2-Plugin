#pragma once

#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>

#include "metrox_ros2/calibration.hpp"
#include "metrox_ros2/driver_interface.hpp"

namespace metrox_ros2 {

enum class DepthSource {
  AUTO = 0,        ///< Prefer onboard uint16 depth when present; otherwise run StereoSGBM
  ONBOARD = 1,     ///< Always use onboard uint16 depth (0.01 mm units)
  STEREO_SGBM = 2  ///< Always compute depth from IR stereo pair via cv::StereoSGBM
};

struct FullFieldOutput {
  cv::Mat rgb_image;  ///< CV_8UC3 in RGB channel order ("rgb8")
  cv::Mat depth_m;    ///< CV_32FC1 in meters (0.0f = invalid)

  int rgb_width{0};
  int rgb_height{0};
  double rgb_fx{0.0};
  double rgb_fy{0.0};
  double rgb_cx{0.0};
  double rgb_cy{0.0};

  int depth_width{0};
  int depth_height{0};
  double depth_fx{0.0};
  double depth_fy{0.0};
  double depth_cx{0.0};
  double depth_cy{0.0};

  bool used_rgb_camera{false};
  bool depth_registered_to_rgb{false};
};

/// Mode 1 pipeline: Full-Field structured light (onboard depth or StereoSGBM + RGB alignment).
class StereoDepthPipeline {
public:
  struct Config {
    int width{800};
    int height{600};
    int rgb_output_width{800};
    int rgb_output_height{600};
    DepthSource depth_source{DepthSource::AUTO};
    bool use_rgb_camera{true};
    bool register_depth_to_rgb{true};
    bool clean_depth_edges{true};
    double min_depth_m{0.12};
    double max_depth_m{0.65};
    double edge_thresh_m{0.0035};
    int sgbm_num_disparities{128};
    int sgbm_block_size{5};
    int depth_splat_radius{1};
  };

  StereoDepthPipeline() = default;

  bool initialize(const MetroXCalibration & calib, const Config & cfg, std::string & err);

  FullFieldOutput process(const MetroXFrame & frame);

  const Mat3x3 & depthToRgbRotation() const { return r_depth_to_rgb_; }
  const Vec3 & depthToRgbTranslationM() const { return t_depth_to_rgb_m_; }
  bool hasRgbExtrinsic() const { return has_rgb_maps_; }

private:
  void computeSgbmDepthMeters(
    const cv::Mat & ir_left,
    const cv::Mat & ir_right,
    cv::Mat & depth_m_out,
    cv::Mat & rect_left_out);

  MetroXCalibration calib_;
  Config cfg_;
  bool initialized_{false};

  // Stereo rectification / matching state
  StereoCalibration active_stereo_calib_;
  cv::Mat map1_l_, map2_l_, map1_r_, map2_r_;
  cv::Ptr<cv::StereoSGBM> sgbm_;
  bool vertical_stereo_{true};

  // RGB undistortion & Depth -> RGB extrinsic
  bool has_rgb_maps_{false};
  cv::Mat rgb_map1_, rgb_map2_;
  double rgb_fx_{0.0}, rgb_fy_{0.0}, rgb_cx_{0.0}, rgb_cy_{0.0};
  double depth_fx_{0.0}, depth_fy_{0.0}, depth_cx_{0.0}, depth_cy_{0.0};
  Mat3x3 r_depth_to_rgb_{1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
  Vec3 t_depth_to_rgb_m_{0.0, 0.0, 0.0};
};

}  // namespace metrox_ros2

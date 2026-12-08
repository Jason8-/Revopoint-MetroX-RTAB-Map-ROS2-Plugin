#pragma once

#include <cstdint>
#include <functional>
#include <string>

#include <opencv2/core.hpp>

#include "metrox_ros2/calibration.hpp"

namespace metrox_ros2 {

enum class ScanMode {
  FULL_FIELD = 0,
  LASER = 1
};

struct DriverConfig {
  ScanMode mode{ScanMode::FULL_FIELD};
  int width{800};
  int height{600};
  int exposure_us{1350};
  int gain{8};
  int laser_power{255};
  double target_fps{15.0};
  bool enable_rgb{true};
  bool synthetic_mode{false};
  bool synthetic_crossed_laser{true};

  /// Optional explicit V4L2 video paths (auto-discovered via sysfs 2207:110c when empty).
  std::string depth_device;
  std::string rgb_device;

  /// Calibration used by synthetic generator (and optional USB calib fallback).
  MetroXCalibration calibration;
};

struct MetroXFrame {
  uint64_t sequence{0};
  int64_t timestamp_ns{0};  ///< Wall/ROS nanoseconds; 0 lets the node stamp upon receipt.
  cv::Mat ir_left;          ///< CV_8UC1 (height x width)
  cv::Mat ir_right;         ///< CV_8UC1 (height x width)
  cv::Mat depth_u16;        ///< CV_16UC1 (height x width, 0.01 mm units), empty if unavailable
  cv::Mat rgb_bgr;          ///< CV_8UC3 (optional RGB camera frame), empty if unavailable
  bool is_full_field{true};
};

/// Abstract driver interface allowing seamless switching between the built-in Linux
/// V4L2+libusb driver, the synthetic/stub template, or your custom driver wrapper.
class IMetroXDriver {
public:
  using FrameCallback = std::function<void(MetroXFrame &&)>;

  virtual ~IMetroXDriver() = default;

  virtual bool initialize(const DriverConfig & cfg, std::string & err) = 0;
  virtual bool start(FrameCallback cb, std::string & err) = 0;
  virtual void stop() = 0;
  virtual bool isRunning() const = 0;

  virtual bool setExposureGain(int exposure_us, int gain) = 0;
  virtual bool setLaserEnabled(bool enabled, int laser_power = 255) = 0;
  virtual std::string backendName() const = 0;
};

}  // namespace metrox_ros2

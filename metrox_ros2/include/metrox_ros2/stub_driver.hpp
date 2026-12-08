#pragma once

#include <atomic>
#include <mutex>
#include <thread>

#include "metrox_ros2/driver_interface.hpp"

namespace metrox_ros2 {

/// Clean stub driver template for integrating an external/custom Revopoint MetroX Linux driver.
///
/// Integration options:
///   Option A (Direct C++ subclassing / editing this class):
///     Replace the marked `TODO(user)` blocks in `stub_driver.cpp` with calls into your
///     driver SDK/library handle and invoke `emitFrame(std::move(frame))` from your capture loop.
///   Option B (Callback injection from external code):
///     Instantiate `StubMetroXDriver` with `synthetic_mode = false` and invoke
///     `pushExternalFrame(std::move(frame))` from your existing driver's frame callback.
class StubMetroXDriver final : public IMetroXDriver {
public:
  StubMetroXDriver() = default;
  ~StubMetroXDriver() override;

  bool initialize(const DriverConfig & cfg, std::string & err) override;
  bool start(FrameCallback cb, std::string & err) override;
  void stop() override;
  bool isRunning() const override { return running_.load(); }

  bool setExposureGain(int exposure_us, int gain) override;
  bool setLaserEnabled(bool enabled, int laser_power = 255) override;
  std::string backendName() const override {
    return cfg_.synthetic_mode ? "stub_synthetic" : "stub";
  }

  /// Thread-safe hook for forwarding frames from an external driver callback into ROS 2.
  void pushExternalFrame(MetroXFrame && frame);

  /// Generate a single synthetic Full-Field or Laser frame (useful in offline unit tests).
  static MetroXFrame generateSyntheticFrame(
    const DriverConfig & cfg,
    uint64_t sequence,
    int64_t timestamp_ns = 0);

private:
  void syntheticWorker();

  DriverConfig cfg_;
  FrameCallback callback_;
  std::mutex cb_mutex_;
  std::atomic<bool> initialized_{false};
  std::atomic<bool> running_{false};
  std::thread worker_;
  uint64_t seq_{0};
};

}  // namespace metrox_ros2

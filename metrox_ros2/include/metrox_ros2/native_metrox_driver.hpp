#pragma once

#include <atomic>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "metrox_ros2/driver_interface.hpp"

struct libusb_context;
struct libusb_device_handle;

namespace metrox_ros2 {

struct V4L2DeviceList {
  std::vector<std::string> depth;
  std::vector<std::string> rgb;
  std::vector<std::string> other;
};

/// Native Linux C++ driver for the Revopoint MetroX (VID 0x2207, PID 0x110C).
///
/// Uses V4L2 MMAP capture on DepthCam (stacked Y16: depth_u16 + ir_left + ir_right) and
/// RGBCam (MJPG 1600x1200), plus libusb-1.0 (when available at build time) for HID
/// Interface 4 pre-ISP control and UVC Extension Unit initialization.
class NativeMetroXDriver final : public IMetroXDriver {
public:
  NativeMetroXDriver() = default;
  ~NativeMetroXDriver() override;

  bool initialize(const DriverConfig & cfg, std::string & err) override;
  bool start(FrameCallback cb, std::string & err) override;
  void stop() override;
  bool isRunning() const override { return running_.load(); }

  bool setExposureGain(int exposure_us, int gain) override;
  bool setLaserEnabled(bool enabled, int laser_power = 255) override;
  std::string backendName() const override { return "v4l2_libusb"; }

  /// Locate /dev/video* nodes belonging to MetroX (2207:110c) via /sys/class/video4linux.
  static V4L2DeviceList findV4L2Devices();

  /// Optional helper: download factory calibration files over HID CMD_FILE_READ into out_dir.
  bool downloadCalibration(const std::string & out_dir, std::string & err);

private:
  struct MmapBuffer {
    void * start{nullptr};
    size_t length{0};
  };

  struct V4L2Stream {
    int fd{-1};
    int width{0};
    int height{0};
    uint32_t pixfmt{0};
    std::vector<MmapBuffer> buffers;
  };

  bool openUsbHid(bool send_xu_init, std::string & err);
  void closeUsbHid();
  bool sendUvcXuInit(std::string & err);
  bool hidWrite(const uint8_t * pkt, size_t len, std::string & err);
  bool hidRead(uint8_t * pkt, size_t len, std::string & err);
  bool sendShellCommand(const std::string & cmd, std::string & err);
  bool sendCommandSequence(const std::vector<std::string> & cmds, int delay_ms, std::string & err);
  bool configureHardwareMode(std::string & err);

  bool openV4L2Mmap(
    const std::string & dev_path,
    int width,
    int height,
    uint32_t pixfmt,
    V4L2Stream & stream,
    std::string & err);
  void closeV4L2Mmap(V4L2Stream & stream);
  bool readV4L2Frame(V4L2Stream & stream, int timeout_ms, std::vector<uint8_t> & out_bytes, size_t & bytesused);
  void resetDepthUvcYuy2();

  void depthCaptureLoop();
  void rgbCaptureLoop();

  DriverConfig cfg_;
  FrameCallback callback_;
  std::mutex cb_mutex_;
  std::mutex usb_mutex_;
  std::mutex rgb_mutex_;

  std::string depth_dev_path_;
  std::string rgb_dev_path_;

  libusb_context * usb_ctx_{nullptr};
  libusb_device_handle * usb_handle_{nullptr};
  bool detached_hid_{false};
  uint8_t hid_in_transfer_type_{3};   // 2=BULK, 3=INTERRUPT
  uint8_t hid_out_transfer_type_{3};  // 2=BULK, 3=INTERRUPT

  V4L2Stream depth_stream_;
  V4L2Stream rgb_stream_;
  cv::Mat latest_rgb_bgr_;

  std::atomic<bool> initialized_{false};
  std::atomic<bool> running_{false};
  std::thread depth_thread_;
  std::thread rgb_thread_;
  uint64_t seq_{0};
};

}  // namespace metrox_ros2

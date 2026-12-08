#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace metrox_ros2 {

/// USB IDs and interface / endpoint constants for Revopoint MetroX (VID 0x2207, PID 0x110C).
inline constexpr uint16_t kVendorId = 0x2207;
inline constexpr uint16_t kProductId = 0x110C;

inline constexpr int kIfaceDepthVc = 0;
inline constexpr int kIfaceDepthVs = 1;
inline constexpr int kIfaceRgbVc = 2;
inline constexpr int kIfaceRgbVs = 3;
inline constexpr int kIfaceHid = 4;

inline constexpr uint8_t kEpDepthInt = 0x81;
inline constexpr uint8_t kEpDepthIso = 0x82;
inline constexpr uint8_t kEpRgbInt = 0x83;
inline constexpr uint8_t kEpRgbIso = 0x84;
inline constexpr uint8_t kEpHidIn = 0x85;
inline constexpr uint8_t kEpHidOut = 0x01;

/// UVC Extension Unit 4 initialization on DepthCam VC interface 0.
inline constexpr uint8_t kUvcXuUnitId = 4;
inline constexpr size_t kUvcXuInitPayloadSize = 60;

/// 1024-byte HID command framing.
inline constexpr size_t kHidPacketSize = 1024;
inline constexpr uint32_t kHidMagic = 0x5A5A5A5A;  // "ZZZZ"

inline constexpr uint16_t kCmdFileRead = 0x0500;
inline constexpr uint8_t kCmdFileReadOk = 0x01;
inline constexpr uint8_t kCmdFileReadErr = 0x07;

inline constexpr uint16_t kCmdShell = 0x0101;
inline constexpr uint16_t kSubShell = 0x1000;
inline constexpr uint16_t kCmdLongShell = 0x0100;
inline constexpr uint16_t kCmdImu = 0x0104;
inline constexpr uint16_t kCmdRegOp = 0x0506;

using HidPacket = std::array<uint8_t, kHidPacketSize>;

struct FileReadHeader {
  uint8_t status{0};
  uint32_t total_len{0};
  std::vector<uint8_t> initial_chunk;
};

/// Return the 60-byte UVC Extension Unit init payload ("\x01/tmp/inited" + zero padding).
std::array<uint8_t, kUvcXuInitPayloadSize> uvcXuInitPayload();

/// Build a 1024-byte HID OUT (EP 0x01) command packet.
HidPacket buildHidPacket(
  uint16_t cmd,
  uint16_t sub = 0,
  const std::vector<uint8_t> & header_extra = {},
  const std::vector<uint8_t> & body = {});

/// Build a CMD_FILE_READ (0x0500) request for a remote path on the scanner.
HidPacket buildFileReadPacket(const std::string & remote_path);

/// Build a CMD_SHELL (0x0101 / 0x1000) command packet.
HidPacket buildShellPacket(const std::string & command);

/// Build a CMD_IMU (0x0104) query packet (e.g., "imu&get_IMUStatus").
HidPacket buildImuPacket(const std::string & query);

/// Parse the first 1024-byte response packet for CMD_FILE_READ.
bool parseFileReadHeader(
  const uint8_t * data,
  size_t len,
  FileReadHeader & out,
  std::string & err);

/// Format an /dev/rk_preisp register write command string.
std::string preispCmd(
  uint16_t reg,
  const std::vector<std::string> & args = {},
  const std::string & target = "/dev/rk_preisp");

/// Build the sequence of shell commands to configure Full-Field structured-light capture.
std::vector<std::string> buildFullFieldCommands(
  int width = 800,
  int height = 600,
  int exposure_us = 7000,
  int gain = 3,
  bool projector = true);

/// Build the sequence of shell commands to configure Blue-Laser stereo capture.
std::vector<std::string> buildLaserCommands(
  int width = 1600,
  int height = 1200,
  int exposure_us = 7000,
  int laser_exposure_us = -1,
  int laser_power = 255,
  int gain = 3,
  bool laser_on = true,
  bool keep_stream = false);

/// Build commands to re-apply laser mode/trigger registers on an already-open laser UVC stream.
std::vector<std::string> buildActivateLaserStreamCommands(
  int exposure_us = 1200,
  int gain = 4,
  int laser_power = 255,
  bool laser_on = true,
  const std::string & gain_reg = "0x40",
  int b07 = -1);

/// Build commands to update exposure pulse (0x911) and sensor gain (0x706, 0xA05) live.
std::vector<std::string> buildExposureGainCommands(int exposure_us, int gain);

/// Build commands to soft-reset pre-ISP geometry and disable emitters without dropping USB.
std::vector<std::string> buildSoftResetCommands(int width = 800, int height = 600);

/// Build commands to turn off laser & structured-light emitters cleanly on shutdown.
std::vector<std::string> buildShutdownEmitterCommands();

/// Return the standard remote calibration file paths on the scanner's embedded filesystem.
std::vector<std::string> calibrationRemotePaths();

}  // namespace metrox_ros2

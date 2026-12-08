#include "metrox_ros2/metrox_protocol.hpp"

#include <algorithm>
#include <cstring>
#include <iomanip>
#include <sstream>

namespace metrox_ros2 {

namespace {

inline void writeLe16(uint8_t * dst, uint16_t v) {
  dst[0] = static_cast<uint8_t>(v & 0xFFu);
  dst[1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
}

inline void writeLe32(uint8_t * dst, uint32_t v) {
  dst[0] = static_cast<uint8_t>(v & 0xFFu);
  dst[1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
  dst[2] = static_cast<uint8_t>((v >> 16) & 0xFFu);
  dst[3] = static_cast<uint8_t>((v >> 24) & 0xFFu);
}

inline uint16_t readLe16(const uint8_t * src) {
  return static_cast<uint16_t>(src[0]) | (static_cast<uint16_t>(src[1]) << 8);
}

inline uint32_t readLe32(const uint8_t * src) {
  return static_cast<uint32_t>(src[0]) |
         (static_cast<uint32_t>(src[1]) << 8) |
         (static_cast<uint32_t>(src[2]) << 16) |
         (static_cast<uint32_t>(src[3]) << 24);
}

inline int clampInt(int v, int lo, int hi) {
  return std::max(lo, std::min(hi, v));
}

}  // namespace

std::array<uint8_t, kUvcXuInitPayloadSize> uvcXuInitPayload() {
  std::array<uint8_t, kUvcXuInitPayloadSize> payload{};
  const char init_str[] = "\x01/tmp/inited";
  std::memcpy(payload.data(), init_str, sizeof(init_str) - 1);
  return payload;
}

HidPacket buildHidPacket(
  uint16_t cmd,
  uint16_t sub,
  const std::vector<uint8_t> & header_extra,
  const std::vector<uint8_t> & body)
{
  HidPacket buf{};
  writeLe32(buf.data(), kHidMagic);
  writeLe16(buf.data() + 4, cmd);
  writeLe16(buf.data() + 6, sub);

  if (!header_extra.empty()) {
    const size_t n = std::min<size_t>(header_extra.size(), 32);
    std::memcpy(buf.data() + 8, header_extra.data(), n);
  }
  if (!body.empty()) {
    const size_t max_body = kHidPacketSize - 40;
    const size_t n = std::min(body.size(), max_body);
    std::memcpy(buf.data() + 40, body.data(), n);
  }
  return buf;
}

HidPacket buildFileReadPacket(const std::string & remote_path) {
  std::vector<uint8_t> body;
  body.resize(4 + remote_path.size() + 1, 0);
  writeLe32(body.data(), 0x00000100u);
  std::memcpy(body.data() + 4, remote_path.data(), remote_path.size());
  body[4 + remote_path.size()] = 0;
  return buildHidPacket(kCmdFileRead, 0, {}, body);
}

HidPacket buildShellPacket(const std::string & command) {
  const uint32_t cmd_len_with_nul = static_cast<uint32_t>(command.size() + 1);
  std::vector<uint8_t> body(4 + cmd_len_with_nul, 0);
  writeLe32(body.data(), cmd_len_with_nul);
  std::memcpy(body.data() + 4, command.data(), command.size());
  body[4 + command.size()] = 0;
  return buildHidPacket(kCmdShell, kSubShell, {}, body);
}

HidPacket buildImuPacket(const std::string & query) {
  std::vector<uint8_t> body(query.size() + 1, 0);
  std::memcpy(body.data(), query.data(), query.size());
  body[query.size()] = 0;
  return buildHidPacket(kCmdImu, 0, {}, body);
}

bool parseFileReadHeader(
  const uint8_t * data,
  size_t len,
  FileReadHeader & out,
  std::string & err)
{
  if (data == nullptr || len < 44) {
    err = "HID packet too short (< 44 bytes)";
    return false;
  }
  const uint32_t magic = readLe32(data);
  const uint16_t cmd = readLe16(data + 4);
  if (magic != kHidMagic || cmd != kCmdFileRead) {
    std::ostringstream oss;
    oss << "Unexpected HID header: magic=0x" << std::hex << magic
        << " cmd=0x" << cmd;
    err = oss.str();
    return false;
  }
  out.status = data[6];
  if (out.status != kCmdFileReadOk) {
    out.total_len = 0;
    out.initial_chunk.clear();
    return true;
  }
  out.total_len = readLe32(data + 40);
  out.initial_chunk.assign(data + 44, data + len);
  return true;
}

std::string preispCmd(
  uint16_t reg,
  const std::vector<std::string> & args,
  const std::string & target)
{
  std::ostringstream oss;
  oss << "echo s 0x" << std::hex << std::nouppercase << reg << std::dec;
  for (const auto & a : args) {
    oss << ' ' << a;
  }
  oss << " > " << target;
  return oss.str();
}

std::vector<std::string> buildFullFieldCommands(
  int width,
  int height,
  int exposure_us,
  int gain,
  bool projector)
{
  const int pulse_us = clampInt(exposure_us, 100, 3000);
  const int sensor_gain = clampInt(gain, 1, 20) * 12;
  const std::string w_str = std::to_string(width);
  const std::string h_str = std::to_string(height);
  const std::string g_str = std::to_string(gain);
  const std::string sg_str = std::to_string(sensor_gain);
  const std::string proj_str = projector ? "1" : "0";

  return {
    preispCmd(0x48D, {"0"}),
    preispCmd(0xB03, {"0"}),
    preispCmd(0xB01, {"0"}),
    preispCmd(0xB05, {"0"}),
    preispCmd(0x707, {"200", "600"}),
    preispCmd(0x483),
    preispCmd(0x904, {"0"}),
    preispCmd(0x702, {w_str, h_str}, "/dev/rk_preisp_1"),
    preispCmd(0x702, {w_str, h_str}, "/dev/rk_preisp_2"),
    preispCmd(0x481, {"1"}),
    preispCmd(0x488, {"0"}),
    preispCmd(0x903, {"0x10"}),
    preispCmd(0xA05, {g_str}, "/dev/rk_preisp_1"),
    preispCmd(0xA05, {g_str}, "/dev/rk_preisp_2"),
    preispCmd(0x706, {sg_str}, "/dev/rk_preisp_1"),
    preispCmd(0x706, {sg_str}, "/dev/rk_preisp_2"),
    preispCmd(0xB01, {proj_str}),
    preispCmd(0x910, {std::to_string(std::max(exposure_us, 7000))}),
    preispCmd(0x911, {std::to_string(pulse_us)}),
    preispCmd(0xB07, {"81"}),
    preispCmd(0x707, {"150", "500"}),
    preispCmd(0x705, {"5"}, "/dev/rk_preisp_1"),
    preispCmd(0x705, {"5"}, "/dev/rk_preisp_2"),
    preispCmd(0xA04, {"0"}, "/dev/rk_preisp_1"),
    preispCmd(0xA04, {"0"}, "/dev/rk_preisp_2"),
    preispCmd(0xB04, {"1"}),
    preispCmd(0x484, {proj_str}),
  };
}

std::vector<std::string> buildLaserCommands(
  int width,
  int height,
  int exposure_us,
  int laser_exposure_us,
  int laser_power,
  int gain,
  bool laser_on,
  bool keep_stream)
{
  const int raw_pulse = (laser_exposure_us >= 0) ? laser_exposure_us : exposure_us;
  const int pulse_us = clampInt(raw_pulse, 100, 3000);
  const int sensor_gain = clampInt(gain, 1, 20) * 12;
  const int pwr = laser_on ? clampInt(laser_power, 0, 255) : 0;
  const std::string gain_reg = (width >= 1600) ? "0x40" : "0x10";
  const int b07 = (width >= 1600) ? 81 : 58;
  const int ir_exp = std::max(exposure_us, (width >= 1600) ? 15000 : 7000);

  const std::string w_str = std::to_string(width);
  const std::string h_str = std::to_string(height);
  const std::string g_str = std::to_string(gain);
  const std::string sg_str = std::to_string(sensor_gain);

  return {
    preispCmd(0x484, {"0"}),
    preispCmd(0x3001, {"7"}),
    preispCmd(0x488, {"0"}),
    preispCmd(0x903, {gain_reg}),
    preispCmd(0xB07, {std::to_string(b07)}),
    preispCmd(0xB05, {"0"}),
    preispCmd(0xB03, {"0"}),
    preispCmd(0x702, {w_str, h_str}, "/dev/rk_preisp_1"),
    preispCmd(0x702, {w_str, h_str}, "/dev/rk_preisp_2"),
    preispCmd(0xA05, {g_str}, "/dev/rk_preisp_1"),
    preispCmd(0xA05, {g_str}, "/dev/rk_preisp_2"),
    preispCmd(0x706, {sg_str}, "/dev/rk_preisp_1"),
    preispCmd(0x706, {sg_str}, "/dev/rk_preisp_2"),
    preispCmd(0xB01, {(laser_on || keep_stream) ? "1" : "0"}),
    preispCmd(0x910, {std::to_string(ir_exp)}),
    preispCmd(0x911, {std::to_string(pulse_us)}),
    preispCmd(0x48D, {std::to_string(pwr)}),
    preispCmd(0xB08, {"1406"}),
    preispCmd(0xB04, {"1"}),
  };
}

std::vector<std::string> buildActivateLaserStreamCommands(
  int exposure_us,
  int gain,
  int laser_power,
  bool laser_on,
  const std::string & gain_reg,
  int b07)
{
  const int pulse_us = clampInt(exposure_us, 100, 3000);
  const int sensor_gain = clampInt(gain, 1, 20) * 12;
  const int pwr = laser_on ? clampInt(laser_power, 0, 255) : 0;
  const int ir_exp = std::max(exposure_us, (gain_reg != "0x10") ? 15000 : 7000);
  const int b07_val = (b07 >= 0) ? b07 : ((gain_reg == "0x10") ? 58 : 81);

  const std::string g_str = std::to_string(gain);
  const std::string sg_str = std::to_string(sensor_gain);

  return {
    preispCmd(0x3001, {"7"}),
    preispCmd(0xB07, {std::to_string(b07_val)}),
    preispCmd(0xB05, {"0"}),
    preispCmd(0xB03, {"0"}),
    preispCmd(0x903, {gain_reg}),
    preispCmd(0xA05, {g_str}, "/dev/rk_preisp_1"),
    preispCmd(0xA05, {g_str}, "/dev/rk_preisp_2"),
    preispCmd(0x706, {sg_str}, "/dev/rk_preisp_1"),
    preispCmd(0x706, {sg_str}, "/dev/rk_preisp_2"),
    preispCmd(0xB01, {"1"}),
    preispCmd(0x910, {std::to_string(ir_exp)}),
    preispCmd(0x911, {std::to_string(pulse_us)}),
    preispCmd(0x48D, {std::to_string(pwr)}),
    preispCmd(0xB08, {"1406"}),
    preispCmd(0xB04, {"1"}),
  };
}

std::vector<std::string> buildExposureGainCommands(int exposure_us, int gain) {
  const int pulse_us = clampInt(exposure_us, 100, 3000);
  const int sensor_gain = clampInt(gain, 1, 20) * 12;
  const std::string g_str = std::to_string(gain);
  const std::string sg_str = std::to_string(sensor_gain);
  return {
    preispCmd(0x911, {std::to_string(pulse_us)}),
    preispCmd(0x706, {sg_str}, "/dev/rk_preisp_1"),
    preispCmd(0x706, {sg_str}, "/dev/rk_preisp_2"),
    preispCmd(0xA05, {g_str}, "/dev/rk_preisp_1"),
    preispCmd(0xA05, {g_str}, "/dev/rk_preisp_2"),
  };
}

std::vector<std::string> buildSoftResetCommands(int width, int height) {
  const std::string w_str = std::to_string(width);
  const std::string h_str = std::to_string(height);
  return {
    preispCmd(0x702, {w_str, h_str}, "/dev/rk_preisp_1"),
    preispCmd(0x702, {w_str, h_str}, "/dev/rk_preisp_2"),
    preispCmd(0xB01, {"1"}),
    preispCmd(0x484, {"0"}),
    preispCmd(0x48D, {"0"}),
  };
}

std::vector<std::string> buildShutdownEmitterCommands() {
  return {
    preispCmd(0x48D, {"0"}),
    preispCmd(0x484, {"0"}),
    preispCmd(0xB05, {"0"}),
    preispCmd(0xB01, {"0"}),
  };
}

std::vector<std::string> calibrationRemotePaths() {
  return {
    "/data/camparam/camparam.yaml",
    "/data/camparam/metroExtra.bin",
    "/data/camparam/LC_RT.bin",
    "/data/camparam/Distort.bin",
    "/data/camparam/Pl.bin",
    "/data/camparam/camparamLR/Q.bin",
    "/data/camparam/mapparamL.bin",
    "/data/camparam/mapparamR.bin",
    "/data/camparam/Prgb.bin",
  };
}

}  // namespace metrox_ros2

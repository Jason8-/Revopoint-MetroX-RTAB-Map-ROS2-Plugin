#include "metrox_ros2/native_metrox_driver.hpp"

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <sstream>

#include <fcntl.h>
#include <linux/videodev2.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

#include <opencv2/imgcodecs.hpp>

#ifdef METROX_HAS_LIBUSB
#include <libusb-1.0/libusb.h>
#endif

#include "metrox_ros2/metrox_protocol.hpp"

namespace metrox_ros2 {

namespace {

int xioctl(int fd, unsigned long request, void * arg) {
  int r = 0;
  do {
    r = ::ioctl(fd, request, arg);
  } while (r == -1 && errno == EINTR);
  return r;
}

int64_t nowSystemNs() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
           std::chrono::system_clock::now().time_since_epoch())
    .count();
}

std::string readTrimmedText(const std::filesystem::path & p) {
  std::ifstream ifs(p);
  if (!ifs.is_open()) {
    return "";
  }
  std::string line;
  std::getline(ifs, line);
  while (!line.empty() && (line.back() == '\r' || line.back() == '\n' || line.back() == ' ')) {
    line.pop_back();
  }
  return line;
}

std::string toLower(std::string s) {
  for (char & c : s) {
    c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  }
  return s;
}

}  // namespace

NativeMetroXDriver::~NativeMetroXDriver() {
  stop();
  closeUsbHid();
}

V4L2DeviceList NativeMetroXDriver::findV4L2Devices() {
  V4L2DeviceList out;
  const std::filesystem::path v4l_sys("/sys/class/video4linux");
  if (!std::filesystem::exists(v4l_sys)) {
    return out;
  }

  std::vector<std::filesystem::path> entries;
  for (const auto & entry : std::filesystem::directory_iterator(v4l_sys)) {
    entries.push_back(entry.path());
  }
  std::sort(entries.begin(), entries.end());

  std::ostringstream vid_hex, pid_hex;
  vid_hex << std::hex << kVendorId;
  pid_hex << std::hex << kProductId;

  for (const auto & node : entries) {
    const std::filesystem::path dev_link = node / "device";
    if (!std::filesystem::exists(dev_link)) {
      continue;
    }
    std::error_code ec;
    const std::filesystem::path usb_dev = std::filesystem::canonical(dev_link, ec).parent_path();
    if (ec) {
      continue;
    }
    const std::string vid = toLower(readTrimmedText(usb_dev / "idVendor"));
    const std::string pid = toLower(readTrimmedText(usb_dev / "idProduct"));
    if (vid != vid_hex.str() || pid != pid_hex.str()) {
      continue;
    }

    const std::string dev_name = toLower(readTrimmedText(node / "name"));
    const std::string dev_path = "/dev/" + node.filename().string();

    // Check if device supports video capture (skip metadata-only nodes when possible)
    const int fd = ::open(dev_path.c_str(), O_RDWR | O_NONBLOCK);
    if (fd >= 0) {
      v4l2_capability cap{};
      if (xioctl(fd, VIDIOC_QUERYCAP, &cap) == 0) {
        const uint32_t caps = (cap.capabilities & V4L2_CAP_DEVICE_CAPS)
                                ? cap.device_caps
                                : cap.capabilities;
        if (!(caps & V4L2_CAP_VIDEO_CAPTURE)) {
          ::close(fd);
          continue;
        }
      }
      ::close(fd);
    }

    if (dev_name.find("depth") != std::string::npos) {
      out.depth.push_back(dev_path);
    } else if (dev_name.find("rgb") != std::string::npos) {
      out.rgb.push_back(dev_path);
    } else {
      out.other.push_back(dev_path);
    }
  }
  return out;
}

bool NativeMetroXDriver::openUsbHid(bool send_xu_init, std::string & err) {
#ifdef METROX_HAS_LIBUSB
  std::lock_guard<std::mutex> lock(usb_mutex_);
  if (usb_handle_ != nullptr) {
    return true;
  }
  if (usb_ctx_ == nullptr) {
    const int rc = libusb_init(&usb_ctx_);
    if (rc != 0) {
      err = std::string("libusb_init failed: ") + libusb_error_name(rc);
      return false;
    }
  }

  usb_handle_ = libusb_open_device_with_vid_pid(usb_ctx_, kVendorId, kProductId);
  if (usb_handle_ == nullptr) {
    err = "Revopoint MetroX (2207:110c) USB device not found or lacks udev permissions";
    return false;
  }

  if (libusb_kernel_driver_active(usb_handle_, kIfaceHid) == 1) {
    if (libusb_detach_kernel_driver(usb_handle_, kIfaceHid) == 0) {
      detached_hid_ = true;
    }
  }

  const int claim_rc = libusb_claim_interface(usb_handle_, kIfaceHid);
  if (claim_rc != 0) {
    err = std::string("Failed to claim MetroX HID interface 4: ") + libusb_error_name(claim_rc);
    closeUsbHid();
    return false;
  }

  // Inspect active endpoint transfer types on Interface 4
  libusb_device * dev = libusb_get_device(usb_handle_);
  libusb_config_descriptor * cfg_desc = nullptr;
  if (libusb_get_active_config_descriptor(dev, &cfg_desc) == 0 && cfg_desc != nullptr) {
    for (uint8_t i = 0; i < cfg_desc->bNumInterfaces; ++i) {
      const auto & iface = cfg_desc->interface[i];
      for (int a = 0; a < iface.num_altsetting; ++a) {
        const auto & alt = iface.altsetting[a];
        if (alt.bInterfaceNumber == kIfaceHid) {
          for (uint8_t e = 0; e < alt.bNumEndpoints; ++e) {
            const auto & ep = alt.endpoint[e];
            const uint8_t tt = ep.bmAttributes & LIBUSB_TRANSFER_TYPE_MASK;
            if (ep.bEndpointAddress == kEpHidIn) {
              hid_in_transfer_type_ = tt;
            } else if (ep.bEndpointAddress == kEpHidOut) {
              hid_out_transfer_type_ = tt;
            }
          }
        }
      }
    }
    libusb_free_config_descriptor(cfg_desc);
  }

  if (send_xu_init) {
    std::string xu_err;
    sendUvcXuInit(xu_err);  // Ignore EBUSY when uvcvideo owns Interface 0
  }
  return true;
#else
  (void)send_xu_init;
  err = "libusb-1.0 not linked; HID control disabled";
  return false;
#endif
}

void NativeMetroXDriver::closeUsbHid() {
#ifdef METROX_HAS_LIBUSB
  std::lock_guard<std::mutex> lock(usb_mutex_);
  if (usb_handle_ != nullptr) {
    libusb_release_interface(usb_handle_, kIfaceHid);
    if (detached_hid_) {
      libusb_attach_kernel_driver(usb_handle_, kIfaceHid);
      detached_hid_ = false;
    }
    libusb_close(usb_handle_);
    usb_handle_ = nullptr;
  }
  if (usb_ctx_ != nullptr) {
    libusb_exit(usb_ctx_);
    usb_ctx_ = nullptr;
  }
#endif
}

bool NativeMetroXDriver::sendUvcXuInit(std::string & err) {
#ifdef METROX_HAS_LIBUSB
  if (usb_handle_ == nullptr) {
    err = "USB handle not open";
    return false;
  }
  auto payload = uvcXuInitPayload();
  const int rc = libusb_control_transfer(
    usb_handle_,
    0x21,
    0x01,
    0x0100,
    static_cast<uint16_t>((kUvcXuUnitId << 8) | kIfaceDepthVc),
    payload.data(),
    static_cast<uint16_t>(payload.size()),
    2000);
  // LIBUSB_ERROR_BUSY (-6) occurs normally when Linux uvcvideo already owns Interface 0
  if (rc < 0 && rc != LIBUSB_ERROR_BUSY) {
    err = std::string("UVC XU init failed: ") + libusb_error_name(rc);
    return false;
  }
  return true;
#else
  (void)err;
  return false;
#endif
}

bool NativeMetroXDriver::hidWrite(const uint8_t * pkt, size_t len, std::string & err) {
#ifdef METROX_HAS_LIBUSB
  if (usb_handle_ == nullptr) {
    err = "USB handle not open";
    return false;
  }
  int transferred = 0;
  int rc = 0;
  if (hid_out_transfer_type_ == LIBUSB_TRANSFER_TYPE_BULK) {
    rc = libusb_bulk_transfer(
      usb_handle_, kEpHidOut, const_cast<uint8_t *>(pkt), static_cast<int>(len), &transferred, 2000);
  } else {
    rc = libusb_interrupt_transfer(
      usb_handle_, kEpHidOut, const_cast<uint8_t *>(pkt), static_cast<int>(len), &transferred, 2000);
  }
  if (rc != 0 || transferred != static_cast<int>(len)) {
    err = std::string("HID write failed: ") + libusb_error_name(rc);
    return false;
  }
  return true;
#else
  (void)pkt;
  (void)len;
  (void)err;
  return false;
#endif
}

bool NativeMetroXDriver::hidRead(uint8_t * pkt, size_t len, std::string & err) {
#ifdef METROX_HAS_LIBUSB
  if (usb_handle_ == nullptr) {
    err = "USB handle not open";
    return false;
  }
  int transferred = 0;
  int rc = 0;
  if (hid_in_transfer_type_ == LIBUSB_TRANSFER_TYPE_BULK) {
    rc = libusb_bulk_transfer(usb_handle_, kEpHidIn, pkt, static_cast<int>(len), &transferred, 2000);
  } else {
    rc = libusb_interrupt_transfer(usb_handle_, kEpHidIn, pkt, static_cast<int>(len), &transferred, 2000);
  }
  if (rc != 0 || transferred <= 0) {
    err = std::string("HID read failed: ") + libusb_error_name(rc);
    return false;
  }
  return true;
#else
  (void)pkt;
  (void)len;
  (void)err;
  return false;
#endif
}

bool NativeMetroXDriver::sendShellCommand(const std::string & cmd, std::string & err) {
  std::lock_guard<std::mutex> lock(usb_mutex_);
  const HidPacket pkt = buildShellPacket(cmd);
  return hidWrite(pkt.data(), pkt.size(), err);
}

bool NativeMetroXDriver::sendCommandSequence(
  const std::vector<std::string> & cmds,
  int delay_ms,
  std::string & err)
{
  for (const auto & c : cmds) {
    if (!sendShellCommand(c, err)) {
      return false;
    }
    if (delay_ms > 0) {
      std::this_thread::sleep_for(std::chrono::milliseconds(delay_ms));
    }
  }
  return true;
}

bool NativeMetroXDriver::configureHardwareMode(std::string & err) {
#ifdef METROX_HAS_LIBUSB
  if (usb_handle_ == nullptr) {
    return true;
  }
  if (cfg_.mode == ScanMode::FULL_FIELD) {
    return sendCommandSequence(
      buildFullFieldCommands(cfg_.width, cfg_.height, cfg_.exposure_us, cfg_.gain, true), 10, err);
  }
  return sendCommandSequence(
    buildLaserCommands(
      cfg_.width,
      cfg_.height,
      cfg_.exposure_us,
      cfg_.exposure_us,
      cfg_.laser_power,
      cfg_.gain,
      cfg_.laser_power > 0,
      true),
    10,
    err);
#else
  (void)err;
  return true;
#endif
}

bool NativeMetroXDriver::downloadCalibration(const std::string & out_dir, std::string & err) {
#ifdef METROX_HAS_LIBUSB
  std::lock_guard<std::mutex> lock(usb_mutex_);
  if (usb_handle_ == nullptr) {
    err = "USB HID not connected";
    return false;
  }
  std::filesystem::create_directories(out_dir);
  bool got_yaml = false;
  for (const auto & remote : calibrationRemotePaths()) {
    const HidPacket req = buildFileReadPacket(remote);
    if (!hidWrite(req.data(), req.size(), err)) {
      return false;
    }
    HidPacket resp{};
    if (!hidRead(resp.data(), resp.size(), err)) {
      return false;
    }
    FileReadHeader hdr;
    std::string hdr_err;
    if (!parseFileReadHeader(resp.data(), resp.size(), hdr, hdr_err)) {
      continue;
    }
    if (hdr.status != kCmdFileReadOk || hdr.total_len == 0) {
      continue;
    }
    std::vector<uint8_t> buf = std::move(hdr.initial_chunk);
    while (buf.size() < hdr.total_len) {
      HidPacket next{};
      if (!hidRead(next.data(), next.size(), err)) {
        break;
      }
      buf.insert(buf.end(), next.begin(), next.end());
    }
    if (buf.size() >= hdr.total_len) {
      const std::filesystem::path dest = std::filesystem::path(out_dir) /
                                         std::filesystem::path(remote).filename();
      std::ofstream ofs(dest, std::ios::binary);
      ofs.write(reinterpret_cast<const char *>(buf.data()), static_cast<std::streamsize>(hdr.total_len));
      if (dest.filename() == "camparam.yaml") {
        got_yaml = true;
      }
    }
  }
  return got_yaml;
#else
  (void)out_dir;
  err = "libusb-1.0 not available";
  return false;
#endif
}

bool NativeMetroXDriver::openV4L2Mmap(
  const std::string & dev_path,
  int width,
  int height,
  uint32_t pixfmt,
  V4L2Stream & stream,
  std::string & err)
{
  closeV4L2Mmap(stream);

  const int fd = ::open(dev_path.c_str(), O_RDWR | O_NONBLOCK);
  if (fd < 0) {
    err = "Failed to open V4L2 device " + dev_path + ": " + std::strerror(errno);
    return false;
  }

  v4l2_format fmt{};
  fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  fmt.fmt.pix.width = static_cast<uint32_t>(width);
  fmt.fmt.pix.height = static_cast<uint32_t>(height);
  fmt.fmt.pix.pixelformat = pixfmt;
  fmt.fmt.pix.field = V4L2_FIELD_NONE;
  if (xioctl(fd, VIDIOC_S_FMT, &fmt) < 0) {
    err = "VIDIOC_S_FMT failed on " + dev_path + ": " + std::strerror(errno);
    ::close(fd);
    return false;
  }

  v4l2_requestbuffers req{};
  req.count = 4;
  req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  req.memory = V4L2_MEMORY_MMAP;
  if (xioctl(fd, VIDIOC_REQBUFS, &req) < 0 || req.count < 2) {
    err = "VIDIOC_REQBUFS failed on " + dev_path + ": " + std::strerror(errno);
    ::close(fd);
    return false;
  }

  stream.fd = fd;
  stream.width = static_cast<int>(fmt.fmt.pix.width);
  stream.height = static_cast<int>(fmt.fmt.pix.height);
  stream.pixfmt = fmt.fmt.pix.pixelformat;
  stream.buffers.resize(req.count);

  for (uint32_t i = 0; i < req.count; ++i) {
    v4l2_buffer buf{};
    buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    buf.memory = V4L2_MEMORY_MMAP;
    buf.index = i;
    if (xioctl(fd, VIDIOC_QUERYBUF, &buf) < 0) {
      err = "VIDIOC_QUERYBUF failed: " + std::string(std::strerror(errno));
      closeV4L2Mmap(stream);
      return false;
    }
    void * ptr = ::mmap(nullptr, buf.length, PROT_READ | PROT_WRITE, MAP_SHARED, fd, buf.m.offset);
    if (ptr == MAP_FAILED) {
      err = "mmap failed: " + std::string(std::strerror(errno));
      closeV4L2Mmap(stream);
      return false;
    }
    stream.buffers[i] = {ptr, buf.length};
    if (xioctl(fd, VIDIOC_QBUF, &buf) < 0) {
      err = "VIDIOC_QBUF failed: " + std::string(std::strerror(errno));
      closeV4L2Mmap(stream);
      return false;
    }
  }

  v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  if (xioctl(fd, VIDIOC_STREAMON, &type) < 0) {
    err = "VIDIOC_STREAMON failed on " + dev_path + ": " + std::strerror(errno);
    closeV4L2Mmap(stream);
    return false;
  }

  return true;
}

void NativeMetroXDriver::closeV4L2Mmap(V4L2Stream & stream) {
  if (stream.fd >= 0) {
    v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    xioctl(stream.fd, VIDIOC_STREAMOFF, &type);
    for (auto & b : stream.buffers) {
      if (b.start != nullptr && b.start != MAP_FAILED) {
        ::munmap(b.start, b.length);
      }
    }
    stream.buffers.clear();
    ::close(stream.fd);
    stream.fd = -1;
  }
}

bool NativeMetroXDriver::readV4L2Frame(
  V4L2Stream & stream,
  int timeout_ms,
  std::vector<uint8_t> & out_bytes,
  size_t & bytesused)
{
  bytesused = 0;
  if (stream.fd < 0) {
    return false;
  }
  pollfd pfd{};
  pfd.fd = stream.fd;
  pfd.events = POLLIN;
  const int pr = ::poll(&pfd, 1, timeout_ms);
  if (pr <= 0 || !(pfd.revents & POLLIN)) {
    return false;
  }

  v4l2_buffer buf{};
  buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  buf.memory = V4L2_MEMORY_MMAP;
  if (xioctl(stream.fd, VIDIOC_DQBUF, &buf) < 0) {
    return false;
  }
  if (buf.index < stream.buffers.size()) {
    bytesused = std::min(static_cast<size_t>(buf.bytesused), stream.buffers[buf.index].length);
    out_bytes.resize(bytesused);
    std::memcpy(out_bytes.data(), stream.buffers[buf.index].start, bytesused);
  }
  xioctl(stream.fd, VIDIOC_QBUF, &buf);
  return bytesused > 0;
}

void NativeMetroXDriver::resetDepthUvcYuy2() {
  if (depth_dev_path_.empty()) {
    return;
  }
  std::string ignored;
  sendCommandSequence(buildSoftResetCommands(800, 600), 10, ignored);
  std::this_thread::sleep_for(std::chrono::milliseconds(80));
  V4L2Stream tmp;
  if (openV4L2Mmap(depth_dev_path_, 800, 600, V4L2_PIX_FMT_YUYV, tmp, ignored)) {
    std::vector<uint8_t> dummy;
    size_t n = 0;
    readV4L2Frame(tmp, 300, dummy, n);
    closeV4L2Mmap(tmp);
    std::this_thread::sleep_for(std::chrono::milliseconds(150));
  }
}

bool NativeMetroXDriver::initialize(const DriverConfig & cfg, std::string & err) {
  stop();
  cfg_ = cfg;

  const V4L2DeviceList v4l = findV4L2Devices();
  depth_dev_path_ = !cfg_.depth_device.empty()
                      ? cfg_.depth_device
                      : (!v4l.depth.empty() ? v4l.depth.front() : "");
  rgb_dev_path_ = !cfg_.rgb_device.empty()
                    ? cfg_.rgb_device
                    : (!v4l.rgb.empty() ? v4l.rgb.front() : "");

  if (depth_dev_path_.empty()) {
    err = "No Revopoint MetroX DepthCam /dev/video* found (check USB 3.0 connection and udev rules)";
    return false;
  }

  std::string usb_err;
  openUsbHid(true, usb_err);  // Continue even if HID is unavailable (V4L2-only fallback)

  initialized_.store(true);
  return true;
}

bool NativeMetroXDriver::start(FrameCallback cb, std::string & err) {
  if (!initialized_.load()) {
    err = "NativeMetroXDriver::initialize() must be called before start()";
    return false;
  }
  if (running_.load()) {
    return true;
  }

  {
    std::lock_guard<std::mutex> lock(cb_mutex_);
    callback_ = std::move(cb);
  }

  if (!configureHardwareMode(err)) {
    return false;
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(150));

  if (!openV4L2Mmap(
        depth_dev_path_, cfg_.width, cfg_.height * 2, V4L2_PIX_FMT_Y16, depth_stream_, err))
  {
    return false;
  }

  // Re-apply laser stream registers after opening Y16 stream (required by MetroX pre-ISP)
  if (cfg_.mode == ScanMode::LASER) {
    std::vector<uint8_t> flush_buf;
    size_t n = 0;
    readV4L2Frame(depth_stream_, 250, flush_buf, n);
    std::string usb_err;
    sendCommandSequence(
      buildActivateLaserStreamCommands(
        cfg_.exposure_us,
        cfg_.gain,
        cfg_.laser_power,
        cfg_.laser_power > 0,
        (cfg_.width >= 1600) ? "0x40" : "0x10"),
      10,
      usb_err);
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    readV4L2Frame(depth_stream_, 250, flush_buf, n);
  }

  // Open RGB camera stream at 1600x1200 MJPEG when enabled and not in 2MP laser USB-bandwidth conflict
  const bool is_2mp_laser = (cfg_.mode == ScanMode::LASER && cfg_.width >= 1600);
  if (cfg_.enable_rgb && !rgb_dev_path_.empty() && !is_2mp_laser) {
    std::string rgb_err;
    if (openV4L2Mmap(rgb_dev_path_, 1600, 1200, V4L2_PIX_FMT_MJPEG, rgb_stream_, rgb_err)) {
      rgb_thread_ = std::thread(&NativeMetroXDriver::rgbCaptureLoop, this);
    }
  }

  seq_ = 0;
  running_.store(true);
  depth_thread_ = std::thread(&NativeMetroXDriver::depthCaptureLoop, this);
  return true;
}

void NativeMetroXDriver::stop() {
  running_.store(false);
  if (depth_thread_.joinable()) {
    depth_thread_.join();
  }
  if (rgb_thread_.joinable()) {
    rgb_thread_.join();
  }
  closeV4L2Mmap(depth_stream_);
  closeV4L2Mmap(rgb_stream_);

  if (initialized_.load()) {
    std::string ignored;
    if (cfg_.mode == ScanMode::LASER) {
      resetDepthUvcYuy2();
    }
    sendCommandSequence(buildShutdownEmitterCommands(), 5, ignored);
  }
}

bool NativeMetroXDriver::setExposureGain(int exposure_us, int gain) {
  cfg_.exposure_us = exposure_us;
  cfg_.gain = gain;
  std::string err;
  return sendCommandSequence(buildExposureGainCommands(exposure_us, gain), 5, err);
}

bool NativeMetroXDriver::setLaserEnabled(bool enabled, int laser_power) {
  cfg_.laser_power = enabled ? laser_power : 0;
  std::string err;
  const int pwr = enabled ? std::max(0, std::min(255, laser_power)) : 0;
  return sendCommandSequence(
    {preispCmd(0xB01, {"1"}), preispCmd(0x48D, {std::to_string(pwr)})}, 5, err);
}

void NativeMetroXDriver::rgbCaptureLoop() {
  std::vector<uint8_t> mjpg_buf;
  while (running_.load() && rgb_stream_.fd >= 0) {
    size_t used = 0;
    if (!readV4L2Frame(rgb_stream_, 500, mjpg_buf, used)) {
      continue;
    }
    cv::Mat raw(1, static_cast<int>(used), CV_8UC1, mjpg_buf.data());
    cv::Mat decoded = cv::imdecode(raw, cv::IMREAD_COLOR);
    if (!decoded.empty()) {
      std::lock_guard<std::mutex> lock(rgb_mutex_);
      latest_rgb_bgr_ = std::move(decoded);
    }
  }
}

void NativeMetroXDriver::depthCaptureLoop() {
  const int w = cfg_.width;
  const int h = cfg_.height;
  const size_t plane_bytes = static_cast<size_t>(w) * static_cast<size_t>(h);
  const size_t expected_y16_bytes = static_cast<size_t>(w) * static_cast<size_t>(h * 2) * sizeof(uint16_t);

  std::vector<uint8_t> raw_buf;
  int consec_fails = 0;

  while (running_.load()) {
    size_t used = 0;
    if (!readV4L2Frame(depth_stream_, 500, raw_buf, used) || used < expected_y16_bytes) {
      ++consec_fails;
      if (consec_fails >= 8) {
        // Attempt clean V4L2 + pre-ISP recovery on stall
        closeV4L2Mmap(depth_stream_);
        std::string err;
        configureHardwareMode(err);
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        openV4L2Mmap(depth_dev_path_, w, h * 2, V4L2_PIX_FMT_Y16, depth_stream_, err);
        consec_fails = 0;
      }
      continue;
    }
    consec_fails = 0;

    MetroXFrame frame;
    frame.sequence = seq_++;
    frame.timestamp_ns = nowSystemNs();
    frame.is_full_field = (cfg_.mode == ScanMode::FULL_FIELD);

    // Top H rows: uint16 onboard depth (0.01 mm units)
    frame.depth_u16 = cv::Mat(h, w, CV_16UC1);
    std::memcpy(frame.depth_u16.data, raw_buf.data(), plane_bytes * sizeof(uint16_t));

    // Bottom H rows: 8-bit Left IR followed by 8-bit Right IR
    const uint8_t * ir_base = raw_buf.data() + plane_bytes * sizeof(uint16_t);
    frame.ir_left = cv::Mat(h, w, CV_8UC1);
    frame.ir_right = cv::Mat(h, w, CV_8UC1);
    std::memcpy(frame.ir_left.data, ir_base, plane_bytes);
    std::memcpy(frame.ir_right.data, ir_base + plane_bytes, plane_bytes);

    if (cfg_.enable_rgb) {
      std::lock_guard<std::mutex> lock(rgb_mutex_);
      if (!latest_rgb_bgr_.empty()) {
        frame.rgb_bgr = latest_rgb_bgr_.clone();
      }
    }

    FrameCallback cb;
    {
      std::lock_guard<std::mutex> lock(cb_mutex_);
      cb = callback_;
    }
    if (cb) {
      cb(std::move(frame));
    }
  }
}

}  // namespace metrox_ros2

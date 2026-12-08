#include "metrox_ros2/stub_driver.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <vector>

namespace metrox_ros2 {

namespace {

int64_t nowRealNs() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
           std::chrono::system_clock::now().time_since_epoch())
    .count();
}

void drawGaussianStripePixel(
  cv::Mat & img,
  int x,
  double yc,
  double peak_add,
  double sigma_px,
  bool with_zero_flank)
{
  const int h = img.rows;
  const int w = img.cols;
  if (x < 0 || x >= w) {
    return;
  }
  const int y_center = static_cast<int>(std::lround(yc));
  const int rad = 2;
  for (int dy = -rad; dy <= rad; ++dy) {
    const int y = y_center + dy;
    if (y < 0 || y >= h) {
      continue;
    }
    const double d = static_cast<double>(y) - yc;
    const double val = static_cast<double>(img.at<uint8_t>(y, x)) +
                       peak_add * std::exp(-0.5 * (d * d) / (sigma_px * sigma_px));
    img.at<uint8_t>(y, x) = static_cast<uint8_t>(std::max<long>(0, std::min<long>(255, std::lround(val))));
  }
  if (with_zero_flank) {
    if (y_center - 3 >= 0 && img.at<uint8_t>(y_center - 3, x) < 50) {
      img.at<uint8_t>(y_center - 3, x) = 0;
    }
    if (y_center + 3 < h && img.at<uint8_t>(y_center + 3, x) < 50) {
      img.at<uint8_t>(y_center + 3, x) = 0;
    }
  }
}

double disparityFromDepthMeters(
  const StereoCalibration & s,
  int w,
  int h,
  double z_m)
{
  if (!s.has_q || std::abs(s.q_matrix[3 * 4 + 2]) < 1e-12) {
    double fx = 0.0, fy = 0.0, cx = 0.0, cy = 0.0;
    s.rectifiedIntrinsics(w, h, fx, fy, cx, cy);
    const bool vert = s.isVerticalBaseline();
    const double f = vert ? fy : fx;
    const double b = std::abs(vert ? s.stereo_translation[1] : s.stereo_translation[0]) * s.unit_scale_to_m;
    return f * b / std::max(z_m, 1e-4);
  }
  const double z_native = z_m / std::max(s.unit_scale_to_m, 1e-12);
  const double scale = s.isVerticalBaseline()
                         ? (static_cast<double>(s.height) / static_cast<double>(std::max(h, 1)))
                         : (static_cast<double>(s.width) / static_cast<double>(std::max(w, 1)));
  const double q23 = s.q_matrix[2 * 4 + 3];
  const double q32 = s.q_matrix[3 * 4 + 2];
  const double q33 = s.q_matrix[3 * 4 + 3];
  return ((q23 / std::max(z_native, 1e-6)) - q33) / (q32 * scale);
}

}  // namespace

StubMetroXDriver::~StubMetroXDriver() {
  stop();
}

bool StubMetroXDriver::initialize(const DriverConfig & cfg, std::string & err) {
  (void)err;
  stop();
  cfg_ = cfg;

  if (!cfg_.synthetic_mode) {
    // TODO(user): Initialize your custom MetroX Linux driver handle here, e.g.:
    //   if (!my_driver_.open(cfg_.depth_device, cfg_.rgb_device)) {
    //     err = "Failed to open MetroX device";
    //     return false;
    //   }
    //   if (cfg_.mode == ScanMode::FULL_FIELD) {
    //     my_driver_.configureFullField(cfg_.width, cfg_.height, cfg_.exposure_us, cfg_.gain);
    //   } else {
    //     my_driver_.configureLaser(cfg_.width, cfg_.height, cfg_.exposure_us, cfg_.laser_power, cfg_.gain);
    //   }
  }

  initialized_.store(true);
  return true;
}

bool StubMetroXDriver::start(FrameCallback cb, std::string & err) {
  if (!initialized_.load()) {
    err = "StubMetroXDriver::initialize() must be called before start()";
    return false;
  }
  if (running_.load()) {
    return true;
  }

  {
    std::lock_guard<std::mutex> lock(cb_mutex_);
    callback_ = std::move(cb);
  }
  seq_ = 0;
  running_.store(true);

  if (cfg_.synthetic_mode) {
    worker_ = std::thread(&StubMetroXDriver::syntheticWorker, this);
  } else {
    // TODO(user): Start your driver's streaming thread / register your callback so each
    // captured frame invokes `pushExternalFrame(std::move(frame))`.
  }
  return true;
}

void StubMetroXDriver::stop() {
  running_.store(false);
  if (worker_.joinable()) {
    worker_.join();
  }
  if (!cfg_.synthetic_mode && initialized_.load()) {
    // TODO(user): Stop your custom driver stream and disable laser/projector emitters cleanly.
  }
}

bool StubMetroXDriver::setExposureGain(int exposure_us, int gain) {
  cfg_.exposure_us = exposure_us;
  cfg_.gain = gain;
  if (!cfg_.synthetic_mode) {
    // TODO(user): Forward exposure_us and gain to your custom driver handle.
  }
  return true;
}

bool StubMetroXDriver::setLaserEnabled(bool enabled, int laser_power) {
  cfg_.laser_power = enabled ? laser_power : 0;
  if (!cfg_.synthetic_mode) {
    // TODO(user): Toggle laser power via your custom driver handle.
  }
  return true;
}

void StubMetroXDriver::pushExternalFrame(MetroXFrame && frame) {
  if (!running_.load()) {
    return;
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

void StubMetroXDriver::syntheticWorker() {
  const double fps = std::max(1.0, std::min(60.0, cfg_.target_fps));
  const auto period = std::chrono::microseconds(static_cast<int64_t>(1e6 / fps));
  auto next_tick = std::chrono::steady_clock::now();

  while (running_.load()) {
    MetroXFrame frame = generateSyntheticFrame(cfg_, seq_++, nowRealNs());
    pushExternalFrame(std::move(frame));
    next_tick += period;
    std::this_thread::sleep_until(next_tick);
  }
}

MetroXFrame StubMetroXDriver::generateSyntheticFrame(
  const DriverConfig & cfg,
  uint64_t sequence,
  int64_t timestamp_ns)
{
  const int w = std::max(64, cfg.width);
  const int h = std::max(64, cfg.height);
  const double s = static_cast<double>(w) / 800.0;

  MetroXFrame frame;
  frame.sequence = sequence;
  frame.timestamp_ns = (timestamp_ns > 0) ? timestamp_ns : nowRealNs();
  frame.is_full_field = (cfg.mode == ScanMode::FULL_FIELD);

  double fx = 1043.8 * s;
  double fy = 1043.8 * s;
  double cx = 0.5 * w;
  double cy = 0.5 * h;
  if (cfg.calibration.stereo.width > 0) {
    cfg.calibration.stereo.rectifiedIntrinsics(w, h, fx, fy, cx, cy);
  }

  // Smooth object pose modulation so SLAM/ICP odometry sees gentle turntable/handheld motion
  const double phase = 0.08 * static_cast<double>(sequence);
  const double shift_x_m = 0.012 * std::sin(phase);
  const double shift_y_m = 0.006 * std::cos(phase * 0.7);
  const double yaw = 0.15 * std::sin(phase * 0.5);
  const double cyaw = std::cos(yaw);
  const double syaw = std::sin(yaw);

  auto surfaceDepthAt = [&](double xm, double ym, double & z_out) -> bool {
    const double dx = xm - shift_x_m;
    const double dy = ym - shift_y_m;
    const double xr = dx * cyaw + dy * syaw * 0.35;
    const double yr = dy;
    const double r2 = (xr * xr) / (0.070 * 0.070) + (yr * yr) / (0.085 * 0.085);
    if (r2 > 1.0) {
      return false;
    }
    // Textured dome + asymmetric sinusoidal ridge for crisp ICP / RGB-D constraints
    z_out = 0.320 - 0.042 * std::sqrt(std::max(0.0, 1.0 - r2)) -
            0.008 * std::sin(xr * 95.0) * std::cos(yr * 75.0);
    return true;
  };

  if (cfg.mode == ScanMode::FULL_FIELD) {
    frame.ir_left = cv::Mat(h, w, CV_8UC1, cv::Scalar(18));
    frame.ir_right = cv::Mat(h, w, CV_8UC1, cv::Scalar(18));
    frame.depth_u16 = cv::Mat(h, w, CV_16UC1, cv::Scalar(0));
    if (cfg.enable_rgb) {
      frame.rgb_bgr = cv::Mat(h, w, CV_8UC3, cv::Scalar(22, 24, 28));
    }

    const double depth_scale = std::max(cfg.calibration.stereo.depth_unit_scale_m, 1e-8);
    const double z_ref = 0.320;
    for (int y = 0; y < h; ++y) {
      const double ym = (static_cast<double>(y) - cy) * z_ref / fy;
      uint16_t * d_row = frame.depth_u16.ptr<uint16_t>(y);
      uint8_t * l_row = frame.ir_left.ptr<uint8_t>(y);
      uint8_t * r_row = frame.ir_right.ptr<uint8_t>(y);
      cv::Vec3b * rgb_row = cfg.enable_rgb ? frame.rgb_bgr.ptr<cv::Vec3b>(y) : nullptr;

      for (int x = 0; x < w; ++x) {
        const double xm = (static_cast<double>(x) - cx) * z_ref / fx;
        double z_m = 0.0;
        if (!surfaceDepthAt(xm, ym, z_m)) {
          continue;
        }
        d_row[x] = static_cast<uint16_t>(std::lround(z_m / depth_scale));

        // High-contrast structured texture so StereoSGBM and RGB-D visual odometry lock easily
        const double tex = 0.5 + 0.5 * std::sin((xm - shift_x_m) * 420.0) * std::cos((ym - shift_y_m) * 420.0);
        const uint8_t lum = static_cast<uint8_t>(std::max(40.0, std::min(245.0, 90.0 + 135.0 * tex)));
        l_row[x] = lum;

        // Place matching pixel in right IR image along epipolar line
        const double disp = disparityFromDepthMeters(cfg.calibration.stereo, w, h, z_m);
        if (cfg.calibration.stereo.isVerticalBaseline()) {
          const int yr_idx = static_cast<int>(std::lround(static_cast<double>(y) - disp));
          if (yr_idx >= 0 && yr_idx < h) {
            frame.ir_right.at<uint8_t>(yr_idx, x) = lum;
          }
        } else {
          const int xr_idx = static_cast<int>(std::lround(static_cast<double>(x) - disp));
          if (xr_idx >= 0 && xr_idx < w) {
            r_row[xr_idx] = lum;
          }
        }

        if (rgb_row != nullptr) {
          const uint8_t b = static_cast<uint8_t>(std::min(255.0, 60.0 + 170.0 * tex));
          const uint8_t g = static_cast<uint8_t>(std::min(255.0, 120.0 + 100.0 * (0.35 - z_m) * 15.0));
          const uint8_t r = static_cast<uint8_t>(std::min(255.0, 210.0 - 110.0 * tex));
          rgb_row[x] = cv::Vec3b(b, g, r);
        }
      }
    }
    return frame;
  }

  // Laser Mode synthetic generation: dark background + illuminated object + 7 parallel / 14 crossed stripes + 6 markers
  frame.ir_left = cv::Mat(h, w, CV_8UC1, cv::Scalar(6));
  frame.ir_right = cv::Mat(h, w, CV_8UC1, cv::Scalar(6));

  const bool vertical = cfg.calibration.stereo.isVerticalBaseline();
  const int x_start = static_cast<int>(std::lround(w * 0.20));
  const int x_end = static_cast<int>(std::lround(w * 0.80));
  const double z_ref = 0.320;

  // Slightly shade the object silhouette
  for (int y = 0; y < h; ++y) {
    const double ym = (static_cast<double>(y) - cy) * z_ref / fy;
    uint8_t * l_row = frame.ir_left.ptr<uint8_t>(y);
    uint8_t * r_row = frame.ir_right.ptr<uint8_t>(y);
    for (int x = 0; x < w; ++x) {
      const double xm = (static_cast<double>(x) - cx) * z_ref / fx;
      double z_m = 0.0;
      if (surfaceDepthAt(xm, ym, z_m)) {
        l_row[x] = 28;
        const double disp = disparityFromDepthMeters(cfg.calibration.stereo, w, h, z_m);
        if (vertical) {
          const int yr_idx = static_cast<int>(std::lround(static_cast<double>(y) - disp));
          if (yr_idx >= 0 && yr_idx < h) {
            frame.ir_right.at<uint8_t>(yr_idx, x) = 28;
          }
        } else {
          const int xr_idx = static_cast<int>(std::lround(static_cast<double>(x) - disp));
          if (xr_idx >= 0 && xr_idx < w) {
            r_row[xr_idx] = 28;
          }
        }
      }
    }
  }

  auto renderStripeFamily = [&](int count, double slope, double base_start, double spacing) {
    for (int k = 0; k < count; ++k) {
      const double v0 = (base_start + k * spacing) * s;
      for (int x = x_start; x <= x_end; ++x) {
        const double xc = static_cast<double>(x) - 0.5 * w;
        const double v_base = v0 + slope * xc;
        const double xm = (static_cast<double>(x) - cx) * z_ref / fx;
        const double ym = (v_base - cy) * z_ref / fy;
        double z_m = 0.345;
        surfaceDepthAt(xm, ym, z_m);
        // Simulate triangulation shift along laser sheet tilt
        const double v_l = v_base + (0.345 - z_m) * 350.0 * s;
        const double disp = disparityFromDepthMeters(cfg.calibration.stereo, w, h, z_m);
        const double v_r = v_l - disp;
        if (vertical) {
          drawGaussianStripePixel(frame.ir_left, x, v_l, 190.0, 0.75 * s, true);
          drawGaussianStripePixel(frame.ir_right, x, v_r, 190.0, 0.75 * s, true);
        }
      }
    }
  };

  if (cfg.synthetic_crossed_laser) {
    // 7 positively sloped + 7 negatively sloped = 14 crossed blue laser lines
    renderStripeFamily(7, +0.28, 175.0, 40.0);
    renderStripeFamily(7, -0.28, 175.0, 40.0);
  } else {
    // 7 parallel blue laser lines
    renderStripeFamily(7, 0.12, 170.0, 42.0);
  }

  // Render 6 circular retro-reflective markers around the turntable perimeter
  struct MarkerObj {
    double x;
    double y;
    double z;
  };
  const std::vector<MarkerObj> markers_3d = {
    {-0.095, -0.055, 0.325},
    { 0.095, -0.055, 0.325},
    {-0.105,  0.005, 0.320},
    { 0.105,  0.005, 0.320},
    {-0.090,  0.065, 0.315},
    { 0.090,  0.065, 0.315},
  };
  const double rad_px = 5.5 * s;
  for (const auto & m : markers_3d) {
    // Apply opposite scene shift so markers rigidly track the synthetic object
    const double mx = m.x + shift_x_m;
    const double my = m.y + shift_y_m;
    const double ul = (mx / m.z) * fx + cx;
    const double vl = (my / m.z) * fy + cy;
    const double disp = disparityFromDepthMeters(cfg.calibration.stereo, w, h, m.z);
    const double ur = vertical ? ul : (ul - disp);
    const double vr = vertical ? (vl - disp) : vl;

    auto paintDisk = [&](cv::Mat & img, double cx_p, double cy_p) {
      const int x0 = std::max(0, static_cast<int>(std::floor(cx_p - rad_px - 1)));
      const int x1 = std::min(w - 1, static_cast<int>(std::ceil(cx_p + rad_px + 1)));
      const int y0 = std::max(0, static_cast<int>(std::floor(cy_p - rad_px - 1)));
      const int y1 = std::min(h - 1, static_cast<int>(std::ceil(cy_p + rad_px + 1)));
      for (int yy = y0; yy <= y1; ++yy) {
        for (int xx = x0; xx <= x1; ++xx) {
          const double d2 = (xx - cx_p) * (xx - cx_p) + (yy - cy_p) * (yy - cy_p);
          if (d2 <= rad_px * rad_px) {
            img.at<uint8_t>(yy, xx) = 235;
          }
        }
      }
    };
    paintDisk(frame.ir_left, ul, vl);
    paintDisk(frame.ir_right, ur, vr);
  }

  return frame;
}

}  // namespace metrox_ros2

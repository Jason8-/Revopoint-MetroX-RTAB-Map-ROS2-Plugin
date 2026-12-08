#include <cmath>
#include <cstring>
#include <filesystem>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "metrox_ros2/calibration.hpp"
#include "metrox_ros2/laser_core.hpp"
#include "metrox_ros2/marker_tracker.hpp"
#include "metrox_ros2/metrox_protocol.hpp"

#ifdef METROX_USE_GTEST
#include <gtest/gtest.h>
#endif

namespace {

using namespace metrox_ros2;

#ifndef METROX_CALIB_DIR
#define METROX_CALIB_DIR "metrox_ros2/config"
#endif

double dispFromZ(const StereoCalibration & s, int w, int h, double z_m) {
  const double z_native = z_m / s.unit_scale_to_m;
  const double scale = s.isVerticalBaseline()
                         ? (static_cast<double>(s.height) / static_cast<double>(h))
                         : (static_cast<double>(s.width) / static_cast<double>(w));
  return ((s.q_matrix[11] / z_native) - s.q_matrix[15]) / (s.q_matrix[14] * scale);
}

void drawStripe(std::vector<uint8_t> & img, int w, int h, int x, double yc, double peak, double sigma, bool zero_flanks) {
  const int yi = static_cast<int>(std::lround(yc));
  if (zero_flanks) {
    if (yi - 2 >= 0 && img[(yi - 2) * w + x] < 50) {
      img[(yi - 2) * w + x] = 0;
    }
    if (yi + 2 < h && img[(yi + 2) * w + x] < 50) {
      img[(yi + 2) * w + x] = 0;
    }
  }
  for (int dy = -2; dy <= 2; ++dy) {
    const int y = yi + dy;
    if (y >= 0 && y < h) {
      const double d = static_cast<double>(y) - yc;
      const double val = static_cast<double>(img[y * w + x]) +
                         peak * std::exp(-0.5 * (d * d) / (sigma * sigma));
      img[y * w + x] = static_cast<uint8_t>(std::max<long>(0, std::min<long>(255, std::lround(val))));
    }
  }
}

void check(bool cond, const std::string & msg) {
  if (!cond) {
    throw std::runtime_error("Assertion failed: " + msg);
  }
}

void testProtocolBuildersAndParsers() {
  const auto freq_pkt = buildFileReadPacket("/data/camparam/camparam.yaml");
  check(freq_pkt.size() == kHidPacketSize, "file read packet size");
  check(freq_pkt[0] == 'Z' && freq_pkt[1] == 'Z' && freq_pkt[2] == 'Z' && freq_pkt[3] == 'Z', "HID magic");
  check(freq_pkt[4] == 0x00 && freq_pkt[5] == 0x05, "CMD_FILE_READ");
  check(freq_pkt[40] == 0x00 && freq_pkt[41] == 0x01, "file read tag");
  check(std::string(reinterpret_cast<const char *>(freq_pkt.data() + 44)) == "/data/camparam/camparam.yaml", "file read path");

  const std::string cmd = "echo s 0xb05 1 > /dev/rk_preisp";
  const auto spkt = buildShellPacket(cmd);
  check(spkt[4] == 0x01 && spkt[5] == 0x01 && spkt[6] == 0x00 && spkt[7] == 0x10, "CMD_SHELL header");
  const uint32_t slen = static_cast<uint32_t>(spkt[40]) |
                        (static_cast<uint32_t>(spkt[41]) << 8) |
                        (static_cast<uint32_t>(spkt[42]) << 16) |
                        (static_cast<uint32_t>(spkt[43]) << 24);
  check(slen == cmd.size() + 1, "shell length prefix");
  check(std::string(reinterpret_cast<const char *>(spkt.data() + 44)) == cmd, "shell body");

  const auto ipkt = buildImuPacket("imu&get_IMUStatus");
  check(ipkt[4] == 0x04 && ipkt[5] == 0x01, "CMD_IMU header");
  check(std::string(reinterpret_cast<const char *>(ipkt.data() + 40)) == "imu&get_IMUStatus", "IMU body");

  // Parse file read header OK and ERR
  HidPacket resp{};
  resp[0] = 'Z'; resp[1] = 'Z'; resp[2] = 'Z'; resp[3] = 'Z';
  resp[4] = 0x00; resp[5] = 0x05; resp[6] = kCmdFileReadOk;
  resp[40] = 0xD2; resp[41] = 0x04;  // 1234
  std::memcpy(resp.data() + 44, "hello", 5);
  FileReadHeader hdr;
  std::string err;
  check(parseFileReadHeader(resp.data(), resp.size(), hdr, err), "parseFileReadHeader ok");
  check(hdr.status == kCmdFileReadOk && hdr.total_len == 1234, "parsed total_len == 1234");
  check(hdr.initial_chunk.size() == kHidPacketSize - 44 && hdr.initial_chunk[0] == 'h', "initial chunk");

  resp[6] = kCmdFileReadErr;
  check(parseFileReadHeader(resp.data(), resp.size(), hdr, err), "parseFileReadHeader err status");
  check(hdr.status == kCmdFileReadErr && hdr.total_len == 0 && hdr.initial_chunk.empty(), "err clears payload");

  check(preispCmd(0xB05, {"1"}) == "echo s 0xb05 1 > /dev/rk_preisp", "preispCmd");
  const auto ff_cmds = buildFullFieldCommands(800, 600, 7000, 3, true);
  check(ff_cmds.size() == 27, "full-field command sequence length");
  const auto l_cmds = buildLaserCommands(1600, 1200, 1100, -1, 255, 4, true, true);
  check(l_cmds.size() == 19, "laser command sequence length");
}

void testCalibrationYamlAndRealFactoryFiles() {
  const std::string template_yaml = std::string(METROX_CALIB_DIR) + "/metrox_calibration.yaml";
  MetroXCalibration cal;
  std::string err;
  check(loadCalibrationFromYamlFile(template_yaml, cal, err), "load template calibration: " + err);
  check(cal.stereo.width == 1600 && cal.stereo.height == 1200, "calib image size");
  check(std::abs(cal.stereo.unit_scale_to_m - 0.001) < 1e-9, "unit scale mm -> m");
  check(cal.stereo.isVerticalBaseline(), "vertical baseline detected");
  check(cal.stereo.frames_pre_rectified, "frames_pre_rectified true");
  check(cal.rgb.valid, "inline RGB calibration parsed");

  // Verify zero-disparity Q behavior: Z(disp=0) ~ 0.320095 m across 800x600 and 1600x1200
  double x1 = 0, y1 = 0, z1 = 0;
  double x2 = 0, y2 = 0, z2 = 0;
  check(cal.stereo.triangulateQ(400.0, 300.0, 0.0, 800, 600, x1, y1, z1), "triangulateQ 800x600 disp=0");
  check(cal.stereo.triangulateQ(800.0, 600.0, 0.0, 1600, 1200, x2, y2, z2), "triangulateQ 1600x1200 disp=0");
  check(std::abs(z1 - 0.320095) < 0.0002, "Z at disp=0 matches 0.3201 m");
  check(std::abs(x1 - x2) < 1e-9 && std::abs(y1 - y2) < 1e-9 && std::abs(z1 - z2) < 1e-9, "800 vs 1600 consistency");

  // Verify intrinsics projection matches Q triangulation exactly
  double xm = 0, ym = 0, zm = 0;
  check(cal.stereo.triangulateQ(320.0, 210.0, 25.0, 800, 600, xm, ym, zm), "triangulateQ off-center");
  double fx = 0, fy = 0, cx = 0, cy = 0;
  cal.stereo.rectifiedIntrinsics(800, 600, fx, fy, cx, cy);
  check(std::abs((320.0 - cx) * zm / fx - xm) < 1e-6, "rectified fx/cx matches Q");
  check(std::abs((210.0 - cy) * zm / fy - ym) < 1e-6, "rectified fy/cy matches Q");

  const auto [d_lo, d_hi] = cal.stereo.disparityBounds(800, 600, 0.15, 0.52);
  check(d_lo < 0.0 && d_hi > 0.0, "disparity bounds span negative and positive");

  // Also test real factory camparam.yaml + .bin files if present in sibling repo
  const std::string real_camparam = "/workspaces/Revopoint_MetroX_Linux/live_calib/camparam.yaml";
  if (std::filesystem::exists(real_camparam)) {
    MetroXCalibration real_cal;
    check(loadCalibrationFromYamlFile(real_camparam, real_cal, err), "load real live_calib/camparam.yaml: " + err);
    check(real_cal.stereo.device_id == "D24B37555H6K10L18", "real device ID");
    check(real_cal.rgb.valid, "auto-loaded LC_RT.bin/Prgb.bin/Distort.bin");
    check(std::abs(real_cal.rgb.t_left_to_rgb[1] - 36.2744) < 0.01, "real LC_RT Ty");
  }

  // Verify rigid transform inversion + quaternion roundtrip
  const Mat3x3 r_in = {0.999978, 0.005979, 0.002748, -0.006233, 0.994549, 0.104086, -0.002110, -0.104101, 0.994565};
  const Vec3 t_in = {0.000376, 0.036274, -0.006860};
  Mat3x3 r_inv{};
  Vec3 t_inv{};
  invertRigidTransform(r_in, t_in, r_inv, t_inv);
  const Vec3 t_rt = mat3MulVec(r_in, t_inv);
  check(std::abs(t_rt[0] + t_in[0]) < 1e-5 && std::abs(t_rt[1] + t_in[1]) < 1e-5, "inverse transform identity");
  double qx = 0, qy = 0, qz = 0, qw = 0;
  rotationMatrixToQuaternion(r_inv, qx, qy, qz, qw);
  const double qnorm = std::sqrt(qx * qx + qy * qy + qz * qz + qw * qw);
  check(std::abs(qnorm - 1.0) < 1e-9, "unit quaternion");

  // Horizontal baseline YAML in meters
  const std::string horiz_yaml = R"(
image_width: 640
image_height: 480
calibration_units: "m"
frames_pre_rectified: false
camera_matrix_left: [500.0, 0.0, 320.0, 0.0, 500.0, 240.0, 0.0, 0.0, 1.0]
camera_matrix_right: [500.0, 0.0, 320.0, 0.0, 500.0, 240.0, 0.0, 0.0, 1.0]
R: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
T: [0.12, 0.0, 0.0]
Q: [1.0, 0.0, 0.0, -320.0, 0.0, 1.0, 0.0, -240.0, 0.0, 0.0, 0.0, 500.0, 0.0, 0.0, 8.33333333, 0.0]
)";
  MetroXCalibration hcal;
  check(loadCalibrationFromYamlString(horiz_yaml, hcal, err), "load horizontal YAML: " + err);
  check(!hcal.stereo.isVerticalBaseline(), "horizontal baseline detected");
  check(!hcal.stereo.frames_pre_rectified, "frames_pre_rectified false");
  double hxm = 0, hym = 0, hzm = 0;
  check(hcal.stereo.triangulateQ(320.0, 240.0, 60.0, 640, 480, hxm, hym, hzm), "horiz triangulateQ");
  check(std::abs(hzm - 1.0) < 1e-4, "horiz Z == 1.0 m at disp=60");
}

void testLaserPeakExtractionZeroFlankAndSteger() {
  const int w = 800, h = 600;
  std::vector<uint8_t> img(w * h, 3);
  for (int y = 180; y < 380; ++y) {
    for (int x = 170; x < 440; ++x) {
      img[y * w + x] = 45;
    }
  }
  std::vector<double> gt_y(w, -1.0);
  for (int x = 180; x <= 420; ++x) {
    const double yc = 240.0 + 0.35 * (x - 180);
    gt_y[x] = yc;
    drawStripe(img, w, h, x, yc, 160.0, 0.60, true);
  }
  // Mask out columns 290..310 as simulated marker mask
  std::vector<uint8_t> mask(w * h, 0);
  for (int y = 250; y <= 310; ++y) {
    for (int x = 290; x <= 310; ++x) {
      mask[y * w + x] = 255;
    }
  }

  for (auto method : {LaserCenterlineMethod::ZERO_FLANK_CENTROID, LaserCenterlineMethod::STEGER}) {
    LaserCoreConfig cfg;
    cfg.centerline_method = method;
    cfg.threshold = 20.0;
    cfg.steger_sigma = 1.0;
    cfg.steger_hessian_thresh = 2.0;
    const auto peaks = extractLaserPeaks(img.data(), w, h, w, mask.data(), w, cfg, true);

    double max_err = 0.0;
    int checked = 0;
    for (const auto & p : peaks) {
      if (p.scanline >= 290 && p.scanline <= 310) {
        throw std::runtime_error("Masked marker region leaked into extracted laser peaks");
      }
      if (p.scanline >= 195 && p.scanline <= 405) {
        const double err = std::abs(static_cast<double>(p.pos_sub) - gt_y[p.scanline]);
        max_err = std::max(max_err, err);
        ++checked;
      }
    }
    check(checked >= 170, "sufficient extracted laser peaks");
    check(max_err < 0.15, "sub-pixel laser peak error < 0.15 px (got " + std::to_string(max_err) + ")");
  }
}

void testLaserCurveLinkingParallelAndCrossed14Lines() {
  MetroXCalibration cal;
  std::string err;
  check(loadCalibrationFromYamlFile(std::string(METROX_CALIB_DIR) + "/metrox_calibration.yaml", cal, err), err);

  const int w = 800, h = 600;
  for (bool crossed : {false, true}) {
    std::vector<uint8_t> img_l(w * h, 4), img_r(w * h, 4);
    const double true_z_m = 0.305;
    const double disp = dispFromZ(cal.stereo, w, h, true_z_m);

    for (int k = 0; k < 7; ++k) {
      const double y0 = 150.0 + k * 45.0;
      for (int x = 160; x <= 640; ++x) {
        const double yl = y0 + 0.18 * (x - 400);
        const double yr = yl - disp;
        drawStripe(img_l, w, h, x, yl, 180.0, 0.70, true);
        drawStripe(img_r, w, h, x, yr, 180.0, 0.70, true);
      }
      if (crossed) {
        for (int x = 160; x <= 640; ++x) {
          const double yl = y0 - 0.18 * (x - 400);
          const double yr = yl - disp;
          drawStripe(img_l, w, h, x, yl, 180.0, 0.70, true);
          drawStripe(img_r, w, h, x, yr, 180.0, 0.70, true);
        }
      }
    }

    LaserCoreConfig cfg;
    cfg.min_depth_m = 0.12;
    cfg.max_depth_m = 0.55;
    const auto peaks_l = extractLaserPeaks(img_l.data(), w, h, w, nullptr, 0, cfg, true);
    const auto peaks_r = extractLaserPeaks(img_r.data(), w, h, w, nullptr, 0, cfg, true);
    const auto curves_l = linkPeaksIntoCurves(peaks_l, w, cfg);
    const auto curves_r = linkPeaksIntoCurves(peaks_r, w, cfg);
    const auto pts = matchLaserCurves1to1(curves_l, curves_r, cal.stereo, w, h, cfg);

    const size_t min_expected = crossed ? 4200u : 2500u;
    check(pts.size() >= min_expected, "matched 3D laser points count (" + std::to_string(pts.size()) + ")");

    double sum_abs_err = 0.0;
    for (const auto & p : pts) {
      sum_abs_err += std::abs(static_cast<double>(p.z) - true_z_m);
    }
    const double mean_err_m = sum_abs_err / static_cast<double>(pts.size());
    check(mean_err_m < 0.00025, "mean 3D Z reconstruction error < 0.25 mm (got " + std::to_string(mean_err_m * 1000.0) + " mm)");

    if (!crossed) {
      const auto dp_pts = matchLaserPeaksEpipolarDP(peaks_l, peaks_r, cal.stereo, w, h, cfg);
      check(dp_pts.size() >= 2500u, "DP matched 3D laser points count");
      double dp_err = 0.0;
      for (const auto & p : dp_pts) {
        dp_err += std::abs(static_cast<double>(p.z) - true_z_m);
      }
      dp_err /= static_cast<double>(dp_pts.size());
      check(dp_err < 0.00025, "DP mean Z error < 0.25 mm");
    }
  }
}

void testMarkerMatchingAndTrackerSe3() {
  MetroXCalibration cal;
  std::string err;
  check(loadCalibrationFromYamlFile(std::string(METROX_CALIB_DIR) + "/metrox_calibration.yaml", cal, err), err);

  const std::vector<Point3D> ref_markers = {
    {-0.060, -0.045, 0.300},
    { 0.055, -0.040, 0.305},
    {-0.050,  0.045, 0.315},
    { 0.060,  0.050, 0.295},
    { 0.000, -0.075, 0.320},
    { 0.010,  0.075, 0.310},
  };

  // Verify stereo marker triangulation
  double fx = 0, fy = 0, cx = 0, cy = 0;
  cal.stereo.rectifiedIntrinsics(800, 600, fx, fy, cx, cy);
  std::vector<Marker2D> ml, mr;
  for (const auto & p : ref_markers) {
    const float ul = static_cast<float>(p.x * fx / p.z + cx);
    const float vl = static_cast<float>(p.y * fy / p.z + cy);
    const double disp = dispFromZ(cal.stereo, 800, 600, p.z);
    ml.push_back({ul, vl, 80.0f});
    mr.push_back({ul, static_cast<float>(vl - disp), 80.0f});
  }
  const auto tri_markers = matchStereoMarkers(ml, mr, cal.stereo, 800, 600, 0.12, 0.55);
  check(tri_markers.size() == ref_markers.size(), "all 6 stereo markers matched");

  // Apply known rigid SE(3) motion + shuffle + 1 outlier, test MarkerTracker & RANSAC
  const double th = 0.32;  // ~18.3 deg
  const Mat3x3 r_true = {
    std::cos(th), -std::sin(th), 0.0,
    std::sin(th),  std::cos(th), 0.0,
    0.0,           0.0,          1.0
  };
  const Vec3 t_true = {0.012, -0.008, 0.005};
  Mat3x3 r_inv{};
  Vec3 t_inv{};
  invertRigidTransform(r_true, t_true, r_inv, t_inv);

  std::vector<Point3D> frame1_markers;
  for (size_t idx : {3, 0, 5, 1, 4, 2}) {
    const auto & p = ref_markers[idx];
    frame1_markers.push_back({
      r_inv[0] * p.x + r_inv[1] * p.y + r_inv[2] * p.z + t_inv[0],
      r_inv[3] * p.x + r_inv[4] * p.y + r_inv[5] * p.z + t_inv[1],
      r_inv[6] * p.x + r_inv[7] * p.y + r_inv[8] * p.z + t_inv[2],
    });
  }
  // Add one 3D outlier
  frame1_markers.push_back({0.25, -0.22, 0.45});

  MarkerTracker tracker;
  Mat3x3 r_est{};
  Vec3 t_est{};
  int inl = 0;
  double rmse = 0.0;
  check(tracker.update(ref_markers, r_est, t_est, inl, rmse), "marker tracker init");
  check(tracker.update(frame1_markers, r_est, t_est, inl, rmse), "marker tracker update");
  check(inl == 6, "6 marker inliers recovered despite outlier");
  check(rmse < 1e-4, "marker SE(3) RMSE < 0.1 mm");
  check(rotationStepDegrees(r_est, r_true) < 0.1, "recovered rotation matches ground truth");
  check(std::abs(t_est[0] - t_true[0]) < 1e-4 &&
        std::abs(t_est[1] - t_true[1]) < 1e-4 &&
        std::abs(t_est[2] - t_true[2]) < 1e-4, "recovered translation matches ground truth");

  // Also test rank-2 strictly coplanar marker Kabsch alignment
  std::vector<Point3D> planar_src = {
    {-0.05, -0.04, 0.30},
    { 0.05, -0.04, 0.30},
    { 0.04,  0.05, 0.30},
    {-0.04,  0.04, 0.30},
  };
  std::vector<Point3D> planar_dst;
  for (const auto & p : planar_src) {
    planar_dst.push_back({
      r_true[0] * p.x + r_true[1] * p.y + r_true[2] * p.z + t_true[0],
      r_true[3] * p.x + r_true[4] * p.y + r_true[5] * p.z + t_true[1],
      r_true[6] * p.x + r_true[7] * p.y + r_true[8] * p.z + t_true[2],
    });
  }
  Mat3x3 r_pl{};
  Vec3 t_pl{};
  check(kabschRigidTransform(planar_src, planar_dst, r_pl, t_pl), "coplanar Kabsch succeeds");
  check(rotationStepDegrees(r_pl, r_true) < 0.05, "coplanar Kabsch rotation accurate");
}

void testFullFieldDepthCleaningAndRgbRegistration() {
  const int w = 60, h = 60;
  std::vector<uint16_t> d(w * h, 0);
  for (int y = 15; y < 45; ++y) {
    for (int x = 15; x < 45; ++x) {
      d[y * w + x] = 30000;  // 0.30 m
    }
  }
  // Flying edge discontinuity (+120 mm)
  for (int x = 15; x < 45; ++x) {
    d[15 * w + x] = 42000;
  }
  // Out-of-range + isolated speckle
  d[5 * w + 5] = 5000;
  d[52 * w + 52] = 28000;
  d[52 * w + 53] = 28000;

  const auto cleaned = cleanFullFieldDepthU16(d.data(), w, h, 1e-5, 0.12, 0.55, 0.0035);
  for (int x = 15; x < 45; ++x) {
    check(cleaned[15 * w + x] == 0, "flying edge stripped");
  }
  check(cleaned[5 * w + 5] == 0, "out-of-range stripped");
  check(cleaned[52 * w + 52] == 0, "speckle stripped");
  check(cleaned[25 * w + 25] >= 29900 && cleaned[25 * w + 25] <= 30100, "interior preserved");

  // Z-buffer registration test: shift depth frame by tx = +0.02 m -> shifted in RGB
  std::vector<float> z_in(40 * 40, 0.0f);
  for (int y = 10; y < 30; ++y) {
    for (int x = 10; x < 30; ++x) {
      z_in[y * 40 + x] = 0.40f;
    }
  }
  const Mat3x3 r_id{1, 0, 0, 0, 1, 0, 0, 0, 1};
  const Vec3 t_shift{0.02, 0.0, 0.0};  // +20 mm at Z=0.4 m with f=400 -> +20 px right
  std::vector<float> z_reg;
  registerDepthToRgb(z_in.data(), 40, 40, 400.0, 400.0, 20.0, 20.0, r_id, t_shift, 60, 40, 400.0, 400.0, 20.0, 20.0, 0, z_reg);
  check(std::abs(z_reg[20 * 60 + 40] - 0.40f) < 1e-4f, "depth pixel reprojected with extrinsic shift");
  check(z_reg[20 * 60 + 15] == 0.0f, "original unshifted spot empty");
}

}  // namespace

#ifdef METROX_USE_GTEST

TEST(MetroxCore, ProtocolBuildersAndParsers) { testProtocolBuildersAndParsers(); }
TEST(MetroxCore, CalibrationYamlAndRealFactoryFiles) { testCalibrationYamlAndRealFactoryFiles(); }
TEST(MetroxCore, LaserPeakExtractionZeroFlankAndSteger) { testLaserPeakExtractionZeroFlankAndSteger(); }
TEST(MetroxCore, LaserCurveLinkingParallelAndCrossed14Lines) { testLaserCurveLinkingParallelAndCrossed14Lines(); }
TEST(MetroxCore, MarkerMatchingAndTrackerSe3) { testMarkerMatchingAndTrackerSe3(); }
TEST(MetroxCore, FullFieldDepthCleaningAndRgbRegistration) { testFullFieldDepthCleaningAndRgbRegistration(); }

int main(int argc, char ** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}

#else

int main() {
  struct TestCase {
    const char * name;
    void (*fn)();
  };
  const std::vector<TestCase> cases = {
    {"ProtocolBuildersAndParsers", testProtocolBuildersAndParsers},
    {"CalibrationYamlAndRealFactoryFiles", testCalibrationYamlAndRealFactoryFiles},
    {"LaserPeakExtractionZeroFlankAndSteger", testLaserPeakExtractionZeroFlankAndSteger},
    {"LaserCurveLinkingParallelAndCrossed14Lines", testLaserCurveLinkingParallelAndCrossed14Lines},
    {"MarkerMatchingAndTrackerSe3", testMarkerMatchingAndTrackerSe3},
    {"FullFieldDepthCleaningAndRgbRegistration", testFullFieldDepthCleaningAndRgbRegistration},
  };

  int failed = 0;
  for (const auto & tc : cases) {
    try {
      tc.fn();
      std::cout << "[PASS] " << tc.name << '\n';
    } catch (const std::exception & exc) {
      std::cerr << "[FAIL] " << tc.name << ": " << exc.what() << '\n';
      ++failed;
    }
  }
  std::cout << (cases.size() - failed) << "/" << cases.size() << " core tests passed.\n";
  return failed == 0 ? 0 : 1;
}

#endif

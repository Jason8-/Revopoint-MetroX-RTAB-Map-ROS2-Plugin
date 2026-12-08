#include "metrox_ros2/laser_triangulation_pipeline.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

namespace metrox_ros2 {

namespace {

cv::Mat mat3ToCv64(const Mat3x3 & m) {
  cv::Mat out(3, 3, CV_64F);
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      out.at<double>(r, c) = m[r * 3 + c];
    }
  }
  return out;
}

cv::Mat mat3x4ToCv64(const Mat3x4 & m) {
  cv::Mat out(3, 4, CV_64F);
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 4; ++c) {
      out.at<double>(r, c) = m[r * 4 + c];
    }
  }
  return out;
}

cv::Mat vecToCvCol64(const std::vector<double> & v) {
  cv::Mat out(static_cast<int>(v.size()), 1, CV_64F);
  for (size_t i = 0; i < v.size(); ++i) {
    out.at<double>(static_cast<int>(i), 0) = v[i];
  }
  return out;
}

Mat3x3 cvToMat3(const cv::Mat & m) {
  Mat3x3 out{};
  cv::Mat f64;
  m.convertTo(f64, CV_64F);
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      out[r * 3 + c] = f64.at<double>(r, c);
    }
  }
  return out;
}

double sampleBgMedian4x4(const cv::Mat & img) {
  std::vector<uint8_t> samples;
  samples.reserve(static_cast<size_t>((img.rows / 4 + 1) * (img.cols / 4 + 1)));
  for (int y = 0; y < img.rows; y += 4) {
    const uint8_t * row = img.ptr<uint8_t>(y);
    for (int x = 0; x < img.cols; x += 4) {
      samples.push_back(row[x]);
    }
  }
  if (samples.empty()) {
    return 0.0;
  }
  const size_t mid = samples.size() / 2;
  std::nth_element(samples.begin(), samples.begin() + static_cast<std::ptrdiff_t>(mid), samples.end());
  return static_cast<double>(samples[mid]);
}

}  // namespace

bool LaserTriangulationPipeline::initialize(
  const MetroXCalibration & calib,
  const Config & cfg,
  std::string & err)
{
  if (cfg.width <= 0 || cfg.height <= 0) {
    err = "LaserTriangulationPipeline width/height must be positive";
    return false;
  }
  calib_ = calib;
  cfg_ = cfg;
  active_calib_ = calib_.stereo;

  const double sx = static_cast<double>(cfg_.width) / static_cast<double>(std::max(calib_.stereo.width, 1));
  const double sy = static_cast<double>(cfg_.height) / static_cast<double>(std::max(calib_.stereo.height, 1));

  cv::Mat k_l = mat3ToCv64(calib_.stereo.camera_matrix_l);
  cv::Mat k_r = mat3ToCv64(calib_.stereo.camera_matrix_r);
  k_l.at<double>(0, 0) *= sx;
  k_l.at<double>(0, 2) *= sx;
  k_l.at<double>(1, 1) *= sy;
  k_l.at<double>(1, 2) *= sy;
  k_r.at<double>(0, 0) *= sx;
  k_r.at<double>(0, 2) *= sx;
  k_r.at<double>(1, 1) *= sy;
  k_r.at<double>(1, 2) *= sy;

  cv::Mat d_l = vecToCvCol64(calib_.stereo.dist_coeff_l);
  cv::Mat d_r = vecToCvCol64(calib_.stereo.dist_coeff_r);
  cv::Mat r_st = mat3ToCv64(calib_.stereo.stereo_rotation);
  cv::Mat t_st = (cv::Mat_<double>(3, 1) <<
    calib_.stereo.stereo_translation[0],
    calib_.stereo.stereo_translation[1],
    calib_.stereo.stereo_translation[2]);

  cv::Mat r1, r2, p1, p2, q_rect;
  cv::stereoRectify(
    k_l, d_l, k_r, d_r,
    cv::Size(cfg_.width, cfg_.height),
    r_st, t_st,
    r1, r2, p1, p2, q_rect,
    cv::CALIB_ZERO_DISPARITY, 1.0);

  cv::initUndistortRectifyMap(
    k_l, d_l, r1, p1, cv::Size(cfg_.width, cfg_.height), CV_16SC2, map1_l_, map2_l_);
  cv::initUndistortRectifyMap(
    k_r, d_r, r2, p2, cv::Size(cfg_.width, cfg_.height), CV_16SC2, map1_r_, map2_r_);

  r1_ = calib_.stereo.has_r1_r2 ? calib_.stereo.r1 : cvToMat3(r1);

  if (calib_.stereo.frames_pre_rectified && calib_.stereo.has_p1_p2) {
    p1_scaled_ = mat3x4ToCv64(calib_.stereo.p_l);
    p2_scaled_ = mat3x4ToCv64(calib_.stereo.p_r);
    for (int c = 0; c < 4; ++c) {
      p1_scaled_.at<double>(0, c) *= sx;
      p1_scaled_.at<double>(1, c) *= sy;
      p2_scaled_.at<double>(0, c) *= sx;
      p2_scaled_.at<double>(1, c) *= sy;
    }
  } else {
    p1_scaled_ = p1.clone();
    p2_scaled_ = p2.clone();
    if (!calib_.stereo.frames_pre_rectified || !calib_.stereo.has_q) {
      active_calib_.width = cfg_.width;
      active_calib_.height = cfg_.height;
      active_calib_.has_q = true;
      cv::Mat q64;
      q_rect.convertTo(q64, CV_64F);
      for (int i = 0; i < 16; ++i) {
        active_calib_.q_matrix[i] = q64.at<double>(i / 4, i % 4);
      }
      active_calib_.has_p1_p2 = true;
      for (int i = 0; i < 12; ++i) {
        active_calib_.p_l[i] = p1.at<double>(i / 4, i % 4);
        active_calib_.p_r[i] = p2.at<double>(i / 4, i % 4);
      }
    }
  }

  initialized_ = true;
  return true;
}

void LaserTriangulationPipeline::detectMarkersAndMask(
  const cv::Mat & img_u8,
  std::vector<Marker2D> & markers_out,
  cv::Mat & exclude_mask_out)
{
  markers_out.clear();
  if (img_u8.empty() || img_u8.type() != CV_8UC1) {
    exclude_mask_out.release();
    return;
  }

  const int h = img_u8.rows;
  const int w = img_u8.cols;
  const double s = static_cast<double>(w) / 800.0;
  const double med_bg = (s >= 1.5) ? sampleBgMedian4x4(img_u8) : 0.0;

  // 1. Broad connected-components mask suppressing bright & grazing markers from laser ridges
  const int b_mask_thr = (s >= 1.5) ? std::max(45, static_cast<int>(med_bg + 30.0)) : 25;
  cv::Mat b_mask;
  cv::threshold(img_u8, b_mask, b_mask_thr - 1, 255, cv::THRESH_BINARY);

  cv::Mat lab_m, stats_m, cent_m;
  const int nm = cv::connectedComponentsWithStats(b_mask, lab_m, stats_m, cent_m, 8, CV_32S);
  cv::Mat raw_mask(h, w, CV_8UC1, cv::Scalar(0));
  if (nm > 1) {
    const int min_dim_m = std::max(3, static_cast<int>(3.0 * s));
    const int max_dim_m = std::max(10, static_cast<int>((s >= 1.5 ? 45.0 : 42.0) * s));
    const int min_area_m = std::max(8, static_cast<int>(8.0 * s * s));

    for (int idx = 1; idx < nm; ++idx) {
      const int x0 = stats_m.at<int>(idx, cv::CC_STAT_LEFT);
      const int y0 = stats_m.at<int>(idx, cv::CC_STAT_TOP);
      const int bw = stats_m.at<int>(idx, cv::CC_STAT_WIDTH);
      const int bh = stats_m.at<int>(idx, cv::CC_STAT_HEIGHT);
      const int area = stats_m.at<int>(idx, cv::CC_STAT_AREA);
      const double asp = static_cast<double>(bw) / std::max(bh, 1);
      const double fill = static_cast<double>(area) / std::max(bw * bh, 1);

      if (bw >= min_dim_m && bw <= max_dim_m &&
          bh >= min_dim_m && bh <= max_dim_m &&
          area >= min_area_m &&
          asp >= 0.25 && asp <= 3.5 && fill >= 0.40)
      {
        cv::Mat sub_lab = lab_m(cv::Rect(x0, y0, bw, bh));
        cv::Mat sub_dst = raw_mask(cv::Rect(x0, y0, bw, bh));
        sub_dst.setTo(255, sub_lab == idx);
      }
    }
  }
  const int k_dil = std::max(3, static_cast<int>(std::lround(7.0 * s)) | 1);
  cv::dilate(raw_mask, exclude_mask_out, cv::Mat::ones(k_dil, 1, CV_8UC1));
  cv::dilate(exclude_mask_out, exclude_mask_out, cv::Mat::ones(1, k_dil, CV_8UC1));

  // 2. Strict morphological opening to strip intersecting 1-4px laser lines before centroiding
  int bin_thr = 35;
  int peak_thr = 65;
  int min_dim = std::max(4, static_cast<int>(4.0 * s));
  int max_dim = std::max(12, static_cast<int>(60.0 * s));
  int min_area = std::max(14, static_cast<int>(14.0 * s * s));
  double min_fill = 0.42;
  double asp_lo = 0.25, asp_hi = 4.0;
  cv::Mat kern;

  if (s >= 1.5) {
    bin_thr = std::max(55, std::min(110, static_cast<int>(med_bg + 40.0)));
    peak_thr = std::max(100, std::min(180, static_cast<int>(med_bg + 85.0)));
    min_dim = std::max(8, static_cast<int>(4.5 * s));
    max_dim = std::max(12, static_cast<int>(75.0 * s));
    min_area = std::max(90, static_cast<int>(25.0 * s * s));
    min_fill = 0.45;
    asp_lo = 0.30;
    asp_hi = 3.3;
    kern = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(9, 9));
  } else {
    kern = cv::Mat::ones(3, 3, CV_8UC1);
  }

  cv::Mat binary, opened;
  cv::threshold(img_u8, binary, bin_thr - 1, 255, cv::THRESH_BINARY);
  cv::morphologyEx(binary, opened, cv::MORPH_OPEN, kern);

  cv::Mat labels, stats, centroids;
  const int n_lab = cv::connectedComponentsWithStats(opened, labels, stats, centroids, 8, CV_32S);
  if (n_lab <= 1) {
    return;
  }

  const double bg_ref = (s >= 1.5) ? med_bg : sampleBgMedian4x4(img_u8);
  for (int idx = 1; idx < n_lab; ++idx) {
    const int x0 = stats.at<int>(idx, cv::CC_STAT_LEFT);
    const int y0 = stats.at<int>(idx, cv::CC_STAT_TOP);
    const int bw = stats.at<int>(idx, cv::CC_STAT_WIDTH);
    const int bh = stats.at<int>(idx, cv::CC_STAT_HEIGHT);
    const int area = stats.at<int>(idx, cv::CC_STAT_AREA);
    const double asp = static_cast<double>(bw) / std::max(bh, 1);
    const double fill = static_cast<double>(area) / std::max(bw * bh, 1);

    if (bw < min_dim || bw > max_dim || bh < min_dim || bh > max_dim ||
        area < min_area || asp < asp_lo || asp > asp_hi || fill < min_fill)
    {
      continue;
    }

    int max_px = 0;
    double wsum = 0.0, xsum = 0.0, ysum = 0.0;
    for (int dy = 0; dy < bh; ++dy) {
      const int * lrow = labels.ptr<int>(y0 + dy);
      const uint8_t * irow = img_u8.ptr<uint8_t>(y0 + dy);
      for (int dx = 0; dx < bw; ++dx) {
        if (lrow[x0 + dx] == idx) {
          const int val = irow[x0 + dx];
          max_px = std::max(max_px, val);
          // Clamp background-subtracted weights so saturated laser intersections don't pull centroids
          const double wt = std::max(1.0, std::min(30.0, static_cast<double>(val) - bg_ref));
          wsum += wt;
          xsum += wt * static_cast<double>(x0 + dx);
          ysum += wt * static_cast<double>(y0 + dy);
        }
      }
    }

    if (max_px < peak_thr || wsum <= 0.0) {
      continue;
    }

    const double cx = xsum / wsum;
    const double cy = ysum / wsum;

    if (s >= 1.5) {
      // Dark-surround ring check rejects bright highlights inside illuminated bust surfaces
      const double r_in = std::max(bw, bh) * 0.65 + 2.0;
      const double r_out = r_in + 8.0;
      const double r_in2 = r_in * r_in;
      const double r_out2 = r_out * r_out;
      const int rx0 = std::max(0, static_cast<int>(cx - r_out));
      const int rx1 = std::min(w - 1, static_cast<int>(cx + r_out));
      const int ry0 = std::max(0, static_cast<int>(cy - r_out));
      const int ry1 = std::min(h - 1, static_cast<int>(cy + r_out));
      std::vector<uint8_t> ring_vals;
      for (int yy = ry0; yy <= ry1; ++yy) {
        const uint8_t * irow = img_u8.ptr<uint8_t>(yy);
        for (int xx = rx0; xx <= rx1; ++xx) {
          const double rr = (xx - cx) * (xx - cx) + (yy - cy) * (yy - cy);
          if (rr >= r_in2 && rr <= r_out2) {
            ring_vals.push_back(irow[xx]);
          }
        }
      }
      if (!ring_vals.empty()) {
        const size_t mid = ring_vals.size() / 2;
        std::nth_element(
          ring_vals.begin(), ring_vals.begin() + static_cast<std::ptrdiff_t>(mid), ring_vals.end());
        if (static_cast<double>(ring_vals[mid]) > bg_ref + 30.0) {
          continue;
        }
      }
    }

    markers_out.push_back({static_cast<float>(cx), static_cast<float>(cy), static_cast<float>(area)});
  }
}

std::vector<LaserPoint3D> LaserTriangulationPipeline::triangulateWithCvPoints(
  const std::vector<LaserCurve> & curves_l,
  const std::vector<LaserCurve> & curves_r,
  int w,
  int h) const
{
  const auto matches = matchLaserCurveCorrespondences(
    curves_l, curves_r, active_calib_, w, h, cfg_.laser_cfg);
  std::vector<LaserPoint3D> out;
  if (matches.empty()) {
    return out;
  }

  std::vector<cv::Point2d> pts_l, pts_r;
  pts_l.reserve(matches.size());
  pts_r.reserve(matches.size());
  for (const auto & m : matches) {
    pts_l.emplace_back(m.u_l, m.v_l);
    pts_r.emplace_back(m.u_r, m.v_r);
  }

  cv::Mat pts4d;
  cv::triangulatePoints(p1_scaled_, p2_scaled_, pts_l, pts_r, pts4d);
  out.reserve(matches.size());
  for (int col = 0; col < pts4d.cols; ++col) {
    const double w_h = pts4d.at<double>(3, col);
    if (std::abs(w_h) <= 1e-9) {
      continue;
    }
    const double xm = (pts4d.at<double>(0, col) / w_h) * active_calib_.unit_scale_to_m;
    const double ym = (pts4d.at<double>(1, col) / w_h) * active_calib_.unit_scale_to_m;
    const double zm = (pts4d.at<double>(2, col) / w_h) * active_calib_.unit_scale_to_m;
    if (std::isfinite(xm) && std::isfinite(ym) && std::isfinite(zm) &&
        zm >= cfg_.laser_cfg.min_depth_m && zm <= cfg_.laser_cfg.max_depth_m)
    {
      out.push_back({
        static_cast<float>(xm),
        static_cast<float>(ym),
        static_cast<float>(zm),
        255.0f,
        50, 180, 255, false
      });
    }
  }
  return out;
}

void LaserTriangulationPipeline::colorizePointsFromRgb(
  const cv::Mat & rgb_bgr,
  std::vector<LaserPoint3D> & pts) const
{
  if (pts.empty() || rgb_bgr.empty() || !calib_.rgb.valid) {
    return;
  }

  const int rw = rgb_bgr.cols;
  const int rh = rgb_bgr.rows;
  double fx_r = 0.0, fy_r = 0.0, cx_r = 0.0, cy_r = 0.0;
  calib_.rgb.scaledIntrinsics(rw, rh, fx_r, fy_r, cx_r, cy_r);

  cv::Mat k_rgb = (cv::Mat_<double>(3, 3) <<
    fx_r, 0.0, cx_r,
    0.0, fy_r, cy_r,
    0.0, 0.0, 1.0);
  cv::Mat dist_rgb = vecToCvCol64(calib_.rgb.dist_coeffs);

  Mat3x3 r_d2r{};
  Vec3 t_d2r_m{};
  computeDepthToRgbExtrinsic(r1_, calib_.rgb, r_d2r, t_d2r_m);

  cv::Mat rvec;
  cv::Rodrigues(mat3ToCv64(r_d2r), rvec);
  cv::Mat tvec = (cv::Mat_<double>(3, 1) << t_d2r_m[0], t_d2r_m[1], t_d2r_m[2]);

  std::vector<cv::Point3f> obj_pts;
  obj_pts.reserve(pts.size());
  for (const auto & p : pts) {
    obj_pts.emplace_back(p.x, p.y, p.z);
  }
  std::vector<cv::Point2f> uv;
  cv::projectPoints(obj_pts, rvec, tvec, k_rgb, dist_rgb, uv);

  for (size_t i = 0; i < pts.size(); ++i) {
    const int u = static_cast<int>(std::lround(uv[i].x));
    const int v = static_cast<int>(std::lround(uv[i].y));
    if (u >= 0 && u < rw && v >= 0 && v < rh) {
      const cv::Vec3b & bgr = rgb_bgr.at<cv::Vec3b>(v, u);
      pts[i].r = bgr[2];
      pts[i].g = bgr[1];
      pts[i].b = bgr[0];
      pts[i].has_rgb = true;
    }
  }
}

LaserOutput LaserTriangulationPipeline::process(const MetroXFrame & frame) {
  LaserOutput out;
  if (!initialized_ || frame.ir_left.empty() || frame.ir_right.empty()) {
    return out;
  }

  cv::Mat rect_l, rect_r;
  if (calib_.stereo.frames_pre_rectified) {
    rect_l = (frame.ir_left.type() == CV_8UC1) ? frame.ir_left : cv::Mat();
    rect_r = (frame.ir_right.type() == CV_8UC1) ? frame.ir_right : cv::Mat();
    if (!rect_l.isContinuous()) {
      rect_l = rect_l.clone();
    }
    if (!rect_r.isContinuous()) {
      rect_r = rect_r.clone();
    }
  } else {
    cv::remap(frame.ir_left, rect_l, map1_l_, map2_l_, cv::INTER_LINEAR);
    cv::remap(frame.ir_right, rect_r, map1_r_, map2_r_, cv::INTER_LINEAR);
  }

  if (rect_l.empty() || rect_r.empty()) {
    return out;
  }

  const int w = rect_l.cols;
  const int h = rect_l.rows;

  cv::Mat mask_l, mask_r;
  if (cfg_.detect_markers) {
    detectMarkersAndMask(rect_l, out.markers_left_2d, mask_l);
    detectMarkersAndMask(rect_r, out.markers_right_2d, mask_r);
    out.markers_3d = matchStereoMarkers(
      out.markers_left_2d,
      out.markers_right_2d,
      active_calib_,
      w,
      h,
      cfg_.laser_cfg.min_depth_m,
      cfg_.laser_cfg.max_depth_m);
  }

  const bool vertical = active_calib_.isVerticalBaseline();
  const auto peaks_l = extractLaserPeaks(
    rect_l.data, w, h, static_cast<int>(rect_l.step),
    mask_l.empty() ? nullptr : mask_l.data, mask_l.empty() ? 0 : static_cast<int>(mask_l.step),
    cfg_.laser_cfg, vertical);
  const auto peaks_r = extractLaserPeaks(
    rect_r.data, w, h, static_cast<int>(rect_r.step),
    mask_r.empty() ? nullptr : mask_r.data, mask_r.empty() ? 0 : static_cast<int>(mask_r.step),
    cfg_.laser_cfg, vertical);

  if (cfg_.laser_cfg.matching_mode == LaserMatchingMode::EPIPOLAR_DP) {
    out.points = matchLaserPeaksEpipolarDP(peaks_l, peaks_r, active_calib_, w, h, cfg_.laser_cfg);
  } else {
    const auto curves_l = linkPeaksIntoCurves(peaks_l, w, cfg_.laser_cfg);
    const auto curves_r = linkPeaksIntoCurves(peaks_r, w, cfg_.laser_cfg);
    out.curves_left = static_cast<int>(curves_l.size());
    out.curves_right = static_cast<int>(curves_r.size());

    if (cfg_.triangulation_method == TriangulationMethod::TRIANGULATE_POINTS) {
      out.points = triangulateWithCvPoints(curves_l, curves_r, w, h);
    } else {
      out.points = matchLaserCurves1to1(curves_l, curves_r, active_calib_, w, h, cfg_.laser_cfg);
    }
  }

  if (cfg_.colorize_from_rgb && !frame.rgb_bgr.empty() && calib_.rgb.valid) {
    colorizePointsFromRgb(frame.rgb_bgr, out.points);
  }

  if (cfg_.build_debug_image) {
    cv::Mat l_bgr, r_bgr;
    cv::cvtColor(rect_l, l_bgr, cv::COLOR_GRAY2BGR);
    cv::cvtColor(rect_r, r_bgr, cv::COLOR_GRAY2BGR);

    for (const auto & p : peaks_l) {
      const int x = vertical ? p.scanline : static_cast<int>(std::lround(p.pos_sub));
      const int y = vertical ? static_cast<int>(std::lround(p.pos_sub)) : p.scanline;
      if (x >= 0 && x < w && y >= 0 && y < h) {
        l_bgr.at<cv::Vec3b>(y, x) = cv::Vec3b(255, 220, 40);
      }
    }
    for (const auto & p : peaks_r) {
      const int x = vertical ? p.scanline : static_cast<int>(std::lround(p.pos_sub));
      const int y = vertical ? static_cast<int>(std::lround(p.pos_sub)) : p.scanline;
      if (x >= 0 && x < w && y >= 0 && y < h) {
        r_bgr.at<cv::Vec3b>(y, x) = cv::Vec3b(255, 220, 40);
      }
    }
    for (const auto & m : out.markers_left_2d) {
      cv::circle(l_bgr, cv::Point2f(m.x, m.y), 7, cv::Scalar(40, 230, 60), 1);
    }
    for (const auto & m : out.markers_right_2d) {
      cv::circle(r_bgr, cv::Point2f(m.x, m.y), 7, cv::Scalar(40, 230, 60), 1);
    }

    cv::putText(
      l_bgr,
      "L peaks: " + std::to_string(peaks_l.size()) + " | 3D pts: " + std::to_string(out.points.size()),
      cv::Point(12, 26), cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(200, 230, 255), 2);
    cv::putText(
      r_bgr,
      "R peaks: " + std::to_string(peaks_r.size()) + " | markers: " + std::to_string(out.markers_3d.size()),
      cv::Point(12, 26), cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(200, 230, 255), 2);
    cv::hconcat(l_bgr, r_bgr, out.debug_bgr);
  }

  return out;
}

}  // namespace metrox_ros2

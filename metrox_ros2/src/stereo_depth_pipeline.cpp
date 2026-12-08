#include "metrox_ros2/stereo_depth_pipeline.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

#include <opencv2/imgproc.hpp>

#include "metrox_ros2/laser_core.hpp"

namespace metrox_ros2 {

namespace {

cv::Mat mat3ToCv(const Mat3x3 & m) {
  cv::Mat out(3, 3, CV_64F);
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      out.at<double>(r, c) = m[r * 3 + c];
    }
  }
  return out;
}

cv::Mat vecToCvCol(const std::vector<double> & v) {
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

}  // namespace

bool StereoDepthPipeline::initialize(
  const MetroXCalibration & calib,
  const Config & cfg,
  std::string & err)
{
  if (cfg.width <= 0 || cfg.height <= 0) {
    err = "StereoDepthPipeline width/height must be positive";
    return false;
  }

  calib_ = calib;
  cfg_ = cfg;
  active_stereo_calib_ = calib_.stereo;

  const double sx = static_cast<double>(cfg_.width) / static_cast<double>(std::max(calib_.stereo.width, 1));
  const double sy = static_cast<double>(cfg_.height) / static_cast<double>(std::max(calib_.stereo.height, 1));

  cv::Mat k_l = mat3ToCv(calib_.stereo.camera_matrix_l);
  cv::Mat k_r = mat3ToCv(calib_.stereo.camera_matrix_r);
  k_l.at<double>(0, 0) *= sx;
  k_l.at<double>(0, 2) *= sx;
  k_l.at<double>(1, 1) *= sy;
  k_l.at<double>(1, 2) *= sy;
  k_r.at<double>(0, 0) *= sx;
  k_r.at<double>(0, 2) *= sx;
  k_r.at<double>(1, 1) *= sy;
  k_r.at<double>(1, 2) *= sy;

  cv::Mat d_l = vecToCvCol(calib_.stereo.dist_coeff_l);
  cv::Mat d_r = vecToCvCol(calib_.stereo.dist_coeff_r);
  cv::Mat r_st = mat3ToCv(calib_.stereo.stereo_rotation);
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
    cv::CALIB_ZERO_DISPARITY, 0.0);

  cv::initUndistortRectifyMap(
    k_l, d_l, r1, p1, cv::Size(cfg_.width, cfg_.height), CV_16SC2, map1_l_, map2_l_);
  cv::initUndistortRectifyMap(
    k_r, d_r, r2, p2, cv::Size(cfg_.width, cfg_.height), CV_16SC2, map1_r_, map2_r_);

  if (!calib_.stereo.frames_pre_rectified || !calib_.stereo.has_q) {
    // Use stereoRectify's calibrated matrices at this resolution
    active_stereo_calib_.width = cfg_.width;
    active_stereo_calib_.height = cfg_.height;
    active_stereo_calib_.has_q = true;
    cv::Mat q64;
    q_rect.convertTo(q64, CV_64F);
    for (int i = 0; i < 16; ++i) {
      active_stereo_calib_.q_matrix[i] = q64.at<double>(i / 4, i % 4);
    }
    active_stereo_calib_.has_p1_p2 = true;
    for (int i = 0; i < 12; ++i) {
      active_stereo_calib_.p_l[i] = p1.at<double>(i / 4, i % 4);
      active_stereo_calib_.p_r[i] = p2.at<double>(i / 4, i % 4);
    }
  }

  vertical_stereo_ = active_stereo_calib_.isVerticalBaseline();
  active_stereo_calib_.rectifiedIntrinsics(
    cfg_.width, cfg_.height, depth_fx_, depth_fy_, depth_cx_, depth_cy_);

  // Determine disparity search window covering [min_depth_m, max_depth_m] (supports negative disparities)
  const auto [d_lo, d_hi] = active_stereo_calib_.disparityBounds(
    cfg_.width, cfg_.height, cfg_.min_depth_m, cfg_.max_depth_m);
  const int min_disp = static_cast<int>(std::floor(d_lo / 16.0)) * 16;
  const int span = static_cast<int>(std::ceil(d_hi)) - min_disp + 16;
  const int ndisp = std::max(
    16,
    ((std::max(cfg_.sgbm_num_disparities, span) + 15) / 16) * 16);
  const int bsize = (cfg_.sgbm_block_size % 2 == 1) ? cfg_.sgbm_block_size : (cfg_.sgbm_block_size + 1);

  sgbm_ = cv::StereoSGBM::create(
    min_disp,
    ndisp,
    bsize,
    8 * bsize * bsize,
    32 * bsize * bsize,
    1,
    10,
    100,
    32,
    cv::StereoSGBM::MODE_SGBM_3WAY);

  // Initialize RGB undistortion and Depth->RGB extrinsics
  has_rgb_maps_ = false;
  if (calib_.rgb.valid) {
    const int rw = std::max(1, cfg_.rgb_output_width);
    const int rh = std::max(1, cfg_.rgb_output_height);
    cv::Mat k_rgb_orig = mat3ToCv(calib_.rgb.camera_matrix);
    cv::Mat d_rgb = vecToCvCol(calib_.rgb.dist_coeffs);

    calib_.rgb.scaledIntrinsics(rw, rh, rgb_fx_, rgb_fy_, rgb_cx_, rgb_cy_);
    cv::Mat k_rgb_new = (cv::Mat_<double>(3, 3) <<
      rgb_fx_, 0.0, rgb_cx_,
      0.0, rgb_fy_, rgb_cy_,
      0.0, 0.0, 1.0);

    cv::initUndistortRectifyMap(
      k_rgb_orig, d_rgb, cv::Mat::eye(3, 3, CV_64F), k_rgb_new,
      cv::Size(rw, rh), CV_16SC2, rgb_map1_, rgb_map2_);

    const Mat3x3 r1_use = calib_.stereo.has_r1_r2 ? calib_.stereo.r1 : cvToMat3(r1);
    computeDepthToRgbExtrinsic(r1_use, calib_.rgb, r_depth_to_rgb_, t_depth_to_rgb_m_);
    has_rgb_maps_ = true;
  }

  initialized_ = true;
  return true;
}

void StereoDepthPipeline::computeSgbmDepthMeters(
  const cv::Mat & ir_left,
  const cv::Mat & ir_right,
  cv::Mat & depth_m_out,
  cv::Mat & rect_left_out)
{
  cv::Mat rect_l, rect_r;
  if (calib_.stereo.frames_pre_rectified) {
    rect_l = ir_left;
    rect_r = ir_right;
  } else {
    cv::remap(ir_left, rect_l, map1_l_, map2_l_, cv::INTER_LINEAR);
    cv::remap(ir_right, rect_r, map1_r_, map2_r_, cv::INTER_LINEAR);
  }
  rect_left_out = rect_l;

  cv::Mat disp_raw;
  if (vertical_stereo_) {
    cv::Mat disp_t;
    sgbm_->compute(rect_l.t(), rect_r.t(), disp_t);
    disp_raw = disp_t.t();
  } else {
    sgbm_->compute(rect_l, rect_r, disp_raw);
  }

  const int h = rect_l.rows;
  const int w = rect_l.cols;
  depth_m_out = cv::Mat(h, w, CV_32FC1, cv::Scalar(0.0f));
  const int invalid_disp_thresh = (sgbm_->getMinDisparity() - 1) * 16;

  for (int y = 0; y < h; ++y) {
    const int16_t * drow = disp_raw.ptr<int16_t>(y);
    float * zrow = depth_m_out.ptr<float>(y);
    for (int x = 0; x < w; ++x) {
      if (drow[x] <= invalid_disp_thresh) {
        continue;
      }
      const double disp = static_cast<double>(drow[x]) / 16.0;
      double xm = 0.0, ym = 0.0, zm = 0.0;
      if (active_stereo_calib_.triangulateQ(
            static_cast<double>(x), static_cast<double>(y), disp, w, h, xm, ym, zm))
      {
        if (zm >= cfg_.min_depth_m && zm <= cfg_.max_depth_m) {
          zrow[x] = static_cast<float>(zm);
        }
      }
    }
  }
}

FullFieldOutput StereoDepthPipeline::process(const MetroXFrame & frame) {
  FullFieldOutput out;
  if (!initialized_) {
    return out;
  }

  const int w = frame.ir_left.empty() ? cfg_.width : frame.ir_left.cols;
  const int h = frame.ir_left.empty() ? cfg_.height : frame.ir_left.rows;

  bool has_onboard = !frame.depth_u16.empty() &&
                     frame.depth_u16.type() == CV_16UC1 &&
                     cv::countNonZero(frame.depth_u16) > 50;

  bool use_onboard = false;
  if (cfg_.depth_source == DepthSource::ONBOARD) {
    use_onboard = !frame.depth_u16.empty();
  } else if (cfg_.depth_source == DepthSource::AUTO) {
    use_onboard = has_onboard;
  }

  cv::Mat depth_m;
  cv::Mat rect_left;

  if (use_onboard) {
    const double scale_m = calib_.stereo.depth_unit_scale_m;
    std::vector<uint16_t> cleaned;
    const uint16_t * src_ptr = frame.depth_u16.ptr<uint16_t>();
    if (cfg_.clean_depth_edges) {
      cleaned = cleanFullFieldDepthU16(
        src_ptr,
        frame.depth_u16.cols,
        frame.depth_u16.rows,
        scale_m,
        cfg_.min_depth_m,
        cfg_.max_depth_m,
        cfg_.edge_thresh_m);
      src_ptr = cleaned.data();
    }

    depth_m = cv::Mat(frame.depth_u16.rows, frame.depth_u16.cols, CV_32FC1, cv::Scalar(0.0f));
    const int n_px = frame.depth_u16.rows * frame.depth_u16.cols;
    float * dst_ptr = depth_m.ptr<float>();
    for (int i = 0; i < n_px; ++i) {
      const uint16_t d = src_ptr[i];
      if (d > 0) {
        const float zm = static_cast<float>(static_cast<double>(d) * scale_m);
        if (zm >= static_cast<float>(cfg_.min_depth_m) &&
            zm <= static_cast<float>(cfg_.max_depth_m))
        {
          dst_ptr[i] = zm;
        }
      }
    }

    if (!frame.ir_left.empty()) {
      if (calib_.stereo.frames_pre_rectified) {
        rect_left = frame.ir_left;
      } else {
        cv::remap(frame.ir_left, rect_left, map1_l_, map2_l_, cv::INTER_LINEAR);
      }
    }
  } else if (!frame.ir_left.empty() && !frame.ir_right.empty()) {
    computeSgbmDepthMeters(frame.ir_left, frame.ir_right, depth_m, rect_left);
  } else {
    depth_m = cv::Mat(h, w, CV_32FC1, cv::Scalar(0.0f));
    rect_left = cv::Mat(h, w, CV_8UC1, cv::Scalar(0));
  }

  out.depth_width = depth_m.cols;
  out.depth_height = depth_m.rows;
  active_stereo_calib_.rectifiedIntrinsics(
    out.depth_width, out.depth_height, out.depth_fx, out.depth_fy, out.depth_cx, out.depth_cy);

  const bool rgb_ready = cfg_.use_rgb_camera && !frame.rgb_bgr.empty() && has_rgb_maps_;
  if (rgb_ready) {
    cv::Mat rgb_undist_bgr;
    if (frame.rgb_bgr.cols == calib_.rgb.width && frame.rgb_bgr.rows == calib_.rgb.height) {
      cv::remap(frame.rgb_bgr, rgb_undist_bgr, rgb_map1_, rgb_map2_, cv::INTER_LINEAR);
    } else {
      // Synthetic or pre-scaled RGB matching output resolution
      cv::Mat resized;
      if (frame.rgb_bgr.cols != cfg_.rgb_output_width || frame.rgb_bgr.rows != cfg_.rgb_output_height) {
        cv::resize(frame.rgb_bgr, resized, cv::Size(cfg_.rgb_output_width, cfg_.rgb_output_height));
      } else {
        resized = frame.rgb_bgr;
      }
      rgb_undist_bgr = resized;
    }
    cv::cvtColor(rgb_undist_bgr, out.rgb_image, cv::COLOR_BGR2RGB);
    out.rgb_width = out.rgb_image.cols;
    out.rgb_height = out.rgb_image.rows;
    out.rgb_fx = rgb_fx_;
    out.rgb_fy = rgb_fy_;
    out.rgb_cx = rgb_cx_;
    out.rgb_cy = rgb_cy_;
    out.used_rgb_camera = true;

    if (cfg_.register_depth_to_rgb) {
      std::vector<float> reg_buf;
      const cv::Mat depth_cont = depth_m.isContinuous() ? depth_m : depth_m.clone();
      registerDepthToRgb(
        depth_cont.ptr<float>(),
        out.depth_width,
        out.depth_height,
        out.depth_fx,
        out.depth_fy,
        out.depth_cx,
        out.depth_cy,
        r_depth_to_rgb_,
        t_depth_to_rgb_m_,
        out.rgb_width,
        out.rgb_height,
        out.rgb_fx,
        out.rgb_fy,
        out.rgb_cx,
        out.rgb_cy,
        cfg_.depth_splat_radius,
        reg_buf);

      out.depth_m = cv::Mat(out.rgb_height, out.rgb_width, CV_32FC1);
      std::memcpy(out.depth_m.data, reg_buf.data(), reg_buf.size() * sizeof(float));
      out.depth_width = out.rgb_width;
      out.depth_height = out.rgb_height;
      out.depth_fx = out.rgb_fx;
      out.depth_fy = out.rgb_fy;
      out.depth_cx = out.rgb_cx;
      out.depth_cy = out.rgb_cy;
      out.depth_registered_to_rgb = true;
    } else {
      out.depth_m = std::move(depth_m);
      out.depth_registered_to_rgb = false;
    }
  } else {
    // Fallback: publish rectified monochrome Left-IR as rgb8 (already pixel-aligned with depth)
    if (!rect_left.empty()) {
      cv::cvtColor(rect_left, out.rgb_image, cv::COLOR_GRAY2RGB);
    } else {
      out.rgb_image = cv::Mat(out.depth_height, out.depth_width, CV_8UC3, cv::Scalar(0, 0, 0));
    }
    out.depth_m = std::move(depth_m);
    out.rgb_width = out.depth_width;
    out.rgb_height = out.depth_height;
    out.rgb_fx = out.depth_fx;
    out.rgb_fy = out.depth_fy;
    out.rgb_cx = out.depth_cx;
    out.rgb_cy = out.depth_cy;
    out.used_rgb_camera = false;
    out.depth_registered_to_rgb = true;
  }

  return out;
}

}  // namespace metrox_ros2

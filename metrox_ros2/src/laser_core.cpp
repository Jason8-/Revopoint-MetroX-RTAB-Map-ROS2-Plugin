#include "metrox_ros2/laser_core.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <unordered_map>

namespace metrox_ros2 {

namespace {

inline float medianSmall(std::vector<float> & buf) {
  const size_t n = buf.size();
  const size_t mid = n / 2;
  std::nth_element(buf.begin(), buf.begin() + static_cast<std::ptrdiff_t>(mid), buf.end());
  return buf[mid];
}

void buildStegerKernels(double sigma, int & radius, std::vector<float> & d1, std::vector<float> & d2) {
  const double s = std::max(0.5, sigma);
  radius = std::max(2, static_cast<int>(std::ceil(3.0 * s)));
  const int len = 2 * radius + 1;
  d1.resize(len);
  d2.resize(len);
  const double s2 = s * s;
  const double s4 = s2 * s2;
  const double norm = 1.0 / (std::sqrt(2.0 * M_PI) * s);
  double sum_g = 0.0;
  std::vector<double> g(len);
  for (int i = -radius; i <= radius; ++i) {
    const double x = static_cast<double>(i);
    g[i + radius] = norm * std::exp(-0.5 * (x * x) / s2);
    sum_g += g[i + radius];
  }
  for (int i = -radius; i <= radius; ++i) {
    const double x = static_cast<double>(i);
    const double gn = g[i + radius] / sum_g;
    // Convolution accesses f[p - k], so negate x to obtain df/dp with positive sign
    d1[i + radius] = static_cast<float>(-(x / s2) * gn);
    d2[i + radius] = static_cast<float>(((x * x - s2) / s4) * gn);
  }
}

void smoothCurvePoints(
  const std::vector<int> & xs_in,
  const std::vector<float> & ys_in,
  int min_span,
  double scale,
  LaserCurve & out_curve)
{
  out_curve.scanlines.clear();
  out_curve.positions.clear();
  const int n = static_cast<int>(xs_in.size());
  if (n < min_span) {
    return;
  }

  std::vector<int> keep_x;
  std::vector<float> keep_y;
  keep_x.reserve(n);
  keep_y.reserve(n);

  std::vector<float> win;
  win.reserve(5);
  const float spike_thresh = static_cast<float>(1.5 * scale);
  for (int i = 0; i < n; ++i) {
    win.clear();
    const int a = std::max(0, i - 2);
    const int b = std::min(n - 1, i + 2);
    for (int j = a; j <= b; ++j) {
      win.push_back(ys_in[j]);
    }
    const float med = medianSmall(win);
    if (std::abs(ys_in[i] - med) <= spike_thresh) {
      keep_x.push_back(xs_in[i]);
      keep_y.push_back(ys_in[i]);
    }
  }

  const int m = static_cast<int>(keep_x.size());
  if (m < min_span) {
    return;
  }

  const double rad = 3.0 * scale;
  const double sig = 1.5 * scale;
  const double inv_2s2 = 0.5 / (sig * sig);

  out_curve.scanlines = std::move(keep_x);
  out_curve.positions.resize(m);
  for (int i = 0; i < m; ++i) {
    double wsum = 0.0;
    double vsum = 0.0;
    const double xi = static_cast<double>(out_curve.scanlines[i]);
    for (int j = i; j >= 0; --j) {
      const double dx = xi - static_cast<double>(out_curve.scanlines[j]);
      if (dx > rad) {
        break;
      }
      const double w = std::exp(-(dx * dx) * inv_2s2);
      wsum += w;
      vsum += w * keep_y[j];
    }
    for (int j = i + 1; j < m; ++j) {
      const double dx = static_cast<double>(out_curve.scanlines[j]) - xi;
      if (dx > rad) {
        break;
      }
      const double w = std::exp(-(dx * dx) * inv_2s2);
      wsum += w;
      vsum += w * keep_y[j];
    }
    out_curve.positions[i] = static_cast<float>(vsum / std::max(wsum, 1e-12));
  }
}

uint32_t lcgNext(uint32_t & state) {
  state = state * 1664525u + 1013904223u;
  return state;
}

}  // namespace

std::vector<LaserPeak> extractLaserPeaks(
  const uint8_t * img,
  int width,
  int height,
  int stride,
  const uint8_t * exclude_mask,
  int mask_stride,
  const LaserCoreConfig & cfg,
  bool vertical_epipolar)
{
  std::vector<LaserPeak> peaks;
  if (img == nullptr || width <= 16 || height <= 16) {
    return peaks;
  }

  const int num_scanlines = vertical_epipolar ? width : height;
  const int scan_len = vertical_epipolar ? height : width;
  const double scale = static_cast<double>(width) / 800.0;
  const int off = std::max(5, static_cast<int>(std::lround(5.0 * scale)));
  const int pad = off + 1;
  if (scan_len <= 2 * pad + 2) {
    return peaks;
  }

  int r_nms = std::max(2, static_cast<int>(std::lround(2.2 * scale)));
  const int half_w = std::max(2, static_cast<int>(std::lround(2.0 * scale)));

  int steger_rad = 0;
  std::vector<float> steger_d1, steger_d2;
  if (cfg.centerline_method == LaserCenterlineMethod::STEGER) {
    buildStegerKernels(cfg.steger_sigma * scale, steger_rad, steger_d1, steger_d2);
  }

  std::vector<uint8_t> raw_line(scan_len);
  std::vector<float> f_line(scan_len);
  std::vector<float> both_bg_line(scan_len);
  std::vector<float> rx_line, rxx_line;
  if (cfg.centerline_method == LaserCenterlineMethod::STEGER) {
    rx_line.resize(scan_len);
    rxx_line.resize(scan_len);
  }

  peaks.reserve(num_scanlines * 8);

  for (int s = 0; s < num_scanlines; ++s) {
    // Load 1D scanline & mask
    for (int p = 0; p < scan_len; ++p) {
      const int x = vertical_epipolar ? s : p;
      const int y = vertical_epipolar ? p : s;
      raw_line[p] = img[y * stride + x];
    }

    std::fill(f_line.begin(), f_line.end(), 0.0f);
    std::fill(both_bg_line.begin(), both_bg_line.end(), 0.0f);

    // 4-tap outer median background (immune to ISP zero flanks)
    for (int p = pad; p < scan_len - pad; ++p) {
      const int x = vertical_epipolar ? s : p;
      const int y = vertical_epipolar ? p : s;
      if (exclude_mask != nullptr && exclude_mask[y * mask_stride + x] > 0) {
        f_line[p] = 0.0f;
        both_bg_line[p] = 255.0f;
        continue;
      }
      const float v0 = static_cast<float>(raw_line[p - pad]);
      const float v1 = static_cast<float>(raw_line[p - pad + 1]);
      const float v2 = static_cast<float>(raw_line[p + pad - 1]);
      const float v3 = static_cast<float>(raw_line[p + pad]);
      const float vmin = std::min(std::min(v0, v1), std::min(v2, v3));
      const float vmax = std::max(std::max(v0, v1), std::max(v2, v3));
      const float bg = (v0 + v1 + v2 + v3 - vmin - vmax) * 0.5f;
      both_bg_line[p] = std::max(std::min(v0, v1), std::min(v2, v3));
      f_line[p] = std::max(static_cast<float>(raw_line[p]) - bg, 0.0f);
    }

    if (cfg.centerline_method == LaserCenterlineMethod::STEGER) {
      std::fill(rx_line.begin(), rx_line.end(), 0.0f);
      std::fill(rxx_line.begin(), rxx_line.end(), 0.0f);
      for (int p = pad + steger_rad; p < scan_len - pad - steger_rad; ++p) {
        float g1 = 0.0f;
        float g2 = 0.0f;
        for (int k = -steger_rad; k <= steger_rad; ++k) {
          const float v = f_line[p - k];
          g1 += steger_d1[k + steger_rad] * v;
          g2 += steger_d2[k + steger_rad] * v;
        }
        rx_line[p] = g1;
        rxx_line[p] = g2;
      }

      int last_peak_p = -r_nms - 1;
      for (int p = pad + steger_rad; p < scan_len - pad - steger_rad; ++p) {
        const float fv = f_line[p];
        if (fv < static_cast<float>(cfg.threshold)) {
          continue;
        }
        if (static_cast<int>(raw_line[p]) < cfg.min_raw) {
          continue;
        }
        if ((static_cast<float>(raw_line[p]) - both_bg_line[p]) < static_cast<float>(cfg.two_sided_floor_diff)) {
          continue;
        }
        const float rxx = rxx_line[p];
        if (-rxx < static_cast<float>(cfg.steger_hessian_thresh)) {
          continue;
        }
        const float dt = -rx_line[p] / rxx;
        if (std::abs(dt) <= 0.55f) {
          if (p - last_peak_p <= r_nms) {
            // Keep stronger ridge within NMS window
            if (!peaks.empty() && peaks.back().scanline == s && fv > peaks.back().response) {
              peaks.back().pos_sub = static_cast<float>(p) + dt;
              peaks.back().response = fv;
              last_peak_p = p;
            }
          } else {
            peaks.push_back({s, static_cast<float>(p) + dt, fv});
            last_peak_p = p;
          }
        }
      }
      continue;
    }

    // ZERO_FLANK_CENTROID or GAUSSIAN_PEAK with 1D NMS along scanline
    bool prev_was_peak = false;
    float prev_peak_f = -1.0f;
    for (int p = pad; p < scan_len - pad; ++p) {
      const float fv = f_line[p];
      if (fv < static_cast<float>(cfg.threshold) ||
          static_cast<int>(raw_line[p]) < cfg.min_raw ||
          (static_cast<float>(raw_line[p]) - both_bg_line[p]) < static_cast<float>(cfg.two_sided_floor_diff))
      {
        prev_was_peak = false;
        continue;
      }

      // Check local maximum in [p - r_nms, p + r_nms]
      bool is_max = true;
      const int lo = std::max(0, p - r_nms);
      const int hi = std::min(scan_len - 1, p + r_nms);
      for (int q = lo; q <= hi; ++q) {
        if (f_line[q] > fv) {
          is_max = false;
          break;
        }
      }
      if (!is_max) {
        prev_was_peak = false;
        continue;
      }
      if (prev_was_peak && fv == prev_peak_f) {
        // Tie-breaker: keep first pixel in flat plateau
        continue;
      }
      prev_was_peak = true;
      prev_peak_f = fv;

      float pos_sub = static_cast<float>(p);
      bool used_gaussian = false;
      if (cfg.centerline_method == LaserCenterlineMethod::GAUSSIAN_PEAK &&
          p - 1 >= 0 && p + 1 < scan_len &&
          raw_line[p - 1] > 0 && raw_line[p + 1] > 0 &&
          f_line[p - 1] > 1.0f && f_line[p + 1] > 1.0f)
      {
        const float lm = std::log(f_line[p - 1]);
        const float l0 = std::log(fv);
        const float lp = std::log(f_line[p + 1]);
        const float denom = 2.0f * (lm - 2.0f * l0 + lp);
        if (std::abs(denom) > 1e-6f) {
          const float dt = (lm - lp) / denom;
          if (std::abs(dt) <= 0.55f) {
            pos_sub = static_cast<float>(p) + dt;
            used_gaussian = true;
          }
        }
      }

      if (!used_gaussian) {
        // Zero-flank-bounded sub-pixel centroiding
        const float cut = 0.15f * fv;
        float wsum = fv;
        float pwsum = fv * static_cast<float>(p);
        for (int step = 1; step <= half_w && (p - step) >= 0; ++step) {
          const int q = p - step;
          if (raw_line[q] == 0 || f_line[q] <= cut) {
            break;
          }
          wsum += f_line[q];
          pwsum += f_line[q] * static_cast<float>(q);
        }
        for (int step = 1; step <= half_w && (p + step) < scan_len; ++step) {
          const int q = p + step;
          if (raw_line[q] == 0 || f_line[q] <= cut) {
            break;
          }
          wsum += f_line[q];
          pwsum += f_line[q] * static_cast<float>(q);
        }
        pos_sub = pwsum / std::max(wsum, 1e-6f);
      }

      peaks.push_back({s, pos_sub, fv});
    }
  }

  return peaks;
}

std::vector<LaserCurve> linkPeaksIntoCurves(
  const std::vector<LaserPeak> & peaks,
  int image_width,
  const LaserCoreConfig & cfg)
{
  std::vector<LaserCurve> out;
  const double scale = static_cast<double>(std::max(image_width, 1)) / 800.0;
  const int min_span = std::max(cfg.min_curve_span, static_cast<int>(std::lround(4.0 * scale)));
  if (static_cast<int>(peaks.size()) < min_span) {
    return out;
  }

  std::vector<LaserPeak> sorted = peaks;
  std::sort(sorted.begin(), sorted.end(), [](const LaserPeak & a, const LaserPeak & b) {
    if (a.scanline != b.scanline) {
      return a.scanline < b.scanline;
    }
    return a.pos_sub < b.pos_sub;
  });

  struct ActiveTrack {
    int last_s{0};
    float last_pos{0.0f};
    float slope{0.0f};
    std::vector<int> ss;
    std::vector<float> poss;
    std::vector<float> vals;
  };

  std::vector<ActiveTrack> active;
  std::vector<ActiveTrack> finished;

  const int max_ds_short = std::max(3, static_cast<int>(std::lround(3.0 * scale)));
  const int max_ds_bridge = std::max(28, static_cast<int>(std::lround(30.0 * scale)));
  const float max_dpos = static_cast<float>(std::max(2.5, 2.5 * scale));
  const float cross_sep = static_cast<float>(3.5 * scale);

  size_t i = 0;
  const size_t n = sorted.size();
  while (i < n) {
    const int cs = sorted[i].scanline;

    // Retire expired active tracks (allow wider slope-predicted bridge across X-intersections
    // once a curve has established >= 5 points)
    std::vector<ActiveTrack> still_active;
    still_active.reserve(active.size());
    for (auto & tr : active) {
      const int allowed_gap = (tr.ss.size() >= 5) ? max_ds_bridge : max_ds_short;
      if (cs - tr.last_s <= allowed_gap) {
        still_active.push_back(std::move(tr));
      } else if (static_cast<int>(tr.ss.size()) >= min_span) {
        finished.push_back(std::move(tr));
      }
    }
    active = std::move(still_active);

    // Collect all peaks at scanline cs
    size_t j = i;
    while (j < n && sorted[j].scanline == cs) {
      ++j;
    }

    // Detect crossing zones where two established tracks with distinct slopes converge
    std::vector<float> preds(active.size(), 0.0f);
    for (size_t ti = 0; ti < active.size(); ++ti) {
      const float ds = static_cast<float>(cs - active[ti].last_s);
      preds[ti] = active[ti].last_pos + active[ti].slope * ds;
    }
    std::vector<bool> track_in_crossing(active.size(), false);
    for (size_t ta = 0; ta < active.size(); ++ta) {
      if (active[ta].ss.size() < 5) {
        continue;
      }
      for (size_t tb = ta + 1; tb < active.size(); ++tb) {
        if (active[tb].ss.size() < 5) {
          continue;
        }
        if (std::abs(active[ta].slope - active[tb].slope) > 0.08f &&
            std::abs(preds[ta] - preds[tb]) < cross_sep)
        {
          track_in_crossing[ta] = true;
          track_in_crossing[tb] = true;
        }
      }
    }

    // Score (peak, non-crossing active_track) candidate links using slope-predicted position
    struct CandLink {
      float err;
      size_t p_idx;
      size_t t_idx;
    };
    std::vector<CandLink> cands;
    std::vector<bool> peak_used(j - i, false);
    for (size_t k = i; k < j; ++k) {
      for (size_t ti = 0; ti < active.size(); ++ti) {
        if (track_in_crossing[ti]) {
          if (std::abs(sorted[k].pos_sub - preds[ti]) <= cross_sep) {
            peak_used[k - i] = true;  // Suppress merged crossing peak from spawning stubs
          }
          continue;
        }
        const float ds = static_cast<float>(cs - active[ti].last_s);
        const float err = std::abs(sorted[k].pos_sub - preds[ti]);
        const float tol = (ds <= 2.0f) ? max_dpos : static_cast<float>(2.0 * scale);
        if (err <= tol) {
          cands.push_back({err, k, ti});
        }
      }
    }
    std::sort(cands.begin(), cands.end(), [](const CandLink & a, const CandLink & b) {
      return a.err < b.err;
    });

    std::vector<bool> track_used(active.size(), false);
    for (const auto & c : cands) {
      const size_t local_k = c.p_idx - i;
      if (peak_used[local_k] || track_used[c.t_idx]) {
        continue;
      }
      peak_used[local_k] = true;
      track_used[c.t_idx] = true;

      auto & tr = active[c.t_idx];
      const int ds_int = cs - tr.last_s;
      if (ds_int == 1) {
        const float inst_slope = std::max(-3.0f, std::min(3.0f, sorted[c.p_idx].pos_sub - tr.last_pos));
        tr.slope = (tr.ss.size() <= 1) ? inst_slope : (0.65f * tr.slope + 0.35f * inst_slope);
      }
      tr.last_s = cs;
      tr.last_pos = sorted[c.p_idx].pos_sub;
      tr.ss.push_back(cs);
      tr.poss.push_back(sorted[c.p_idx].pos_sub);
      tr.vals.push_back(sorted[c.p_idx].response);
    }

    // Start new tracks for unmatched peaks
    for (size_t k = i; k < j; ++k) {
      if (!peak_used[k - i]) {
        ActiveTrack tr;
        tr.last_s = cs;
        tr.last_pos = sorted[k].pos_sub;
        tr.slope = 0.0f;
        tr.ss.push_back(cs);
        tr.poss.push_back(sorted[k].pos_sub);
        tr.vals.push_back(sorted[k].response);
        active.push_back(std::move(tr));
      }
    }

    i = j;
  }

  for (auto & tr : active) {
    if (static_cast<int>(tr.ss.size()) >= min_span) {
      finished.push_back(std::move(tr));
    }
  }

  out.reserve(finished.size());
  for (const auto & tr : finished) {
    LaserCurve sm;
    smoothCurvePoints(tr.ss, tr.poss, min_span, scale, sm);
    if (!sm.scanlines.empty()) {
      out.push_back(std::move(sm));
    }
  }
  return out;
}

std::vector<MatchedLaserSample> matchLaserCurveCorrespondences(
  const std::vector<LaserCurve> & curves_l,
  const std::vector<LaserCurve> & curves_r,
  const StereoCalibration & calib,
  int width,
  int height,
  const LaserCoreConfig & cfg)
{
  std::vector<MatchedLaserSample> out;
  if (curves_l.empty() || curves_r.empty()) {
    return out;
  }

  const double scale = static_cast<double>(std::max(width, 1)) / 800.0;
  const int min_cols = std::max(cfg.min_match_cols, static_cast<int>(std::lround(8.0 * scale)));
  const bool vertical = calib.isVerticalBaseline();
  const auto [d_lo, d_hi] = calib.disparityBounds(width, height, cfg.min_depth_m + 1e-4, cfg.max_depth_m - 1e-4);

  struct ScoredMatch {
    double score;
    size_t idx_l;
    size_t idx_r;
    double med_z;
    std::vector<MatchedLaserSample> pts;
  };
  std::vector<ScoredMatch> scored;

  // Build sorted-scanline lookup per curve and evaluate all candidate L-R pairs
  for (size_t il = 0; il < curves_l.size(); ++il) {
    const auto & cl = curves_l[il];
    if (static_cast<int>(cl.scanlines.size()) < min_cols) {
      continue;
    }
    for (size_t ir = 0; ir < curves_r.size(); ++ir) {
      const auto & cr = curves_r[ir];
      if (static_cast<int>(cr.scanlines.size()) < min_cols) {
        continue;
      }

      // Two-pointer intersection of sorted scanlines
      std::vector<double> ds_valid;
      std::vector<MatchedLaserSample> raw_samples;
      ds_valid.reserve(std::min(cl.scanlines.size(), cr.scanlines.size()));
      raw_samples.reserve(std::min(cl.scanlines.size(), cr.scanlines.size()));

      size_t pl = 0, pr = 0;
      size_t common_count = 0;
      int first_s = 0, last_s = 0;
      double first_pl = 0.0, last_pl = 0.0, first_pr = 0.0, last_pr = 0.0;
      while (pl < cl.scanlines.size() && pr < cr.scanlines.size()) {
        const int sl = cl.scanlines[pl];
        const int sr = cr.scanlines[pr];
        if (sl < sr) {
          ++pl;
        } else if (sr < sl) {
          ++pr;
        } else {
          const double pos_l = static_cast<double>(cl.positions[pl]);
          const double pos_r = static_cast<double>(cr.positions[pr]);
          if (common_count == 0) {
            first_s = sl;
            first_pl = pos_l;
            first_pr = pos_r;
          }
          last_s = sl;
          last_pl = pos_l;
          last_pr = pos_r;
          ++common_count;

          const double disp = pos_l - pos_r;
          if (disp >= d_lo && disp <= d_hi) {
            const double u_l = vertical ? static_cast<double>(sl) : pos_l;
            const double v_l = vertical ? pos_l : static_cast<double>(sl);
            const double u_r = vertical ? static_cast<double>(sr) : pos_r;
            const double v_r = vertical ? pos_r : static_cast<double>(sr);
            double xm = 0.0, ym = 0.0, zm = 0.0;
            if (calib.triangulateQ(u_l, v_l, disp, width, height, xm, ym, zm) &&
                zm >= cfg.min_depth_m && zm <= cfg.max_depth_m)
            {
              ds_valid.push_back(disp);
              raw_samples.push_back({u_l, v_l, u_r, v_r, disp, xm, ym, zm});
            }
          }
          ++pl;
          ++pr;
        }
      }

      if (static_cast<int>(common_count) < min_cols) {
        continue;
      }
      const double overlap = static_cast<double>(common_count) /
                             static_cast<double>(std::min(cl.scanlines.size(), cr.scanlines.size()));
      if (overlap < cfg.min_curve_overlap) {
        continue;
      }
      if (static_cast<int>(raw_samples.size()) < min_cols) {
        continue;
      }

      // Disparity continuity check along the curve
      if (ds_valid.size() >= 2) {
        std::vector<float> dds;
        dds.reserve(ds_valid.size() - 1);
        for (size_t k = 1; k < ds_valid.size(); ++k) {
          dds.push_back(static_cast<float>(std::abs(ds_valid[k] - ds_valid[k - 1])));
        }
        std::vector<float> dds_copy = dds;
        const float med_dd = medianSmall(dds_copy);
        const size_t p90_idx = static_cast<size_t>(0.90 * static_cast<double>(dds.size() - 1));
        std::nth_element(dds.begin(), dds.begin() + static_cast<std::ptrdiff_t>(p90_idx), dds.end());
        const float p90_dd = dds[p90_idx];
        if (med_dd > static_cast<float>(2.5 * scale) || p90_dd > static_cast<float>(5.0 * scale)) {
          continue;
        }
      }

      // Strip isolated > max_curve_jump_m 3D step spikes within each curve
      std::vector<MatchedLaserSample> kept;
      kept.reserve(raw_samples.size());
      const double max_jump2 = cfg.max_curve_jump_m * cfg.max_curve_jump_m;
      const size_t np = raw_samples.size();
      for (size_t k = 0; k < np; ++k) {
        bool ok = true;
        if (np >= 3) {
          auto dist2 = [&](size_t a, size_t b) {
            const double dx = raw_samples[a].x_m - raw_samples[b].x_m;
            const double dy = raw_samples[a].y_m - raw_samples[b].y_m;
            const double dz = raw_samples[a].z_m - raw_samples[b].z_m;
            return dx * dx + dy * dy + dz * dz;
          };
          if (k == 0) {
            ok = dist2(0, 1) <= max_jump2;
          } else if (k == np - 1) {
            ok = dist2(np - 2, np - 1) <= max_jump2;
          } else {
            ok = (dist2(k - 1, k) <= max_jump2) || (dist2(k, k + 1) <= max_jump2);
          }
        }
        if (ok) {
          kept.push_back(raw_samples[k]);
        }
      }
      if (static_cast<int>(kept.size()) < min_cols) {
        continue;
      }

      std::vector<float> zs;
      zs.reserve(kept.size());
      for (const auto & pt : kept) {
        zs.push_back(static_cast<float>(pt.z_m));
      }
      const double med_z = static_cast<double>(medianSmall(zs));
      const size_t union_len = cl.scanlines.size() + cr.scanlines.size() - common_count;
      const double iou = static_cast<double>(common_count) / static_cast<double>(std::max<size_t>(1, union_len));

      std::vector<float> ds_copy(ds_valid.size());
      for (size_t k = 0; k < ds_valid.size(); ++k) {
        ds_copy[k] = static_cast<float>(ds_valid[k]);
      }
      const double med_disp = static_cast<double>(medianSmall(ds_copy));

      double disp_sq_sum = 0.0;
      for (double d : ds_valid) {
        const double diff = d - med_disp;
        disp_sq_sum += diff * diff;
      }
      const double disp_std = std::sqrt(disp_sq_sum / static_cast<double>(ds_valid.size()));

      const double s_span = static_cast<double>(std::max(1, last_s - first_s));
      const double slope_l = (last_pl - first_pl) / s_span;
      const double slope_r = (last_pr - first_pr) / s_span;
      const double slope_diff = std::abs(slope_l - slope_r);

      const double score = std::max(
        1.0,
        static_cast<double>(kept.size()) * (0.5 + iou) -
        2.0 * disp_std -
        50.0 * slope_diff -
        0.002 * std::abs(med_disp));
      scored.push_back({score, il, ir, med_z, std::move(kept)});
    }
  }

  if (scored.empty()) {
    return out;
  }

  // Exact maximum-weight 1-to-1 bipartite matching (Hungarian algorithm) prevents
  // parallel-stripe shift-by-one local optima when multiple curves share similar lengths.
  const size_t n_l = curves_l.size();
  const size_t n_r = curves_r.size();
  const size_t n_dim = std::max(n_l, n_r);

  if (n_dim <= 96) {
    std::vector<std::vector<double>> weight(n_dim, std::vector<double>(n_dim, 0.0));
    std::vector<std::vector<int>> pair_idx(n_dim, std::vector<int>(n_dim, -1));
    double max_w = 0.0;
    for (size_t idx = 0; idx < scored.size(); ++idx) {
      const auto & m = scored[idx];
      if (m.score > weight[m.idx_l][m.idx_r]) {
        weight[m.idx_l][m.idx_r] = m.score;
        pair_idx[m.idx_l][m.idx_r] = static_cast<int>(idx);
        max_w = std::max(max_w, m.score);
      }
    }

    // Convert maximization to minimization: cost[i][j] = max_w - weight[i][j]
    const int n = static_cast<int>(n_dim);
    const double INF = 1e18;
    std::vector<double> u(n + 1, 0.0), v(n + 1, 0.0);
    std::vector<int> p(n + 1, 0), way(n + 1, 0);

    for (int i = 1; i <= n; ++i) {
      p[0] = i;
      int j0 = 0;
      std::vector<double> minv(n + 1, INF);
      std::vector<bool> used(n + 1, false);
      do {
        used[j0] = true;
        const int i0 = p[j0];
        double delta = INF;
        int j1 = 0;
        for (int j = 1; j <= n; ++j) {
          if (!used[j]) {
            const double cur = (max_w - weight[i0 - 1][j - 1]) - u[i0] - v[j];
            if (cur < minv[j]) {
              minv[j] = cur;
              way[j] = j0;
            }
            if (minv[j] < delta) {
              delta = minv[j];
              j1 = j;
            }
          }
        }
        for (int j = 0; j <= n; ++j) {
          if (used[j]) {
            u[p[j]] += delta;
            v[j] -= delta;
          } else {
            minv[j] -= delta;
          }
        }
        j0 = j1;
      } while (p[j0] != 0);
      do {
        const int j1 = way[j0];
        p[j0] = p[j1];
        j0 = j1;
      } while (j0 != 0);
    }

    std::vector<int> chosen_pair(n_l, -1);
    for (int j = 1; j <= n; ++j) {
      if (p[j] > 0) {
        const int il = p[j] - 1;
        const int ir = j - 1;
        if (il < static_cast<int>(n_l) && ir < static_cast<int>(n_r) && pair_idx[il][ir] >= 0) {
          chosen_pair[il] = ir;
        }
      }
    }

    // 2-opt epipolar ordering pass: if two non-crossing curves swap vertical order
    // between Left and Right views (due to 1-px crossing jitter), unswap them.
    auto minMaxDiff = [](const LaserCurve & a, const LaserCurve & b, double & min_d, double & max_d) -> int {
      size_t pa = 0, pb = 0;
      int cnt = 0;
      min_d = 1e9;
      max_d = -1e9;
      while (pa < a.scanlines.size() && pb < b.scanlines.size()) {
        if (a.scanlines[pa] < b.scanlines[pb]) {
          ++pa;
        } else if (b.scanlines[pb] < a.scanlines[pa]) {
          ++pb;
        } else {
          const double d = static_cast<double>(a.positions[pa] - b.positions[pb]);
          min_d = std::min(min_d, d);
          max_d = std::max(max_d, d);
          ++cnt;
          ++pa;
          ++pb;
        }
      }
      return cnt;
    };

    bool changed = true;
    for (int pass = 0; pass < 32 && changed; ++pass) {
      changed = false;
      for (size_t i1 = 0; i1 < n_l; ++i1) {
        const int j1 = chosen_pair[i1];
        if (j1 < 0) {
          continue;
        }
        for (size_t i2 = i1 + 1; i2 < n_l; ++i2) {
          const int j2 = chosen_pair[i2];
          if (j2 < 0) {
            continue;
          }
          if (pair_idx[i1][j2] < 0 || pair_idx[i2][j1] < 0) {
            continue;
          }
          double min_l = 0, max_l = 0, min_r = 0, max_r = 0;
          const int cl_cnt = minMaxDiff(curves_l[i1], curves_l[i2], min_l, max_l);
          const int cr_cnt = minMaxDiff(curves_r[j1], curves_r[j2], min_r, max_r);
          if (cl_cnt < min_cols || cr_cnt < min_cols) {
            continue;
          }
          const bool l_strict_above = (max_l < -2.0);
          const bool l_strict_below = (min_l > 2.0);
          const bool r_strict_above = (max_r < -2.0);
          const bool r_strict_below = (min_r > 2.0);
          if ((l_strict_above && r_strict_below) || (l_strict_below && r_strict_above)) {
            chosen_pair[i1] = j2;
            chosen_pair[i2] = j1;
            changed = true;
          }
        }
      }
    }

    for (size_t il = 0; il < n_l; ++il) {
      const int ir = chosen_pair[il];
      if (ir >= 0) {
        const int sidx = pair_idx[il][ir];
        if (sidx >= 0) {
          const auto & m = scored[sidx];
          out.insert(out.end(), m.pts.begin(), m.pts.end());
        }
      }
    }
    return out;
  }

  std::sort(scored.begin(), scored.end(), [](const ScoredMatch & a, const ScoredMatch & b) {
    return a.score > b.score;
  });

  std::vector<bool> used_l(n_l, false);
  std::vector<bool> used_r(n_r, false);
  const int ambig_min_len = static_cast<int>(std::lround(18.0 * scale));

  for (size_t idx = 0; idx < scored.size(); ++idx) {
    const auto & m = scored[idx];
    if (used_l[m.idx_l] || used_r[m.idx_r]) {
      continue;
    }

    bool skip_ambig = false;
    for (size_t j = idx + 1; j < scored.size(); ++j) {
      const auto & alt = scored[j];
      if (used_l[alt.idx_l] || used_r[alt.idx_r]) {
        continue;
      }
      if (alt.score < 0.80 * m.score) {
        break;
      }
      if ((alt.idx_l == m.idx_l || alt.idx_r == m.idx_r) &&
          std::abs(alt.med_z - m.med_z) > 0.010 &&
          static_cast<int>(m.pts.size()) < ambig_min_len)
      {
        skip_ambig = true;
        break;
      }
    }
    if (skip_ambig) {
      continue;
    }

    used_l[m.idx_l] = true;
    used_r[m.idx_r] = true;
    out.insert(out.end(), m.pts.begin(), m.pts.end());
  }

  return out;
}

std::vector<LaserPoint3D> matchLaserCurves1to1(
  const std::vector<LaserCurve> & curves_l,
  const std::vector<LaserCurve> & curves_r,
  const StereoCalibration & calib,
  int width,
  int height,
  const LaserCoreConfig & cfg)
{
  const auto matches = matchLaserCurveCorrespondences(curves_l, curves_r, calib, width, height, cfg);
  std::vector<LaserPoint3D> out;
  out.reserve(matches.size());
  for (const auto & s : matches) {
    out.push_back({
      static_cast<float>(s.x_m),
      static_cast<float>(s.y_m),
      static_cast<float>(s.z_m),
      255.0f,
      50, 180, 255, false
    });
  }
  return out;
}

std::vector<LaserPoint3D> matchLaserPeaksEpipolarDP(
  const std::vector<LaserPeak> & peaks_l,
  const std::vector<LaserPeak> & peaks_r,
  const StereoCalibration & calib,
  int width,
  int height,
  const LaserCoreConfig & cfg)
{
  std::vector<LaserPoint3D> out;
  if (peaks_l.empty() || peaks_r.empty()) {
    return out;
  }

  const bool vertical = calib.isVerticalBaseline();
  const int num_scanlines = vertical ? width : height;
  const auto [d_lo, d_hi] = calib.disparityBounds(width, height, cfg.min_depth_m, cfg.max_depth_m);

  std::vector<std::vector<const LaserPeak *>> by_scan_l(num_scanlines), by_scan_r(num_scanlines);
  for (const auto & p : peaks_l) {
    if (p.scanline >= 0 && p.scanline < num_scanlines) {
      by_scan_l[p.scanline].push_back(&p);
    }
  }
  for (const auto & p : peaks_r) {
    if (p.scanline >= 0 && p.scanline < num_scanlines) {
      by_scan_r[p.scanline].push_back(&p);
    }
  }

  auto by_pos = [](const LaserPeak * a, const LaserPeak * b) {
    return a->pos_sub < b->pos_sub;
  };

  for (int s = 0; s < num_scanlines; ++s) {
    auto & pl = by_scan_l[s];
    auto & pr = by_scan_r[s];
    if (pl.empty() || pr.empty()) {
      continue;
    }
    std::sort(pl.begin(), pl.end(), by_pos);
    std::sort(pr.begin(), pr.end(), by_pos);

    const size_t nl = pl.size();
    const size_t nr = pr.size();
    const double skip_pen = 1.0;

    // Monotone DP maximizing matched count minus normalized response mismatch
    std::vector<double> dp((nl + 1) * (nr + 1), 0.0);
    std::vector<uint8_t> choice((nl + 1) * (nr + 1), 0);  // 1=skip L, 2=skip R, 3=match

    for (size_t i = 1; i <= nl; ++i) {
      dp[i * (nr + 1)] = -skip_pen * static_cast<double>(i);
      choice[i * (nr + 1)] = 1;
    }
    for (size_t j = 1; j <= nr; ++j) {
      dp[j] = -skip_pen * static_cast<double>(j);
      choice[j] = 2;
    }

    for (size_t i = 1; i <= nl; ++i) {
      for (size_t j = 1; j <= nr; ++j) {
        const size_t idx = i * (nr + 1) + j;
        double best = dp[(i - 1) * (nr + 1) + j] - skip_pen;
        uint8_t act = 1;

        const double c_skip_r = dp[i * (nr + 1) + (j - 1)] - skip_pen;
        if (c_skip_r > best) {
          best = c_skip_r;
          act = 2;
        }

        const double disp = static_cast<double>(pl[i - 1]->pos_sub - pr[j - 1]->pos_sub);
        if (disp >= d_lo && disp <= d_hi) {
          const double r_l = static_cast<double>(pl[i - 1]->response);
          const double r_r = static_cast<double>(pr[j - 1]->response);
          const double r_diff = std::abs(r_l - r_r) / std::max({r_l, r_r, 1.0});
          const double match_gain = 3.0 - 1.5 * r_diff;
          const double c_match = dp[(i - 1) * (nr + 1) + (j - 1)] + match_gain;
          if (c_match > best) {
            best = c_match;
            act = 3;
          }
        }
        dp[idx] = best;
        choice[idx] = act;
      }
    }

    // Backtrack matched pairs
    size_t i = nl, j = nr;
    while (i > 0 && j > 0) {
      const uint8_t act = choice[i * (nr + 1) + j];
      if (act == 3) {
        const double pos_l = static_cast<double>(pl[i - 1]->pos_sub);
        const double pos_r = static_cast<double>(pr[j - 1]->pos_sub);
        const double disp = pos_l - pos_r;
        const double u = vertical ? static_cast<double>(s) : pos_l;
        const double v = vertical ? pos_l : static_cast<double>(s);
        double xm = 0.0, ym = 0.0, zm = 0.0;
        if (calib.triangulateQ(u, v, disp, width, height, xm, ym, zm) &&
            zm >= cfg.min_depth_m && zm <= cfg.max_depth_m)
        {
          out.push_back({
            static_cast<float>(xm),
            static_cast<float>(ym),
            static_cast<float>(zm),
            pl[i - 1]->response,
            50, 180, 255, false
          });
        }
        --i;
        --j;
      } else if (act == 1) {
        --i;
      } else {
        --j;
      }
    }
  }

  return out;
}

std::vector<Point3D> matchStereoMarkers(
  const std::vector<Marker2D> & markers_l,
  const std::vector<Marker2D> & markers_r,
  const StereoCalibration & calib,
  int width,
  int height,
  double z_min_m,
  double z_max_m)
{
  std::vector<Point3D> out;
  if (markers_l.empty() || markers_r.empty()) {
    return out;
  }

  const double scale = static_cast<double>(std::max(width, 1)) / 800.0;
  const bool vertical = calib.isVerticalBaseline();
  const auto [d_lo, d_hi] = calib.disparityBounds(width, height, z_min_m, z_max_m);

  struct MarkerPair {
    size_t il;
    size_t ir;
    double xl;
    double yl;
    double disp;
    double ortho_err;
  };
  std::vector<MarkerPair> pairs;

  for (size_t i = 0; i < markers_l.size(); ++i) {
    for (size_t j = 0; j < markers_r.size(); ++j) {
      const double dx = static_cast<double>(markers_l[i].x - markers_r[j].x);
      const double dy = static_cast<double>(markers_l[i].y - markers_r[j].y);
      const double ortho_err = std::abs(vertical ? dx : dy);
      const double disp = vertical ? dy : dx;
      const double al = static_cast<double>(markers_l[i].area);
      const double ar = static_cast<double>(markers_r[j].area);
      const double ratio = std::max(al, ar) / std::max(std::min(al, ar), 1.0);
      if (ortho_err <= 5.5 * scale && disp >= d_lo && disp <= d_hi && ratio <= 5.5) {
        pairs.push_back({i, j, markers_l[i].x, markers_l[i].y, disp, ortho_err});
      }
    }
  }

  if (pairs.size() < 3) {
    return out;
  }

  // Primary path: seeded RANSAC fitting disparity plane disp = a*x + b*y + c
  std::vector<size_t> best_inliers;
  if (pairs.size() >= 4) {
    uint32_t rng = 42u;
    const size_t n_p = pairs.size();
    const size_t max_iters = std::min<size_t>(600, n_p * n_p);
    const double thresh_px = 18.0 * scale;

    for (size_t it = 0; it < max_iters; ++it) {
      const size_t i0 = lcgNext(rng) % n_p;
      const size_t i1 = lcgNext(rng) % n_p;
      const size_t i2 = lcgNext(rng) % n_p;
      if (i0 == i1 || i0 == i2 || i1 == i2) {
        continue;
      }
      if (pairs[i0].il == pairs[i1].il || pairs[i0].il == pairs[i2].il || pairs[i1].il == pairs[i2].il ||
          pairs[i0].ir == pairs[i1].ir || pairs[i0].ir == pairs[i2].ir || pairs[i1].ir == pairs[i2].ir)
      {
        continue;
      }

      // Solve 3x3 linear system [x y 1] * [a b c]^T = disp via Cramer's rule
      const double x0 = pairs[i0].xl, y0 = pairs[i0].yl, z0 = pairs[i0].disp;
      const double x1 = pairs[i1].xl, y1 = pairs[i1].yl, z1 = pairs[i1].disp;
      const double x2 = pairs[i2].xl, y2 = pairs[i2].yl, z2 = pairs[i2].disp;

      const double det = x0 * (y1 - y2) - y0 * (x1 - x2) + (x1 * y2 - x2 * y1);
      if (std::abs(det) < 1e-3) {
        continue;
      }
      const double a = (z0 * (y1 - y2) - y0 * (z1 - z2) + (z1 * y2 - z2 * y1)) / det;
      const double b = (x0 * (z1 - z2) - z0 * (x1 - x2) + (x1 * z2 - x2 * z1)) / det;
      const double c = (x0 * (y1 * z2 - y2 * z1) - y0 * (x1 * z2 - x2 * z1) + z0 * (x1 * y2 - x2 * y1)) / det;

      std::vector<size_t> inl;
      for (size_t k = 0; k < n_p; ++k) {
        const double pred = a * pairs[k].xl + b * pairs[k].yl + c;
        if (std::abs(pred - pairs[k].disp) <= thresh_px) {
          inl.push_back(k);
        }
      }
      if (inl.size() > best_inliers.size()) {
        best_inliers = std::move(inl);
      }
    }
  }

  std::vector<std::pair<double, size_t>> cands;
  if (best_inliers.size() >= 4) {
    cands.reserve(best_inliers.size());
    for (size_t k : best_inliers) {
      cands.emplace_back(pairs[k].ortho_err, k);
    }
  } else {
    // Fallback: densest disparity cluster within +-120*scale px
    const double win = 120.0 * scale;
    double best_med = pairs[0].disp;
    size_t best_cnt = 0;
    for (const auto & p0 : pairs) {
      std::vector<float> ds_in;
      for (const auto & p : pairs) {
        if (std::abs(p.disp - p0.disp) <= win) {
          ds_in.push_back(static_cast<float>(p.disp));
        }
      }
      if (ds_in.size() > best_cnt) {
        best_cnt = ds_in.size();
        best_med = static_cast<double>(medianSmall(ds_in));
      }
    }
    for (size_t k = 0; k < pairs.size(); ++k) {
      const double dd = std::abs(pairs[k].disp - best_med);
      if (dd <= win) {
        cands.emplace_back(pairs[k].ortho_err * 20.0 + dd * 0.15, k);
      }
    }
  }

  std::sort(cands.begin(), cands.end(), [](const auto & a, const auto & b) {
    return a.first < b.first;
  });

  std::vector<bool> used_l(markers_l.size(), false);
  std::vector<bool> used_r(markers_r.size(), false);
  std::vector<float> matched_disps;
  for (const auto & [cost, k] : cands) {
    (void)cost;
    const auto & p = pairs[k];
    if (used_l[p.il] || used_r[p.ir]) {
      continue;
    }
    used_l[p.il] = true;
    used_r[p.ir] = true;
    matched_disps.push_back(static_cast<float>(p.disp));

    double xm = 0.0, ym = 0.0, zm = 0.0;
    if (calib.triangulateQ(p.xl, p.yl, p.disp, width, height, xm, ym, zm) &&
        zm >= z_min_m && zm <= z_max_m)
    {
      out.push_back({xm, ym, zm});
    }
  }

  // Second pass: recover non-coplanar 3D markers whose endpoints remained unmatched
  if (best_inliers.size() >= 4 && !matched_disps.empty()) {
    const double med_disp = static_cast<double>(medianSmall(matched_disps));
    const double win = 120.0 * scale;
    std::vector<std::pair<double, size_t>> rem;
    for (size_t k = 0; k < pairs.size(); ++k) {
      const auto & p = pairs[k];
      if (!used_l[p.il] && !used_r[p.ir] && std::abs(p.disp - med_disp) <= win) {
        rem.emplace_back(p.ortho_err * 20.0 + std::abs(p.disp - med_disp) * 0.15, k);
      }
    }
    std::sort(rem.begin(), rem.end(), [](const auto & a, const auto & b) {
      return a.first < b.first;
    });
    for (const auto & [cost, k] : rem) {
      (void)cost;
      const auto & p = pairs[k];
      if (used_l[p.il] || used_r[p.ir]) {
        continue;
      }
      used_l[p.il] = true;
      used_r[p.ir] = true;
      double xm = 0.0, ym = 0.0, zm = 0.0;
      if (calib.triangulateQ(p.xl, p.yl, p.disp, width, height, xm, ym, zm) &&
          zm >= z_min_m && zm <= z_max_m)
      {
        out.push_back({xm, ym, zm});
      }
    }
  }
  return out;
}

std::vector<uint16_t> cleanFullFieldDepthU16(
  const uint16_t * depth_in,
  int width,
  int height,
  double depth_scale_m,
  double z_min_m,
  double z_max_m,
  double edge_thresh_m)
{
  const int n = width * height;
  std::vector<uint16_t> out(n, 0);
  if (depth_in == nullptr || width <= 2 || height <= 2 || depth_scale_m <= 0.0) {
    return out;
  }

  const uint16_t lo = static_cast<uint16_t>(std::max<long>(1, std::lround(z_min_m / depth_scale_m)));
  const uint16_t hi = static_cast<uint16_t>(std::min<long>(65535, std::lround(z_max_m / depth_scale_m)));
  const int32_t edge_thresh_u = std::max<int32_t>(1, static_cast<int32_t>(std::lround(edge_thresh_m / depth_scale_m)));

  std::vector<uint8_t> keep(n, 0);
  size_t keep_cnt = 0;

  for (int y = 0; y < height; ++y) {
    for (int x = 0; x < width; ++x) {
      const uint16_t d = depth_in[y * width + x];
      if (d < lo || d > hi) {
        continue;
      }
      int nb_cnt = 0;
      uint16_t local_max = 0;
      uint16_t local_min = 65535;
      for (int dy = -1; dy <= 1; ++dy) {
        const int ny = y + dy;
        if (ny < 0 || ny >= height) {
          continue;
        }
        for (int dx = -1; dx <= 1; ++dx) {
          const int nx = x + dx;
          if (nx < 0 || nx >= width) {
            continue;
          }
          const uint16_t nv = depth_in[ny * width + nx];
          if (nv >= lo && nv <= hi) {
            ++nb_cnt;
            local_max = std::max(local_max, nv);
            local_min = std::min(local_min, nv);
          }
        }
      }
      if (nb_cnt >= 4 && (static_cast<int32_t>(local_max) - static_cast<int32_t>(local_min)) <= edge_thresh_u) {
        keep[y * width + x] = 1;
        ++keep_cnt;
      }
    }
  }

  if (keep_cnt == 0) {
    return out;
  }

  // 3x3 masked bilateral smoothing (range sigma = 2.5 mm)
  const double sigma_r_units = 0.0025 / depth_scale_m;
  const double inv_2sr2 = 1.0 / (2.0 * sigma_r_units * sigma_r_units);

  for (int y = 0; y < height; ++y) {
    for (int x = 0; x < width; ++x) {
      const int idx = y * width + x;
      if (!keep[idx]) {
        continue;
      }
      const double dc = static_cast<double>(depth_in[idx]);
      double w_sum = 0.0;
      double v_sum = 0.0;
      for (int dy = -1; dy <= 1; ++dy) {
        const int ny = y + dy;
        if (ny < 0 || ny >= height) {
          continue;
        }
        const double wy = (dy == 0) ? 1.0 : 0.75;
        for (int dx = -1; dx <= 1; ++dx) {
          const int nx = x + dx;
          if (nx < 0 || nx >= width) {
            continue;
          }
          const int nidx = ny * width + nx;
          if (!keep[nidx]) {
            continue;
          }
          const double ws = wy * ((dx == 0) ? 1.0 : 0.75);
          const double dn = static_cast<double>(depth_in[nidx]);
          const double diff = dn - dc;
          const double w = ws * std::exp(-(diff * diff) * inv_2sr2);
          w_sum += w;
          v_sum += w * dn;
        }
      }
      if (w_sum > 1e-6) {
        const long val = std::lround(v_sum / w_sum);
        out[idx] = static_cast<uint16_t>(std::max<long>(0, std::min<long>(65535, val)));
      }
    }
  }
  return out;
}

void registerDepthToRgb(
  const float * depth_m_in,
  int depth_w,
  int depth_h,
  double fx_d,
  double fy_d,
  double cx_d,
  double cy_d,
  const Mat3x3 & r_depth_to_rgb,
  const Vec3 & t_depth_to_rgb_m,
  int rgb_w,
  int rgb_h,
  double fx_r,
  double fy_r,
  double cx_r,
  double cy_r,
  int splat_radius,
  std::vector<float> & depth_m_out)
{
  depth_m_out.assign(static_cast<size_t>(rgb_w) * static_cast<size_t>(rgb_h), 0.0f);
  if (depth_m_in == nullptr || depth_w <= 0 || depth_h <= 0 || rgb_w <= 0 || rgb_h <= 0) {
    return;
  }

  const double inv_fx_d = 1.0 / std::max(fx_d, 1e-9);
  const double inv_fy_d = 1.0 / std::max(fy_d, 1e-9);
  const int rad = std::max(0, std::min(2, splat_radius));

  for (int v = 0; v < depth_h; ++v) {
    const double yn = (static_cast<double>(v) - cy_d) * inv_fy_d;
    for (int u = 0; u < depth_w; ++u) {
      const float z_d_f = depth_m_in[v * depth_w + u];
      if (!std::isfinite(z_d_f) || z_d_f <= 0.0f) {
        continue;
      }
      const double zd = static_cast<double>(z_d_f);
      const double xd = (static_cast<double>(u) - cx_d) * inv_fx_d * zd;
      const double yd = yn * zd;

      const double xr = r_depth_to_rgb[0] * xd + r_depth_to_rgb[1] * yd + r_depth_to_rgb[2] * zd + t_depth_to_rgb_m[0];
      const double yr = r_depth_to_rgb[3] * xd + r_depth_to_rgb[4] * yd + r_depth_to_rgb[5] * zd + t_depth_to_rgb_m[1];
      const double zr = r_depth_to_rgb[6] * xd + r_depth_to_rgb[7] * yd + r_depth_to_rgb[8] * zd + t_depth_to_rgb_m[2];
      if (zr <= 0.01) {
        continue;
      }

      const int ur = static_cast<int>(std::lround((xr / zr) * fx_r + cx_r));
      const int vr = static_cast<int>(std::lround((yr / zr) * fy_r + cy_r));
      const float zr_f = static_cast<float>(zr);

      for (int dv = -rad; dv <= rad; ++dv) {
        const int py = vr + dv;
        if (py < 0 || py >= rgb_h) {
          continue;
        }
        for (int du = -rad; du <= rad; ++du) {
          const int px = ur + du;
          if (px < 0 || px >= rgb_w) {
            continue;
          }
          float & cur = depth_m_out[py * rgb_w + px];
          if (cur <= 0.0f || zr_f < cur) {
            cur = zr_f;
          }
        }
      }
    }
  }
}

}  // namespace metrox_ros2

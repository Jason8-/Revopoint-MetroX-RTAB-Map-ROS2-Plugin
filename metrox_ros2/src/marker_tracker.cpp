#include "metrox_ros2/marker_tracker.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numeric>

namespace metrox_ros2 {

namespace {

inline double dist3(const Point3D & a, const Point3D & b) {
  const double dx = a.x - b.x;
  const double dy = a.y - b.y;
  const double dz = a.z - b.z;
  return std::sqrt(dx * dx + dy * dy + dz * dz);
}

inline Point3D transformPt(const Mat3x3 & r, const Vec3 & t, const Point3D & p) {
  return {
    r[0] * p.x + r[1] * p.y + r[2] * p.z + t[0],
    r[3] * p.x + r[4] * p.y + r[5] * p.z + t[1],
    r[6] * p.x + r[7] * p.y + r[8] * p.z + t[2],
  };
}

inline double det3(const Mat3x3 & m) {
  return m[0] * (m[4] * m[8] - m[5] * m[7]) -
         m[1] * (m[3] * m[8] - m[5] * m[6]) +
         m[2] * (m[3] * m[7] - m[4] * m[6]);
}

/// Jacobi eigendecomposition of symmetric 3x3 matrix B = V * diag(eval) * V^T.
void jacobiSymmetric3x3(const Mat3x3 & b_in, Vec3 & evals, Mat3x3 & v_out) {
  Mat3x3 a = b_in;
  v_out = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};

  for (int iter = 0; iter < 40; ++iter) {
    int p = 0, q = 1;
    double max_off = std::abs(a[1]);
    if (std::abs(a[2]) > max_off) {
      max_off = std::abs(a[2]);
      p = 0;
      q = 2;
    }
    if (std::abs(a[5]) > max_off) {
      max_off = std::abs(a[5]);
      p = 1;
      q = 2;
    }
    if (max_off < 1e-15) {
      break;
    }

    const double app = a[p * 3 + p];
    const double aqq = a[q * 3 + q];
    const double apq = a[p * 3 + q];
    const double tau = (aqq - app) / (2.0 * apq);
    const double t = (tau >= 0.0)
                       ? (1.0 / (tau + std::sqrt(1.0 + tau * tau)))
                       : (-1.0 / (-tau + std::sqrt(1.0 + tau * tau)));
    const double c = 1.0 / std::sqrt(1.0 + t * t);
    const double s = t * c;

    a[p * 3 + p] = app - t * apq;
    a[q * 3 + q] = aqq + t * apq;
    a[p * 3 + q] = 0.0;
    a[q * 3 + p] = 0.0;

    for (int r = 0; r < 3; ++r) {
      if (r != p && r != q) {
        const double arp = a[r * 3 + p];
        const double arq = a[r * 3 + q];
        a[r * 3 + p] = a[p * 3 + r] = c * arp - s * arq;
        a[r * 3 + q] = a[q * 3 + r] = s * arp + c * arq;
      }
      const double vrp = v_out[r * 3 + p];
      const double vrq = v_out[r * 3 + q];
      v_out[r * 3 + p] = c * vrp - s * vrq;
      v_out[r * 3 + q] = s * vrp + c * vrq;
    }
  }

  // Sort eigenvalues descending
  std::array<int, 3> ord{0, 1, 2};
  std::array<double, 3> raw_eval{a[0], a[4], a[8]};
  std::sort(ord.begin(), ord.end(), [&](int i, int j) {
    return raw_eval[i] > raw_eval[j];
  });

  Mat3x3 v_sorted{};
  for (int col = 0; col < 3; ++col) {
    evals[col] = raw_eval[ord[col]];
    for (int row = 0; row < 3; ++row) {
      v_sorted[row * 3 + col] = v_out[row * 3 + ord[col]];
    }
  }
  v_out = v_sorted;
}

}  // namespace

bool kabschRigidTransform(
  const std::vector<Point3D> & src_pts,
  const std::vector<Point3D> & dst_pts,
  Mat3x3 & r_out,
  Vec3 & t_out)
{
  const size_t n = src_pts.size();
  if (n < 3 || n != dst_pts.size()) {
    return false;
  }

  Point3D cs{}, cd{};
  for (size_t i = 0; i < n; ++i) {
    cs.x += src_pts[i].x;
    cs.y += src_pts[i].y;
    cs.z += src_pts[i].z;
    cd.x += dst_pts[i].x;
    cd.y += dst_pts[i].y;
    cd.z += dst_pts[i].z;
  }
  const double inv_n = 1.0 / static_cast<double>(n);
  cs.x *= inv_n;
  cs.y *= inv_n;
  cs.z *= inv_n;
  cd.x *= inv_n;
  cd.y *= inv_n;
  cd.z *= inv_n;

  // Covariance H = sum (src - cs) * (dst - cd)^T (note: Kabsch solves dst ~ R * src + t via H = sum dst'*src'^T)
  Mat3x3 h{};
  for (size_t i = 0; i < n; ++i) {
    const double sx = src_pts[i].x - cs.x;
    const double sy = src_pts[i].y - cs.y;
    const double sz = src_pts[i].z - cs.z;
    const double dx = dst_pts[i].x - cd.x;
    const double dy = dst_pts[i].y - cd.y;
    const double dz = dst_pts[i].z - cd.z;

    h[0] += dx * sx;
    h[1] += dx * sy;
    h[2] += dx * sz;
    h[3] += dy * sx;
    h[4] += dy * sy;
    h[5] += dy * sz;
    h[6] += dz * sx;
    h[7] += dz * sy;
    h[8] += dz * sz;
  }

  // B = H^T * H
  Mat3x3 b{};
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      b[r * 3 + c] = h[0 * 3 + r] * h[0 * 3 + c] +
                     h[1 * 3 + r] * h[1 * 3 + c] +
                     h[2 * 3 + r] * h[2 * 3 + c];
    }
  }

  Vec3 evals{};
  Mat3x3 v{};
  jacobiSymmetric3x3(b, evals, v);

  if (evals[0] <= 1e-18 || evals[1] <= 1e-18) {
    // Collinear or degenerate points
    return false;
  }

  // Ensure V is right-handed
  if (det3(v) < 0.0) {
    v[2] = -v[2];
    v[5] = -v[5];
    v[8] = -v[8];
  }

  auto colV = [&](int c) -> Vec3 {
    return {v[c], v[3 + c], v[6 + c]};
  };
  auto normVec = [](Vec3 & x) -> bool {
    const double l = std::sqrt(x[0] * x[0] + x[1] * x[1] + x[2] * x[2]);
    if (l <= 1e-12) {
      return false;
    }
    x[0] /= l;
    x[1] /= l;
    x[2] /= l;
    return true;
  };
  auto crossVec = [](const Vec3 & a, const Vec3 & b_v) -> Vec3 {
    return {
      a[1] * b_v[2] - a[2] * b_v[1],
      a[2] * b_v[0] - a[0] * b_v[2],
      a[0] * b_v[1] - a[1] * b_v[0],
    };
  };

  Vec3 u0 = mat3MulVec(h, colV(0));
  if (!normVec(u0)) {
    return false;
  }

  Vec3 u1 = mat3MulVec(h, colV(1));
  const double dot01 = u0[0] * u1[0] + u0[1] * u1[1] + u0[2] * u1[2];
  u1[0] -= dot01 * u0[0];
  u1[1] -= dot01 * u0[1];
  u1[2] -= dot01 * u0[2];
  if (!normVec(u1)) {
    return false;
  }

  Vec3 u2{};
  if (evals[2] > 1e-14 * evals[0]) {
    u2 = mat3MulVec(h, colV(2));
    const double d02 = u0[0] * u2[0] + u0[1] * u2[1] + u0[2] * u2[2];
    const double d12 = u1[0] * u2[0] + u1[1] * u2[1] + u1[2] * u2[2];
    u2[0] -= d02 * u0[0] + d12 * u1[0];
    u2[1] -= d02 * u0[1] + d12 * u1[1];
    u2[2] -= d02 * u0[2] + d12 * u1[2];
    if (!normVec(u2)) {
      u2 = crossVec(u0, u1);
    }
  } else {
    // Coplanar (rank-2) marker set: complete right-handed basis
    u2 = crossVec(u0, u1);
  }

  Mat3x3 u{
    u0[0], u1[0], u2[0],
    u0[1], u1[1], u2[1],
    u0[2], u1[2], u2[2],
  };

  if (det3(u) < 0.0) {
    u[2] = -u[2];
    u[5] = -u[5];
    u[8] = -u[8];
  }

  r_out = mat3MulTransposeB(u, v);
  const Vec3 r_cs = mat3MulVec(r_out, {cs.x, cs.y, cs.z});
  t_out = {cd.x - r_cs[0], cd.y - r_cs[1], cd.z - r_cs[2]};
  return true;
}

double rotationStepDegrees(const Mat3x3 & r_a, const Mat3x3 & r_b) {
  const Mat3x3 d = mat3MulTransposeB(r_a, r_b);
  const double tr = d[0] + d[4] + d[8];
  const double cos_a = std::max(-1.0, std::min(1.0, 0.5 * (tr - 1.0)));
  return std::acos(cos_a) * (180.0 / M_PI);
}

MarkerAlignmentResult alignMarkersRansac(
  const std::vector<Point3D> & src,
  const std::vector<Point3D> & ref,
  const Mat3x3 & init_r,
  const Vec3 & init_t,
  bool has_init,
  double inlier_thresh_m,
  double max_step_deg)
{
  MarkerAlignmentResult best;
  if (src.size() < 3 || ref.size() < 3) {
    return best;
  }

  const size_t ns = src.size();
  const size_t nr = ref.size();
  const double min_edge = 0.008;  // 8 mm minimum triangle leg
  const double edge_tol = std::max(0.002, inlier_thresh_m * 1.25);

  auto evaluatePose = [&](const Mat3x3 & r, const Vec3 & t) {
    if (has_init && rotationStepDegrees(init_r, r) > max_step_deg) {
      return;
    }
    std::vector<std::pair<size_t, size_t>> matches;
    std::vector<bool> ref_used(nr, false);

    // Greedy nearest-neighbor matching within inlier_thresh_m
    struct PairCand {
      double dist;
      size_t is;
      size_t ir;
    };
    std::vector<PairCand> cands;
    for (size_t i = 0; i < ns; ++i) {
      const Point3D tp = transformPt(r, t, src[i]);
      for (size_t j = 0; j < nr; ++j) {
        const double d = dist3(tp, ref[j]);
        if (d <= inlier_thresh_m) {
          cands.push_back({d, i, j});
        }
      }
    }
    std::sort(cands.begin(), cands.end(), [](const PairCand & a, const PairCand & b) {
      return a.dist < b.dist;
    });
    std::vector<bool> src_used(ns, false);
    double sum_sq = 0.0;
    for (const auto & c : cands) {
      if (src_used[c.is] || ref_used[c.ir]) {
        continue;
      }
      src_used[c.is] = true;
      ref_used[c.ir] = true;
      matches.emplace_back(c.is, c.ir);
      sum_sq += c.dist * c.dist;
    }
    const int cnt = static_cast<int>(matches.size());
    if (cnt < 3) {
      return;
    }
    const double rmse = std::sqrt(sum_sq / static_cast<double>(cnt));
    if (cnt > best.inliers || (cnt == best.inliers && (!best.ok || rmse < best.rmse_m))) {
      // Refine via Kabsch over all matched inliers
      std::vector<Point3D> ms, mr;
      ms.reserve(cnt);
      mr.reserve(cnt);
      for (const auto & [is, ir] : matches) {
        ms.push_back(src[is]);
        mr.push_back(ref[ir]);
      }
      Mat3x3 r_ref{};
      Vec3 t_ref{};
      if (kabschRigidTransform(ms, mr, r_ref, t_ref)) {
        if (has_init && rotationStepDegrees(init_r, r_ref) > max_step_deg) {
          return;
        }
        double ref_sq = 0.0;
        for (int k = 0; k < cnt; ++k) {
          const double d = dist3(transformPt(r_ref, t_ref, ms[k]), mr[k]);
          ref_sq += d * d;
        }
        best.ok = true;
        best.r = r_ref;
        best.t = t_ref;
        best.inliers = cnt;
        best.rmse_m = std::sqrt(ref_sq / static_cast<double>(cnt));
      }
    }
  };

  // Seed with initial pose first when provided
  if (has_init) {
    evaluatePose(init_r, init_t);
  }

  // Deterministic triangle congruence search bounded for real-time performance
  struct TriEdge {
    size_t i;
    size_t j;
    double len;
  };
  std::vector<TriEdge> ref_edges;
  for (size_t i = 0; i < nr; ++i) {
    for (size_t j = i + 1; j < nr; ++j) {
      const double len = dist3(ref[i], ref[j]);
      if (len >= min_edge) {
        ref_edges.push_back({i, j, len});
      }
    }
  }

  const size_t max_src = std::min<size_t>(ns, 18);
  int eval_budget = 600;
  for (size_t s0 = 0; s0 < max_src && eval_budget > 0; ++s0) {
    for (size_t s1 = s0 + 1; s1 < max_src && eval_budget > 0; ++s1) {
      const double d01 = dist3(src[s0], src[s1]);
      if (d01 < min_edge) {
        continue;
      }
      for (size_t s2 = s1 + 1; s2 < max_src && eval_budget > 0; ++s2) {
        const double d02 = dist3(src[s0], src[s2]);
        const double d12 = dist3(src[s1], src[s2]);
        if (d02 < min_edge || d12 < min_edge) {
          continue;
        }

        // Find congruent edges for (s0, s1) in ref
        for (const auto & e01 : ref_edges) {
          if (std::abs(e01.len - d01) > edge_tol) {
            continue;
          }
          // Try both orientations (r0=i, r1=j) and (r0=j, r1=i)
          for (int flip = 0; flip < 2; ++flip) {
            const size_t r0 = flip == 0 ? e01.i : e01.j;
            const size_t r1 = flip == 0 ? e01.j : e01.i;
            for (size_t r2 = 0; r2 < nr && eval_budget > 0; ++r2) {
              if (r2 == r0 || r2 == r1) {
                continue;
              }
              if (std::abs(dist3(ref[r0], ref[r2]) - d02) <= edge_tol &&
                  std::abs(dist3(ref[r1], ref[r2]) - d12) <= edge_tol)
              {
                Mat3x3 r_cand{};
                Vec3 t_cand{};
                if (kabschRigidTransform(
                      {src[s0], src[s1], src[s2]},
                      {ref[r0], ref[r1], ref[r2]},
                      r_cand,
                      t_cand))
                {
                  evaluatePose(r_cand, t_cand);
                  --eval_budget;
                }
              }
            }
          }
        }
      }
    }
  }

  return best;
}

MarkerTracker::MarkerTracker(const Config & cfg) : cfg_(cfg) {}

void MarkerTracker::reset() {
  initialized_ = false;
  r_world_sensor_ = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
  t_world_sensor_ = {0.0, 0.0, 0.0};
  global_markers_.clear();
}

bool MarkerTracker::update(
  const std::vector<Point3D> & frame_markers_sensor,
  Mat3x3 & r_world_sensor_out,
  Vec3 & t_world_sensor_out,
  int & inliers_out,
  double & rmse_m_out)
{
  inliers_out = 0;
  rmse_m_out = 0.0;

  if (!initialized_) {
    if (frame_markers_sensor.size() < 3) {
      return false;
    }
    global_markers_ = frame_markers_sensor;
    initialized_ = true;
    r_world_sensor_ = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
    t_world_sensor_ = {0.0, 0.0, 0.0};
    r_world_sensor_out = r_world_sensor_;
    t_world_sensor_out = t_world_sensor_;
    inliers_out = static_cast<int>(global_markers_.size());
    rmse_m_out = 0.0;
    return true;
  }

  if (frame_markers_sensor.size() < 3) {
    return false;
  }

  const MarkerAlignmentResult res = alignMarkersRansac(
    frame_markers_sensor,
    global_markers_,
    r_world_sensor_,
    t_world_sensor_,
    true,
    cfg_.inlier_thresh_m,
    cfg_.max_step_deg);

  if (!res.ok || res.inliers < 3) {
    return false;
  }

  r_world_sensor_ = res.r;
  t_world_sensor_ = res.t;
  r_world_sensor_out = r_world_sensor_;
  t_world_sensor_out = t_world_sensor_;
  inliers_out = res.inliers;
  rmse_m_out = res.rmse_m;

  // Register newly seen markers into global map when alignment is tight
  if (res.inliers >= 4 && res.rmse_m <= cfg_.inlier_thresh_m * 0.6 &&
      global_markers_.size() < cfg_.max_global_markers)
  {
    for (const auto & mp : frame_markers_sensor) {
      const Point3D wp = transformPt(r_world_sensor_, t_world_sensor_, mp);
      bool close = false;
      for (const auto & gm : global_markers_) {
        if (dist3(wp, gm) <= cfg_.merge_radius_m) {
          close = true;
          break;
        }
      }
      if (!close) {
        global_markers_.push_back(wp);
        if (global_markers_.size() >= cfg_.max_global_markers) {
          break;
        }
      }
    }
  }
  return true;
}

}  // namespace metrox_ros2

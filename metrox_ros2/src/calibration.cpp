#include "metrox_ros2/calibration.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <limits>
#include <map>
#include <sstream>

namespace metrox_ros2 {

namespace {

std::string trim(const std::string & s) {
  size_t a = 0;
  while (a < s.size() && std::isspace(static_cast<unsigned char>(s[a]))) {
    ++a;
  }
  size_t b = s.size();
  while (b > a && std::isspace(static_cast<unsigned char>(s[b - 1]))) {
    --b;
  }
  return s.substr(a, b - a);
}

std::string stripComment(const std::string & line) {
  bool in_quote = false;
  char qchar = '\0';
  for (size_t i = 0; i < line.size(); ++i) {
    const char c = line[i];
    if ((c == '"' || c == '\'') && (i == 0 || line[i - 1] != '\\')) {
      if (!in_quote) {
        in_quote = true;
        qchar = c;
      } else if (qchar == c) {
        in_quote = false;
      }
    } else if (c == '#' && !in_quote) {
      return line.substr(0, i);
    }
  }
  return line;
}

std::string unquote(const std::string & s) {
  const std::string t = trim(s);
  if (t.size() >= 2 &&
      ((t.front() == '"' && t.back() == '"') ||
       (t.front() == '\'' && t.back() == '\'')))
  {
    return t.substr(1, t.size() - 2);
  }
  return t;
}

bool parseDoubleList(const std::string & inner, std::vector<double> & out) {
  out.clear();
  std::string cleaned;
  cleaned.reserve(inner.size());
  for (char c : inner) {
    if (c == ',' || c == '\n' || c == '\r' || c == '\t') {
      cleaned.push_back(' ');
    } else {
      cleaned.push_back(c);
    }
  }
  std::istringstream iss(cleaned);
  double val = 0.0;
  while (iss >> val) {
    out.push_back(val);
  }
  return !out.empty();
}

struct ParsedMatrix {
  int rows{0};
  int cols{0};
  std::vector<double> data;
};

struct ParsedYaml {
  std::map<std::string, std::string> scalars;
  std::map<std::string, std::vector<double>> lists;
  std::map<std::string, ParsedMatrix> matrices;
};

bool parseCalibrationYamlTokens(const std::string & text, ParsedYaml & out, std::string & err) {
  std::istringstream stream(text);
  std::vector<std::string> lines;
  std::string raw_line;
  while (std::getline(stream, raw_line)) {
    if (!raw_line.empty() && raw_line.back() == '\r') {
      raw_line.pop_back();
    }
    lines.push_back(stripComment(raw_line));
  }

  for (size_t i = 0; i < lines.size(); ++i) {
    const std::string line = trim(lines[i]);
    if (line.empty() || line == "---" || line == "..." || line[0] == '%') {
      continue;
    }

    const size_t colon = line.find(':');
    if (colon == std::string::npos) {
      continue;
    }

    const std::string key = trim(line.substr(0, colon));
    std::string rest = trim(line.substr(colon + 1));

    // Check if OpenCV matrix block (!!opencv-matrix)
    if (rest.find("!!opencv-matrix") != std::string::npos) {
      ParsedMatrix mat;
      bool collecting_data = false;
      std::string data_acc;
      size_t j = i + 1;
      for (; j < lines.size(); ++j) {
        const std::string raw_sub = lines[j];
        const std::string sub = trim(raw_sub);
        if (sub.empty()) {
          continue;
        }
        // Top-level key (no leading spaces) ends the matrix block unless still inside [...]
        const bool indented = !raw_sub.empty() && std::isspace(static_cast<unsigned char>(raw_sub[0]));
        if (!indented && !collecting_data) {
          break;
        }

        if (collecting_data) {
          data_acc.push_back(' ');
          data_acc += sub;
          if (sub.find(']') != std::string::npos) {
            collecting_data = false;
          }
          continue;
        }

        const size_t sc = sub.find(':');
        if (sc == std::string::npos) {
          continue;
        }
        const std::string skey = trim(sub.substr(0, sc));
        const std::string srest = trim(sub.substr(sc + 1));
        if (skey == "rows") {
          mat.rows = std::stoi(unquote(srest));
        } else if (skey == "cols") {
          mat.cols = std::stoi(unquote(srest));
        } else if (skey == "data") {
          const size_t lb = srest.find('[');
          const size_t rb = srest.find(']');
          if (lb != std::string::npos && rb != std::string::npos && rb > lb) {
            parseDoubleList(srest.substr(lb + 1, rb - lb - 1), mat.data);
          } else if (lb != std::string::npos) {
            data_acc = srest.substr(lb + 1);
            collecting_data = true;
          }
        }
      }

      if (!data_acc.empty()) {
        const size_t rb = data_acc.find(']');
        const std::string inner = (rb != std::string::npos) ? data_acc.substr(0, rb) : data_acc;
        parseDoubleList(inner, mat.data);
      }
      if (mat.data.empty()) {
        err = "Empty data in opencv-matrix '" + key + "'";
        return false;
      }
      out.matrices[key] = std::move(mat);
      i = j - 1;
      continue;
    }

    // Inline or multi-line YAML array `[ ... ]`
    if (!rest.empty() && rest.front() == '[') {
      std::string acc = rest.substr(1);
      size_t j = i;
      while (acc.find(']') == std::string::npos && (j + 1) < lines.size()) {
        ++j;
        acc.push_back(' ');
        acc += trim(lines[j]);
      }
      const size_t rb = acc.find(']');
      const std::string inner = (rb != std::string::npos) ? acc.substr(0, rb) : acc;
      std::vector<double> vals;
      if (parseDoubleList(inner, vals)) {
        out.lists[key] = std::move(vals);
      }
      i = j;
      continue;
    }

    // Nested YAML block like `camera_matrix: { rows: 3, cols: 3, data: [...] }` or
    // camera_calibration ost.yaml `rows: 3\n  cols: 3\n  data: [...]`
    if (rest.empty()) {
      ParsedMatrix mat;
      std::vector<double> inline_data;
      size_t j = i + 1;
      bool saw_mat_fields = false;
      for (; j < lines.size(); ++j) {
        const std::string raw_sub = lines[j];
        const std::string sub = trim(raw_sub);
        if (sub.empty()) {
          continue;
        }
        const bool indented = !raw_sub.empty() && std::isspace(static_cast<unsigned char>(raw_sub[0]));
        if (!indented) {
          break;
        }
        const size_t sc = sub.find(':');
        if (sc == std::string::npos) {
          continue;
        }
        const std::string skey = trim(sub.substr(0, sc));
        const std::string srest = trim(sub.substr(sc + 1));
        if (skey == "rows") {
          mat.rows = std::stoi(unquote(srest));
          saw_mat_fields = true;
        } else if (skey == "cols") {
          mat.cols = std::stoi(unquote(srest));
          saw_mat_fields = true;
        } else if (skey == "data") {
          saw_mat_fields = true;
          const size_t lb = srest.find('[');
          if (lb != std::string::npos) {
            std::string acc = srest.substr(lb + 1);
            while (acc.find(']') == std::string::npos && (j + 1) < lines.size()) {
              ++j;
              acc.push_back(' ');
              acc += trim(lines[j]);
            }
            const size_t rb = acc.find(']');
            parseDoubleList((rb != std::string::npos) ? acc.substr(0, rb) : acc, inline_data);
          }
        }
      }
      if (saw_mat_fields && !inline_data.empty()) {
        mat.data = std::move(inline_data);
        out.matrices[key] = std::move(mat);
      }
      i = j - 1;
      continue;
    }

    out.scalars[key] = unquote(rest);
  }
  return true;
}

bool findData(
  const ParsedYaml & y,
  const std::vector<std::string> & keys,
  std::vector<double> & out)
{
  for (const auto & k : keys) {
    auto mit = y.matrices.find(k);
    if (mit != y.matrices.end() && !mit->second.data.empty()) {
      out = mit->second.data;
      return true;
    }
    auto lit = y.lists.find(k);
    if (lit != y.lists.end() && !lit->second.empty()) {
      out = lit->second;
      return true;
    }
  }
  return false;
}

bool findScalar(
  const ParsedYaml & y,
  const std::vector<std::string> & keys,
  std::string & out)
{
  for (const auto & k : keys) {
    auto it = y.scalars.find(k);
    if (it != y.scalars.end()) {
      out = it->second;
      return true;
    }
  }
  return false;
}

bool parseBoolStr(const std::string & s, bool default_val) {
  std::string low;
  low.reserve(s.size());
  for (char c : s) {
    low.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(c))));
  }
  if (low == "true" || low == "1" || low == "yes" || low == "on") {
    return true;
  }
  if (low == "false" || low == "0" || low == "no" || low == "off") {
    return false;
  }
  return default_val;
}

template<size_t N>
bool copyFixed(const std::vector<double> & src, std::array<double, N> & dst) {
  if (src.size() < N) {
    return false;
  }
  for (size_t i = 0; i < N; ++i) {
    dst[i] = src[i];
  }
  return true;
}

bool readFloatBin(const std::filesystem::path & path, std::vector<float> & out) {
  std::ifstream ifs(path, std::ios::binary | std::ios::ate);
  if (!ifs.is_open()) {
    return false;
  }
  const std::streamsize bytes = ifs.tellg();
  if (bytes < 4) {
    return false;
  }
  ifs.seekg(0, std::ios::beg);
  const size_t count = static_cast<size_t>(bytes) / sizeof(float);
  out.resize(count);
  ifs.read(reinterpret_cast<char *>(out.data()), static_cast<std::streamsize>(count * sizeof(float)));
  return ifs.good();
}

}  // namespace

bool StereoCalibration::isVerticalBaseline() const {
  return std::abs(stereo_translation[1]) > std::abs(stereo_translation[0]);
}

void StereoCalibration::rectifiedIntrinsics(
  int out_w,
  int out_h,
  double & fx,
  double & fy,
  double & cx,
  double & cy) const
{
  const double sx = static_cast<double>(out_w) / static_cast<double>(std::max(width, 1));
  const double sy = static_cast<double>(out_h) / static_cast<double>(std::max(height, 1));

  if (has_q && std::abs(q_matrix[2 * 4 + 3]) > 1.0) {
    const double f_q = q_matrix[2 * 4 + 3];
    fx = f_q * sx;
    fy = f_q * sy;
    cx = -q_matrix[0 * 4 + 3] * sx;
    cy = -q_matrix[1 * 4 + 3] * sy;
    return;
  }
  if (has_p1_p2 && std::abs(p_l[0]) > 1.0 && std::abs(p_l[5]) > 1.0) {
    fx = p_l[0] * sx;
    fy = p_l[5] * sy;
    cx = p_l[2] * sx;
    cy = p_l[6] * sy;
    return;
  }
  fx = camera_matrix_l[0] * sx;
  fy = camera_matrix_l[4] * sy;
  cx = camera_matrix_l[2] * sx;
  cy = camera_matrix_l[5] * sy;
}

std::pair<double, double> StereoCalibration::disparityBounds(
  int w,
  int h,
  double z_min_m,
  double z_max_m) const
{
  const double z_min_native = z_min_m / std::max(unit_scale_to_m, 1e-12);
  const double z_max_native = z_max_m / std::max(unit_scale_to_m, 1e-12);

  if (!has_q || std::abs(q_matrix[3 * 4 + 2]) < 1e-12) {
    // Fallback pinhole baseline approximation when Q is unavailable.
    double fx = 0.0, fy = 0.0, cx = 0.0, cy = 0.0;
    rectifiedIntrinsics(w, h, fx, fy, cx, cy);
    const bool vert = isVerticalBaseline();
    const double f = vert ? fy : fx;
    const double b = std::abs(vert ? stereo_translation[1] : stereo_translation[0]);
    const double d_near = f * b / std::max(z_min_native, 1e-6);
    const double d_far = f * b / std::max(z_max_native, 1e-6);
    return {std::min(d_near, d_far), std::max(d_near, d_far)};
  }

  const double scale = isVerticalBaseline()
                         ? (static_cast<double>(height) / static_cast<double>(std::max(h, 1)))
                         : (static_cast<double>(width) / static_cast<double>(std::max(w, 1)));
  const double q23 = q_matrix[2 * 4 + 3];
  const double q32 = q_matrix[3 * 4 + 2];
  const double q33 = q_matrix[3 * 4 + 3];

  const double d_near = (q23 / std::max(z_min_native, 1e-6) - q33) / q32 / scale;
  const double d_far = (q23 / std::max(z_max_native, 1e-6) - q33) / q32 / scale;
  return {std::min(d_near, d_far), std::max(d_near, d_far)};
}

bool StereoCalibration::triangulateQ(
  double u,
  double v,
  double disp,
  int w,
  int h,
  double & x_m,
  double & y_m,
  double & z_m) const
{
  if (!has_q) {
    return false;
  }
  const double sx = static_cast<double>(width) / static_cast<double>(std::max(w, 1));
  const double sy = static_cast<double>(height) / static_cast<double>(std::max(h, 1));
  const double s_disp = isVerticalBaseline() ? sy : sx;

  const double uf = u * sx;
  const double vf = v * sy;
  const double df = disp * s_disp;

  const double X = q_matrix[0] * uf + q_matrix[1] * vf + q_matrix[2] * df + q_matrix[3];
  const double Y = q_matrix[4] * uf + q_matrix[5] * vf + q_matrix[6] * df + q_matrix[7];
  const double Z = q_matrix[8] * uf + q_matrix[9] * vf + q_matrix[10] * df + q_matrix[11];
  const double W = q_matrix[12] * uf + q_matrix[13] * vf + q_matrix[14] * df + q_matrix[15];

  if (std::abs(W) <= 1e-9) {
    return false;
  }
  const double inv_w = unit_scale_to_m / W;
  x_m = X * inv_w;
  y_m = Y * inv_w;
  z_m = Z * inv_w;
  return std::isfinite(x_m) && std::isfinite(y_m) && std::isfinite(z_m);
}

void RgbCalibration::scaledIntrinsics(
  int out_w,
  int out_h,
  double & fx,
  double & fy,
  double & cx,
  double & cy) const
{
  const double sx = static_cast<double>(out_w) / static_cast<double>(std::max(width, 1));
  const double sy = static_cast<double>(out_h) / static_cast<double>(std::max(height, 1));
  fx = camera_matrix[0] * sx;
  fy = camera_matrix[4] * sy;
  cx = camera_matrix[2] * sx;
  cy = camera_matrix[5] * sy;
}

bool loadCalibrationFromYamlString(
  const std::string & text,
  MetroXCalibration & out,
  std::string & err)
{
  ParsedYaml parsed;
  if (!parseCalibrationYamlTokens(text, parsed, err)) {
    return false;
  }

  StereoCalibration s;
  findScalar(parsed, {"deviceID", "device_id"}, s.device_id);
  findScalar(parsed, {"lastTime", "last_time"}, s.last_time);

  std::string val;
  if (findScalar(parsed, {"image_width", "width"}, val)) {
    s.width = std::stoi(val);
  }
  if (findScalar(parsed, {"image_height", "height"}, val)) {
    s.height = std::stoi(val);
  }
  if (findScalar(parsed, {"calibration_units", "units"}, val)) {
    std::string low;
    for (char c : val) {
      low.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(c))));
    }
    if (low == "m" || low == "meter" || low == "meters") {
      s.unit_scale_to_m = 1.0;
    } else {
      s.unit_scale_to_m = 0.001;
    }
  }
  if (findScalar(parsed, {"depth_unit_scale_m"}, val)) {
    s.depth_unit_scale_m = std::stod(val);
  }
  if (findScalar(parsed, {"frames_pre_rectified"}, val)) {
    s.frames_pre_rectified = parseBoolStr(val, true);
  }

  std::vector<double> tmp;
  if (!findData(parsed, {"camera_matrix_left", "cameraMatrixL"}, tmp) ||
      !copyFixed(tmp, s.camera_matrix_l))
  {
    err = "Missing or invalid left camera matrix (camera_matrix_left / cameraMatrixL)";
    return false;
  }
  if (!findData(parsed, {"dist_coeffs_left", "distCoeffL"}, s.dist_coeff_l)) {
    s.dist_coeff_l = {0.0, 0.0, 0.0, 0.0, 0.0};
  }
  if (!findData(parsed, {"camera_matrix_right", "cameraMatrixR"}, tmp) ||
      !copyFixed(tmp, s.camera_matrix_r))
  {
    err = "Missing or invalid right camera matrix (camera_matrix_right / cameraMatrixR)";
    return false;
  }
  if (!findData(parsed, {"dist_coeffs_right", "distCoeffR"}, s.dist_coeff_r)) {
    s.dist_coeff_r = {0.0, 0.0, 0.0, 0.0, 0.0};
  }
  if (!findData(parsed, {"R", "stereo_rotation", "steroRotation"}, tmp) ||
      !copyFixed(tmp, s.stereo_rotation))
  {
    err = "Missing or invalid stereo rotation matrix (R / steroRotation)";
    return false;
  }
  if (!findData(parsed, {"T", "stereo_translation", "steroTranslation"}, tmp) ||
      !copyFixed(tmp, s.stereo_translation))
  {
    err = "Missing or invalid stereo translation vector (T / steroTranslation)";
    return false;
  }

  if (findData(parsed, {"R1"}, tmp) && copyFixed(tmp, s.r1) &&
      findData(parsed, {"R2"}, tmp) && copyFixed(tmp, s.r2))
  {
    s.has_r1_r2 = true;
  }
  if (findData(parsed, {"P1", "pL"}, tmp) && copyFixed(tmp, s.p_l) &&
      findData(parsed, {"P2", "pR"}, tmp) && copyFixed(tmp, s.p_r))
  {
    s.has_p1_p2 = true;
  }
  if (findData(parsed, {"Q"}, tmp) && copyFixed(tmp, s.q_matrix)) {
    s.has_q = true;
  }

  out.stereo = std::move(s);

  // Optional inline RGB calibration section
  RgbCalibration rgb;
  rgb.unit_scale_to_m = out.stereo.unit_scale_to_m;
  if (findScalar(parsed, {"rgb_width"}, val)) {
    rgb.width = std::stoi(val);
  }
  if (findScalar(parsed, {"rgb_height"}, val)) {
    rgb.height = std::stoi(val);
  }
  if (findData(parsed, {"camera_matrix_rgb", "K_rgb"}, tmp) &&
      copyFixed(tmp, rgb.camera_matrix))
  {
    if (!findData(parsed, {"dist_coeffs_rgb", "D_rgb"}, rgb.dist_coeffs)) {
      rgb.dist_coeffs = {0.0, 0.0, 0.0, 0.0, 0.0};
    }
    if (findData(parsed, {"R_left_to_rgb"}, tmp) && copyFixed(tmp, rgb.r_left_to_rgb) &&
        findData(parsed, {"T_left_to_rgb"}, tmp) && copyFixed(tmp, rgb.t_left_to_rgb))
    {
      rgb.valid = true;
    }
  }
  out.rgb = std::move(rgb);

  return true;
}

bool loadRgbCalibrationFromBinDir(
  const std::string & calib_dir,
  RgbCalibration & out,
  int width,
  int height)
{
  const std::filesystem::path dir(calib_dir);
  std::vector<float> lc, prgb, dist;
  if (!readFloatBin(dir / "LC_RT.bin", lc) ||
      !readFloatBin(dir / "Prgb.bin", prgb) ||
      !readFloatBin(dir / "Distort.bin", dist))
  {
    return false;
  }
  if (lc.size() < 12 || prgb.size() < 10 || dist.size() < 5) {
    return false;
  }

  out.valid = true;
  out.width = width;
  out.height = height;
  out.unit_scale_to_m = 0.001;  // MetroX binary calibration files store translation in mm
  for (size_t i = 0; i < 9; ++i) {
    out.camera_matrix[i] = static_cast<double>(prgb[1 + i]);
    out.r_left_to_rgb[i] = static_cast<double>(lc[i]);
  }
  out.dist_coeffs.resize(5);
  for (size_t i = 0; i < 5; ++i) {
    out.dist_coeffs[i] = static_cast<double>(dist[i]);
  }
  for (size_t i = 0; i < 3; ++i) {
    out.t_left_to_rgb[i] = static_cast<double>(lc[9 + i]);
  }
  return true;
}

bool loadCalibrationFromYamlFile(
  const std::string & path,
  MetroXCalibration & out,
  std::string & err)
{
  std::ifstream ifs(path);
  if (!ifs.is_open()) {
    err = "Cannot open calibration file: " + path;
    return false;
  }
  std::ostringstream oss;
  oss << ifs.rdbuf();
  if (!loadCalibrationFromYamlString(oss.str(), out, err)) {
    return false;
  }
  if (!out.rgb.valid) {
    const std::filesystem::path p(path);
    if (p.has_parent_path()) {
      RgbCalibration bin_rgb;
      if (loadRgbCalibrationFromBinDir(p.parent_path().string(), bin_rgb)) {
        out.rgb = std::move(bin_rgb);
      }
    }
  }
  return true;
}

Mat3x3 mat3Mul(const Mat3x3 & a, const Mat3x3 & b) {
  Mat3x3 c{};
  for (int r = 0; r < 3; ++r) {
    for (int col = 0; col < 3; ++col) {
      c[r * 3 + col] = a[r * 3 + 0] * b[0 * 3 + col] +
                       a[r * 3 + 1] * b[1 * 3 + col] +
                       a[r * 3 + 2] * b[2 * 3 + col];
    }
  }
  return c;
}

Mat3x3 mat3MulTransposeB(const Mat3x3 & a, const Mat3x3 & b) {
  Mat3x3 c{};
  for (int r = 0; r < 3; ++r) {
    for (int col = 0; col < 3; ++col) {
      c[r * 3 + col] = a[r * 3 + 0] * b[col * 3 + 0] +
                       a[r * 3 + 1] * b[col * 3 + 1] +
                       a[r * 3 + 2] * b[col * 3 + 2];
    }
  }
  return c;
}

Vec3 mat3MulVec(const Mat3x3 & a, const Vec3 & x) {
  return {
    a[0] * x[0] + a[1] * x[1] + a[2] * x[2],
    a[3] * x[0] + a[4] * x[1] + a[5] * x[2],
    a[6] * x[0] + a[7] * x[1] + a[8] * x[2],
  };
}

void computeDepthToRgbExtrinsic(
  const Mat3x3 & r1,
  const RgbCalibration & rgb,
  Mat3x3 & r_d2r_out,
  Vec3 & t_d2r_m_out)
{
  // P_left = R1^T * P_rect_left, P_rgb = R_left_to_rgb * P_left + t_left_to_rgb
  r_d2r_out = mat3MulTransposeB(rgb.r_left_to_rgb, r1);
  t_d2r_m_out = {
    rgb.t_left_to_rgb[0] * rgb.unit_scale_to_m,
    rgb.t_left_to_rgb[1] * rgb.unit_scale_to_m,
    rgb.t_left_to_rgb[2] * rgb.unit_scale_to_m,
  };
}

void invertRigidTransform(
  const Mat3x3 & r,
  const Vec3 & t,
  Mat3x3 & r_inv,
  Vec3 & t_inv)
{
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      r_inv[i * 3 + j] = r[j * 3 + i];
    }
  }
  const Vec3 rt = mat3MulVec(r_inv, t);
  t_inv = {-rt[0], -rt[1], -rt[2]};
}

void rotationMatrixToQuaternion(
  const Mat3x3 & r,
  double & qx,
  double & qy,
  double & qz,
  double & qw)
{
  const double m00 = r[0], m01 = r[1], m02 = r[2];
  const double m10 = r[3], m11 = r[4], m12 = r[5];
  const double m20 = r[6], m21 = r[7], m22 = r[8];
  const double tr = m00 + m11 + m22;

  if (tr > 0.0) {
    const double s = std::sqrt(tr + 1.0) * 2.0;
    qw = 0.25 * s;
    qx = (m21 - m12) / s;
    qy = (m02 - m20) / s;
    qz = (m10 - m01) / s;
  } else if (m00 > m11 && m00 > m22) {
    const double s = std::sqrt(1.0 + m00 - m11 - m22) * 2.0;
    qw = (m21 - m12) / s;
    qx = 0.25 * s;
    qy = (m01 + m10) / s;
    qz = (m02 + m20) / s;
  } else if (m11 > m22) {
    const double s = std::sqrt(1.0 + m11 - m00 - m22) * 2.0;
    qw = (m02 - m20) / s;
    qx = (m01 + m10) / s;
    qy = 0.25 * s;
    qz = (m12 + m21) / s;
  } else {
    const double s = std::sqrt(1.0 + m22 - m00 - m11) * 2.0;
    qw = (m10 - m01) / s;
    qx = (m02 + m20) / s;
    qy = (m12 + m21) / s;
    qz = 0.25 * s;
  }

  const double norm = std::sqrt(qx * qx + qy * qy + qz * qz + qw * qw);
  if (norm > 1e-12) {
    const double inv = 1.0 / norm;
    qx *= inv;
    qy *= inv;
    qz *= inv;
    qw *= inv;
  } else {
    qx = qy = qz = 0.0;
    qw = 1.0;
  }
}

}  // namespace metrox_ros2

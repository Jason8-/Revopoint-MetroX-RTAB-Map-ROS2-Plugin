#include "metrox_ros2/metrox_node.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <stdexcept>

#if __has_include(<cv_bridge/cv_bridge.hpp>)
#include <cv_bridge/cv_bridge.hpp>
#else
#include <cv_bridge/cv_bridge.h>
#endif

#include <geometry_msgs/msg/point.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <std_msgs/msg/header.hpp>
#include <visualization_msgs/msg/marker.hpp>

#include "metrox_ros2/native_metrox_driver.hpp"
#include "metrox_ros2/stub_driver.hpp"

namespace metrox_ros2 {

namespace {

DepthSource parseDepthSource(const std::string & s) {
  if (s == "onboard") {
    return DepthSource::ONBOARD;
  }
  if (s == "stereo_sgbm") {
    return DepthSource::STEREO_SGBM;
  }
  return DepthSource::AUTO;
}

LaserCenterlineMethod parseCenterlineMethod(const std::string & s) {
  if (s == "steger") {
    return LaserCenterlineMethod::STEGER;
  }
  if (s == "gaussian_peak") {
    return LaserCenterlineMethod::GAUSSIAN_PEAK;
  }
  return LaserCenterlineMethod::ZERO_FLANK_CENTROID;
}

LaserMatchingMode parseMatchingMode(const std::string & s) {
  if (s == "epipolar_dp") {
    return LaserMatchingMode::EPIPOLAR_DP;
  }
  return LaserMatchingMode::CURVE_1TO1;
}

TriangulationMethod parseTriangulationMethod(const std::string & s) {
  if (s == "triangulate_points") {
    return TriangulationMethod::TRIANGULATE_POINTS;
  }
  return TriangulationMethod::Q_MATRIX;
}

}  // namespace

MetroxNode::MetroxNode(const rclcpp::NodeOptions & options)
: Node("metrox_node", options)
{
  declareAllParameters();

  const std::string mode_str = this->get_parameter("scan_mode").as_string();
  if (mode_str == "laser") {
    scan_mode_ = ScanMode::LASER;
  } else if (mode_str == "full_field") {
    scan_mode_ = ScanMode::FULL_FIELD;
  } else {
    throw std::invalid_argument("Unsupported scan_mode '" + mode_str + "'; expected 'full_field' or 'laser'");
  }

  driver_backend_ = this->get_parameter("driver_backend").as_string();
  synthetic_mode_ = this->get_parameter("synthetic_mode").as_bool();
  synthetic_crossed_laser_ = this->get_parameter("synthetic_crossed_laser").as_bool();
  calibration_file_ = this->get_parameter("calibration_file").as_string();

  width_ = this->get_parameter("width").as_int();
  height_ = this->get_parameter("height").as_int();
  rgb_output_width_ = this->get_parameter("rgb_output_width").as_int();
  rgb_output_height_ = this->get_parameter("rgb_output_height").as_int();
  exposure_us_ = this->get_parameter("exposure_us").as_int();
  gain_ = this->get_parameter("gain").as_int();
  laser_power_ = this->get_parameter("laser_power").as_int();
  target_fps_ = this->get_parameter("target_fps").as_double();
  depth_device_ = this->get_parameter("depth_device").as_string();
  rgb_device_ = this->get_parameter("rgb_device").as_string();

  depth_encoding_ = this->get_parameter("depth_encoding").as_string();
  use_rgb_camera_ = this->get_parameter("use_rgb_camera").as_bool();
  register_depth_to_rgb_ = this->get_parameter("register_depth_to_rgb").as_bool();
  detect_markers_ = this->get_parameter("detect_markers").as_bool();
  publish_marker_odom_ = this->get_parameter("publish_marker_odom").as_bool();
  broadcast_marker_tf_ = this->get_parameter("broadcast_marker_tf").as_bool();
  colorize_laser_cloud_ = this->get_parameter("colorize_laser_cloud").as_bool();
  min_points_per_frame_ = this->get_parameter("min_points_per_frame").as_int();
  publish_calibrated_rgb_tf_ = this->get_parameter("publish_calibrated_rgb_tf").as_bool();

  base_frame_id_ = this->get_parameter("base_frame_id").as_string();
  rgb_frame_id_ = this->get_parameter("rgb_frame_id").as_string();
  depth_frame_id_ = this->get_parameter("depth_frame_id").as_string();
  laser_frame_id_ = this->get_parameter("laser_frame_id").as_string();
  marker_odom_frame_id_ = this->get_parameter("marker_odom_frame_id").as_string();

  if (!loadCalibrationAndInitPipelines()) {
    throw std::runtime_error("Failed to load MetroX calibration or initialize processing pipelines");
  }

  const rclcpp::QoS sensor_qos = rclcpp::QoS(10).reliable();
  if (scan_mode_ == ScanMode::FULL_FIELD) {
    rgb_pub_ = this->create_publisher<sensor_msgs::msg::Image>("/metrox/rgb/image_raw", sensor_qos);
    rgb_info_pub_ = this->create_publisher<sensor_msgs::msg::CameraInfo>("/metrox/rgb/camera_info", sensor_qos);
    depth_pub_ = this->create_publisher<sensor_msgs::msg::Image>("/metrox/depth/image_raw", sensor_qos);
    depth_info_pub_ = this->create_publisher<sensor_msgs::msg::CameraInfo>("/metrox/depth/camera_info", sensor_qos);
  } else {
    laser_cloud_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/metrox/laser/points", sensor_qos);
    marker_cloud_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/metrox/laser/markers", sensor_qos);
    marker_array_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
      "/metrox/laser/marker_array", sensor_qos);
    marker_odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("/metrox/marker_odom", sensor_qos);
    laser_debug_pub_ = this->create_publisher<sensor_msgs::msg::Image>("/metrox/laser/debug_image", sensor_qos);
  }

  static_tf_broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);
  tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);

  if (publish_calibrated_rgb_tf_) {
    publishStaticCalibratedTf();
  }

  param_cb_handle_ = this->add_on_set_parameters_callback(
    std::bind(&MetroxNode::onParameterChange, this, std::placeholders::_1));

  // Instantiate selected driver backend
  if (synthetic_mode_ || driver_backend_ == "stub") {
    driver_ = std::make_unique<StubMetroXDriver>();
  } else {
    driver_ = std::make_unique<NativeMetroXDriver>();
  }

  DriverConfig dcfg;
  dcfg.mode = scan_mode_;
  dcfg.width = width_;
  dcfg.height = height_;
  dcfg.exposure_us = exposure_us_;
  dcfg.gain = gain_;
  dcfg.laser_power = laser_power_;
  dcfg.target_fps = target_fps_;
  dcfg.enable_rgb = use_rgb_camera_ || colorize_laser_cloud_;
  dcfg.synthetic_mode = synthetic_mode_;
  dcfg.synthetic_crossed_laser = synthetic_crossed_laser_;
  dcfg.depth_device = depth_device_;
  dcfg.rgb_device = rgb_device_;
  dcfg.calibration = calib_;

  std::string err;
  if (!driver_->initialize(dcfg, err)) {
    throw std::runtime_error("Driver initialization failed (" + driver_->backendName() + "): " + err);
  }

  worker_thread_ = std::thread(&MetroxNode::processingWorker, this);

  if (!driver_->start(
        std::bind(&MetroxNode::onDriverFrame, this, std::placeholders::_1), err))
  {
    stop_worker_.store(true);
    queue_cv_.notify_all();
    if (worker_thread_.joinable()) {
      worker_thread_.join();
    }
    throw std::runtime_error("Driver start failed: " + err);
  }

  RCLCPP_INFO(
    this->get_logger(),
    "metrox_node started | scan_mode=%s | backend=%s | %dx%d @ %.1f FPS | calib=%s",
    mode_str.c_str(),
    driver_->backendName().c_str(),
    width_,
    height_,
    target_fps_,
    calibration_file_.c_str());
}

MetroxNode::~MetroxNode() {
  if (driver_) {
    driver_->stop();
  }
  stop_worker_.store(true);
  queue_cv_.notify_all();
  if (worker_thread_.joinable()) {
    worker_thread_.join();
  }
}

void MetroxNode::declareAllParameters() {
  this->declare_parameter<std::string>("scan_mode", "full_field");
  this->declare_parameter<std::string>("driver_backend", "v4l2_libusb");
  this->declare_parameter<bool>("synthetic_mode", false);
  this->declare_parameter<bool>("synthetic_crossed_laser", true);
  this->declare_parameter<std::string>("calibration_file", "");

  this->declare_parameter<int>("width", 800);
  this->declare_parameter<int>("height", 600);
  this->declare_parameter<int>("rgb_output_width", 800);
  this->declare_parameter<int>("rgb_output_height", 600);
  this->declare_parameter<int>("exposure_us", 1350);
  this->declare_parameter<int>("gain", 8);
  this->declare_parameter<int>("laser_power", 255);
  this->declare_parameter<double>("target_fps", 15.0);
  this->declare_parameter<std::string>("depth_device", "");
  this->declare_parameter<std::string>("rgb_device", "");

  // Mode 1: Full-field structured light
  this->declare_parameter<std::string>("depth_source", "auto");
  this->declare_parameter<std::string>("depth_encoding", "32FC1");
  this->declare_parameter<bool>("use_rgb_camera", true);
  this->declare_parameter<bool>("register_depth_to_rgb", true);
  this->declare_parameter<bool>("clean_depth_edges", true);
  this->declare_parameter<double>("min_depth_m", 0.12);
  this->declare_parameter<double>("max_depth_m", 0.65);
  this->declare_parameter<double>("edge_thresh_m", 0.0035);
  this->declare_parameter<int>("sgbm_num_disparities", 128);
  this->declare_parameter<int>("sgbm_block_size", 5);
  this->declare_parameter<int>("depth_splat_radius", 1);

  // Mode 2: Cross / parallel blue laser
  this->declare_parameter<std::string>("laser_centerline_method", "zero_flank_centroid");
  this->declare_parameter<std::string>("laser_matching_mode", "curve_1to1");
  this->declare_parameter<std::string>("laser_triangulation_method", "q_matrix");
  this->declare_parameter<double>("laser_threshold", 22.0);
  this->declare_parameter<int>("laser_min_raw", 30);
  this->declare_parameter<double>("steger_sigma", 1.2);
  this->declare_parameter<double>("steger_hessian_thresh", 2.0);
  this->declare_parameter<double>("max_curve_jump_m", 0.0035);
  this->declare_parameter<bool>("detect_markers", true);
  this->declare_parameter<bool>("publish_marker_odom", false);
  this->declare_parameter<bool>("broadcast_marker_tf", false);
  this->declare_parameter<bool>("colorize_laser_cloud", false);
  this->declare_parameter<int>("min_points_per_frame", 10);

  // Frames & TF
  this->declare_parameter<std::string>("base_frame_id", "metrox_link");
  this->declare_parameter<std::string>("rgb_frame_id", "metrox_rgb_optical_frame");
  this->declare_parameter<std::string>("depth_frame_id", "metrox_depth_optical_frame");
  this->declare_parameter<std::string>("laser_frame_id", "metrox_laser_optical_frame");
  this->declare_parameter<std::string>("marker_odom_frame_id", "marker_odom");
  this->declare_parameter<bool>("publish_calibrated_rgb_tf", true);
}

bool MetroxNode::loadCalibrationAndInitPipelines() {
  if (calibration_file_.empty()) {
    RCLCPP_ERROR(this->get_logger(), "Parameter 'calibration_file' must point to a valid YAML file");
    return false;
  }

  std::string err;
  if (!loadCalibrationFromYamlFile(calibration_file_, calib_, err)) {
    RCLCPP_ERROR(this->get_logger(), "Calibration load failed (%s): %s", calibration_file_.c_str(), err.c_str());
    return false;
  }

  const double z_min = this->get_parameter("min_depth_m").as_double();
  const double z_max = this->get_parameter("max_depth_m").as_double();

  StereoDepthPipeline::Config ff_cfg;
  ff_cfg.width = width_;
  ff_cfg.height = height_;
  ff_cfg.rgb_output_width = rgb_output_width_;
  ff_cfg.rgb_output_height = rgb_output_height_;
  ff_cfg.depth_source = parseDepthSource(this->get_parameter("depth_source").as_string());
  ff_cfg.use_rgb_camera = use_rgb_camera_;
  ff_cfg.register_depth_to_rgb = register_depth_to_rgb_;
  ff_cfg.clean_depth_edges = this->get_parameter("clean_depth_edges").as_bool();
  ff_cfg.min_depth_m = z_min;
  ff_cfg.max_depth_m = z_max;
  ff_cfg.edge_thresh_m = this->get_parameter("edge_thresh_m").as_double();
  ff_cfg.sgbm_num_disparities = this->get_parameter("sgbm_num_disparities").as_int();
  ff_cfg.sgbm_block_size = this->get_parameter("sgbm_block_size").as_int();
  ff_cfg.depth_splat_radius = this->get_parameter("depth_splat_radius").as_int();

  if (!depth_pipeline_.initialize(calib_, ff_cfg, err)) {
    RCLCPP_ERROR(this->get_logger(), "StereoDepthPipeline init failed: %s", err.c_str());
    return false;
  }

  laser_cfg_.centerline_method =
    parseCenterlineMethod(this->get_parameter("laser_centerline_method").as_string());
  laser_cfg_.matching_mode =
    parseMatchingMode(this->get_parameter("laser_matching_mode").as_string());
  laser_cfg_.threshold = this->get_parameter("laser_threshold").as_double();
  laser_cfg_.min_raw = this->get_parameter("laser_min_raw").as_int();
  laser_cfg_.steger_sigma = this->get_parameter("steger_sigma").as_double();
  laser_cfg_.steger_hessian_thresh = this->get_parameter("steger_hessian_thresh").as_double();
  laser_cfg_.min_depth_m = z_min;
  laser_cfg_.max_depth_m = z_max;
  laser_cfg_.max_curve_jump_m = this->get_parameter("max_curve_jump_m").as_double();

  LaserTriangulationPipeline::Config l_cfg;
  l_cfg.width = width_;
  l_cfg.height = height_;
  l_cfg.laser_cfg = laser_cfg_;
  l_cfg.triangulation_method =
    parseTriangulationMethod(this->get_parameter("laser_triangulation_method").as_string());
  l_cfg.detect_markers = detect_markers_;
  l_cfg.colorize_from_rgb = colorize_laser_cloud_;
  l_cfg.build_debug_image = false;

  if (!laser_pipeline_.initialize(calib_, l_cfg, err)) {
    RCLCPP_ERROR(this->get_logger(), "LaserTriangulationPipeline init failed: %s", err.c_str());
    return false;
  }

  return true;
}

void MetroxNode::publishStaticCalibratedTf() {
  geometry_msgs::msg::TransformStamped tf_msg;
  tf_msg.header.stamp = this->now();
  tf_msg.header.frame_id = depth_frame_id_;
  tf_msg.child_frame_id = rgb_frame_id_;

  if (use_rgb_camera_ && depth_pipeline_.hasRgbExtrinsic()) {
    // depth_pipeline_ holds P_rgb = R_d2r * P_depth + t_d2r.
    // ROS TF parent(depth)->child(rgb) transforms P_depth = R_tf * P_rgb + t_tf (inverse).
    Mat3x3 r_tf{};
    Vec3 t_tf{};
    invertRigidTransform(
      depth_pipeline_.depthToRgbRotation(),
      depth_pipeline_.depthToRgbTranslationM(),
      r_tf,
      t_tf);

    double qx = 0.0, qy = 0.0, qz = 0.0, qw = 1.0;
    rotationMatrixToQuaternion(r_tf, qx, qy, qz, qw);
    tf_msg.transform.translation.x = t_tf[0];
    tf_msg.transform.translation.y = t_tf[1];
    tf_msg.transform.translation.z = t_tf[2];
    tf_msg.transform.rotation.x = qx;
    tf_msg.transform.rotation.y = qy;
    tf_msg.transform.rotation.z = qz;
    tf_msg.transform.rotation.w = qw;
  } else {
    // Monochrome Left-IR fallback shares the depth optical origin directly
    tf_msg.transform.rotation.w = 1.0;
  }

  static_tf_broadcaster_->sendTransform(tf_msg);
}

void MetroxNode::pushExternalFrame(MetroXFrame && frame) {
  if (auto * stub = dynamic_cast<StubMetroXDriver *>(driver_.get())) {
    stub->pushExternalFrame(std::move(frame));
  } else {
    onDriverFrame(std::move(frame));
  }
}

void MetroxNode::onDriverFrame(MetroXFrame && frame) {
  {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    latest_frame_ = std::move(frame);
    has_latest_frame_ = true;
  }
  queue_cv_.notify_one();
}

void MetroxNode::processingWorker() {
  while (!stop_worker_.load()) {
    MetroXFrame frame;
    {
      std::unique_lock<std::mutex> lock(queue_mutex_);
      queue_cv_.wait(lock, [&]() { return has_latest_frame_ || stop_worker_.load(); });
      if (stop_worker_.load()) {
        break;
      }
      frame = std::move(latest_frame_);
      has_latest_frame_ = false;
    }

    const rclcpp::Time stamp = (frame.timestamp_ns > 0)
                                 ? rclcpp::Time(frame.timestamp_ns, RCL_ROS_TIME)
                                 : this->now();

    if (scan_mode_ == ScanMode::FULL_FIELD) {
      publishFullField(frame, stamp);
    } else {
      publishLaser(frame, stamp);
    }
    ++published_frames_;
  }
}

sensor_msgs::msg::CameraInfo MetroxNode::makeCameraInfo(
  const rclcpp::Time & stamp,
  const std::string & frame_id,
  int width,
  int height,
  double fx,
  double fy,
  double cx,
  double cy)
{
  sensor_msgs::msg::CameraInfo info;
  info.header.stamp = stamp;
  info.header.frame_id = frame_id;
  info.width = static_cast<uint32_t>(width);
  info.height = static_cast<uint32_t>(height);
  info.distortion_model = "plumb_bob";
  info.d = {0.0, 0.0, 0.0, 0.0, 0.0};
  info.k = {fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0};
  info.r = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
  info.p = {fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0};
  return info;
}

void MetroxNode::publishFullField(const MetroXFrame & frame, const rclcpp::Time & stamp) {
  const FullFieldOutput out = depth_pipeline_.process(frame);
  if (out.rgb_image.empty() || out.depth_m.empty()) {
    return;
  }

  const std::string active_rgb_frame =
    out.used_rgb_camera ? rgb_frame_id_ : depth_frame_id_;
  const std::string active_depth_frame =
    out.depth_registered_to_rgb ? active_rgb_frame : depth_frame_id_;

  std_msgs::msg::Header rgb_hdr;
  rgb_hdr.stamp = stamp;
  rgb_hdr.frame_id = active_rgb_frame;
  auto rgb_msg = cv_bridge::CvImage(rgb_hdr, "rgb8", out.rgb_image).toImageMsg();
  auto rgb_info = makeCameraInfo(
    stamp, active_rgb_frame, out.rgb_width, out.rgb_height,
    out.rgb_fx, out.rgb_fy, out.rgb_cx, out.rgb_cy);

  std_msgs::msg::Header depth_hdr;
  depth_hdr.stamp = stamp;
  depth_hdr.frame_id = active_depth_frame;

  sensor_msgs::msg::Image::SharedPtr depth_msg;
  if (depth_encoding_ == "16UC1") {
    cv::Mat depth_mm(out.depth_m.rows, out.depth_m.cols, CV_16UC1);
    for (int y = 0; y < out.depth_m.rows; ++y) {
      const float * src = out.depth_m.ptr<float>(y);
      uint16_t * dst = depth_mm.ptr<uint16_t>(y);
      for (int x = 0; x < out.depth_m.cols; ++x) {
        const float zm = src[x];
        if (std::isfinite(zm) && zm > 0.0f) {
          const long mm = std::lround(static_cast<double>(zm) * 1000.0);
          dst[x] = static_cast<uint16_t>(std::max<long>(0, std::min<long>(65535, mm)));
        } else {
          dst[x] = 0;
        }
      }
    }
    depth_msg = cv_bridge::CvImage(depth_hdr, "16UC1", depth_mm).toImageMsg();
  } else {
    depth_msg = cv_bridge::CvImage(depth_hdr, "32FC1", out.depth_m).toImageMsg();
  }

  auto depth_info = makeCameraInfo(
    stamp, active_depth_frame, out.depth_width, out.depth_height,
    out.depth_fx, out.depth_fy, out.depth_cx, out.depth_cy);

  rgb_pub_->publish(*rgb_msg);
  rgb_info_pub_->publish(rgb_info);
  depth_pub_->publish(*depth_msg);
  depth_info_pub_->publish(depth_info);
}

sensor_msgs::msg::PointCloud2 MetroxNode::makeLaserPointCloud2(
  const std::vector<LaserPoint3D> & pts,
  const rclcpp::Time & stamp,
  const std::string & frame_id)
{
  sensor_msgs::msg::PointCloud2 msg;
  msg.header.stamp = stamp;
  msg.header.frame_id = frame_id;
  msg.height = 1;
  msg.width = static_cast<uint32_t>(pts.size());
  msg.is_bigendian = false;
  msg.is_dense = true;

  auto addField = [](const std::string & name, uint32_t offset) {
    sensor_msgs::msg::PointField f;
    f.name = name;
    f.offset = offset;
    f.datatype = sensor_msgs::msg::PointField::FLOAT32;
    f.count = 1;
    return f;
  };
  msg.fields = {
    addField("x", 0),
    addField("y", 4),
    addField("z", 8),
    addField("intensity", 12),
    addField("rgb", 16),
  };
  msg.point_step = 20;
  msg.row_step = msg.point_step * msg.width;
  msg.data.resize(msg.row_step);

  for (size_t i = 0; i < pts.size(); ++i) {
    uint8_t * ptr = msg.data.data() + i * 20;
    const auto & p = pts[i];
    const uint32_t packed_rgb =
      (static_cast<uint32_t>(p.r) << 16) |
      (static_cast<uint32_t>(p.g) << 8) |
      static_cast<uint32_t>(p.b);
    float rgb_f = 0.0f;
    std::memcpy(&rgb_f, &packed_rgb, sizeof(float));

    std::memcpy(ptr + 0, &p.x, sizeof(float));
    std::memcpy(ptr + 4, &p.y, sizeof(float));
    std::memcpy(ptr + 8, &p.z, sizeof(float));
    std::memcpy(ptr + 12, &p.intensity, sizeof(float));
    std::memcpy(ptr + 16, &rgb_f, sizeof(float));
  }
  return msg;
}

sensor_msgs::msg::PointCloud2 MetroxNode::makeMarkersPointCloud2(
  const std::vector<Point3D> & markers,
  const rclcpp::Time & stamp,
  const std::string & frame_id)
{
  sensor_msgs::msg::PointCloud2 msg;
  msg.header.stamp = stamp;
  msg.header.frame_id = frame_id;
  msg.height = 1;
  msg.width = static_cast<uint32_t>(markers.size());
  msg.is_bigendian = false;
  msg.is_dense = true;

  auto addField = [](const std::string & name, uint32_t offset) {
    sensor_msgs::msg::PointField f;
    f.name = name;
    f.offset = offset;
    f.datatype = sensor_msgs::msg::PointField::FLOAT32;
    f.count = 1;
    return f;
  };
  msg.fields = {addField("x", 0), addField("y", 4), addField("z", 8)};
  msg.point_step = 12;
  msg.row_step = msg.point_step * msg.width;
  msg.data.resize(msg.row_step);

  for (size_t i = 0; i < markers.size(); ++i) {
    uint8_t * ptr = msg.data.data() + i * 12;
    const float x = static_cast<float>(markers[i].x);
    const float y = static_cast<float>(markers[i].y);
    const float z = static_cast<float>(markers[i].z);
    std::memcpy(ptr + 0, &x, sizeof(float));
    std::memcpy(ptr + 4, &y, sizeof(float));
    std::memcpy(ptr + 8, &z, sizeof(float));
  }
  return msg;
}

void MetroxNode::publishLaser(const MetroXFrame & frame, const rclcpp::Time & stamp) {
  const bool need_debug = (laser_debug_pub_->get_subscription_count() > 0);
  laser_pipeline_.setBuildDebugImage(need_debug);

  const LaserOutput out = laser_pipeline_.process(frame);

  if (static_cast<int>(out.points.size()) >= min_points_per_frame_) {
    laser_cloud_pub_->publish(makeLaserPointCloud2(out.points, stamp, laser_frame_id_));
  }

  if (detect_markers_ && !out.markers_3d.empty()) {
    marker_cloud_pub_->publish(makeMarkersPointCloud2(out.markers_3d, stamp, laser_frame_id_));

    if (marker_array_pub_->get_subscription_count() > 0) {
      visualization_msgs::msg::MarkerArray arr;
      visualization_msgs::msg::Marker m;
      m.header.stamp = stamp;
      m.header.frame_id = laser_frame_id_;
      m.ns = "metrox_markers";
      m.id = 0;
      m.type = visualization_msgs::msg::Marker::SPHERE_LIST;
      m.action = visualization_msgs::msg::Marker::ADD;
      m.scale.x = 0.006;
      m.scale.y = 0.006;
      m.scale.z = 0.006;
      m.color.r = 0.1f;
      m.color.g = 0.95f;
      m.color.b = 0.25f;
      m.color.a = 0.95f;
      m.points.reserve(out.markers_3d.size());
      for (const auto & pt : out.markers_3d) {
        geometry_msgs::msg::Point gp;
        gp.x = pt.x;
        gp.y = pt.y;
        gp.z = pt.z;
        m.points.push_back(gp);
      }
      arr.markers.push_back(std::move(m));
      marker_array_pub_->publish(arr);
    }

    if (publish_marker_odom_) {
      Mat3x3 r_ws{};
      Vec3 t_ws{};
      int inliers = 0;
      double rmse_m = 0.0;
      if (marker_tracker_.update(out.markers_3d, r_ws, t_ws, inliers, rmse_m)) {
        // Rotate marker pose from optical frame convention into metrox_link (X-fwd, Y-left, Z-up):
        // T_base_from_optical = R_bo = [0 0 1; -1 0 0; 0 -1 0]
        const Mat3x3 r_bo{0.0, 0.0, 1.0, -1.0, 0.0, 0.0, 0.0, -1.0, 0.0};
        const Mat3x3 r_odom_base = mat3Mul(r_bo, mat3MulTransposeB(r_ws, r_bo));
        const Vec3 t_odom_base = mat3MulVec(r_bo, t_ws);

        double qx = 0.0, qy = 0.0, qz = 0.0, qw = 1.0;
        rotationMatrixToQuaternion(r_odom_base, qx, qy, qz, qw);

        nav_msgs::msg::Odometry odom;
        odom.header.stamp = stamp;
        odom.header.frame_id = marker_odom_frame_id_;
        odom.child_frame_id = base_frame_id_;
        odom.pose.pose.position.x = t_odom_base[0];
        odom.pose.pose.position.y = t_odom_base[1];
        odom.pose.pose.position.z = t_odom_base[2];
        odom.pose.pose.orientation.x = qx;
        odom.pose.pose.orientation.y = qy;
        odom.pose.pose.orientation.z = qz;
        odom.pose.pose.orientation.w = qw;
        marker_odom_pub_->publish(odom);

        if (broadcast_marker_tf_) {
          geometry_msgs::msg::TransformStamped tf_msg;
          tf_msg.header = odom.header;
          tf_msg.child_frame_id = base_frame_id_;
          tf_msg.transform.translation.x = t_odom_base[0];
          tf_msg.transform.translation.y = t_odom_base[1];
          tf_msg.transform.translation.z = t_odom_base[2];
          tf_msg.transform.rotation = odom.pose.pose.orientation;
          tf_broadcaster_->sendTransform(tf_msg);
        }
      }
    }
  }

  if (need_debug && !out.debug_bgr.empty()) {
    std_msgs::msg::Header hdr;
    hdr.stamp = stamp;
    hdr.frame_id = laser_frame_id_;
    laser_debug_pub_->publish(*cv_bridge::CvImage(hdr, "bgr8", out.debug_bgr).toImageMsg());
  }
}

rcl_interfaces::msg::SetParametersResult MetroxNode::onParameterChange(
  const std::vector<rclcpp::Parameter> & params)
{
  rcl_interfaces::msg::SetParametersResult res;
  res.successful = true;

  bool update_hw_exp = false;
  bool update_laser_cfg = false;

  for (const auto & p : params) {
    const auto & name = p.get_name();
    if (name == "exposure_us") {
      exposure_us_ = p.as_int();
      update_hw_exp = true;
    } else if (name == "gain") {
      gain_ = p.as_int();
      update_hw_exp = true;
    } else if (name == "laser_power") {
      laser_power_ = p.as_int();
      if (driver_) {
        driver_->setLaserEnabled(laser_power_ > 0, laser_power_);
      }
    } else if (name == "laser_threshold") {
      laser_cfg_.threshold = p.as_double();
      update_laser_cfg = true;
    } else if (name == "laser_min_raw") {
      laser_cfg_.min_raw = p.as_int();
      update_laser_cfg = true;
    }
  }

  if (update_hw_exp && driver_) {
    driver_->setExposureGain(exposure_us_, gain_);
  }
  if (update_laser_cfg) {
    laser_pipeline_.updateLaserConfig(laser_cfg_);
  }
  return res;
}

}  // namespace metrox_ros2

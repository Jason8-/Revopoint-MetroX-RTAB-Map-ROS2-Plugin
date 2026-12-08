#include <cmath>
#include <string>

#include <gtest/gtest.h>

#include "metrox_ros2/calibration.hpp"
#include "metrox_ros2/laser_triangulation_pipeline.hpp"
#include "metrox_ros2/stereo_depth_pipeline.hpp"
#include "metrox_ros2/stub_driver.hpp"

#ifndef METROX_CALIB_DIR
#define METROX_CALIB_DIR "metrox_ros2/config"
#endif

using namespace metrox_ros2;

TEST(MetroxPipelinesOpenCV, FullFieldOnboardAndSgbm) {
  MetroXCalibration cal;
  std::string err;
  ASSERT_TRUE(loadCalibrationFromYamlFile(
    std::string(METROX_CALIB_DIR) + "/metrox_calibration.yaml", cal, err)) << err;

  DriverConfig dcfg;
  dcfg.mode = ScanMode::FULL_FIELD;
  dcfg.width = 800;
  dcfg.height = 600;
  dcfg.enable_rgb = true;
  dcfg.synthetic_mode = true;
  dcfg.calibration = cal;

  const MetroXFrame frame = StubMetroXDriver::generateSyntheticFrame(dcfg, 1, 1000000);
  ASSERT_FALSE(frame.depth_u16.empty());
  ASSERT_FALSE(frame.ir_left.empty());
  ASSERT_FALSE(frame.ir_right.empty());
  ASSERT_FALSE(frame.rgb_bgr.empty());

  StereoDepthPipeline::Config pcfg;
  pcfg.width = 800;
  pcfg.height = 600;
  pcfg.rgb_output_width = 800;
  pcfg.rgb_output_height = 600;
  pcfg.depth_source = DepthSource::ONBOARD;
  pcfg.register_depth_to_rgb = true;

  StereoDepthPipeline pipe;
  ASSERT_TRUE(pipe.initialize(cal, pcfg, err)) << err;
  const FullFieldOutput out_onboard = pipe.process(frame);
  EXPECT_EQ(out_onboard.rgb_image.cols, 800);
  EXPECT_EQ(out_onboard.rgb_image.rows, 600);
  EXPECT_EQ(out_onboard.depth_m.cols, 800);
  EXPECT_EQ(out_onboard.depth_m.rows, 600);
  EXPECT_GT(cv::countNonZero(out_onboard.depth_m > 0.0f), 5000);

  pcfg.depth_source = DepthSource::STEREO_SGBM;
  pcfg.register_depth_to_rgb = false;
  StereoDepthPipeline pipe_sgbm;
  ASSERT_TRUE(pipe_sgbm.initialize(cal, pcfg, err)) << err;
  const FullFieldOutput out_sgbm = pipe_sgbm.process(frame);
  EXPECT_GT(cv::countNonZero(out_sgbm.depth_m > 0.0f), 2000);
}

TEST(MetroxPipelinesOpenCV, LaserCrossed14AndMarkers) {
  MetroXCalibration cal;
  std::string err;
  ASSERT_TRUE(loadCalibrationFromYamlFile(
    std::string(METROX_CALIB_DIR) + "/metrox_calibration.yaml", cal, err)) << err;

  DriverConfig dcfg;
  dcfg.mode = ScanMode::LASER;
  dcfg.width = 800;
  dcfg.height = 600;
  dcfg.synthetic_mode = true;
  dcfg.synthetic_crossed_laser = true;
  dcfg.calibration = cal;

  const MetroXFrame frame = StubMetroXDriver::generateSyntheticFrame(dcfg, 2, 2000000);

  LaserTriangulationPipeline::Config lcfg;
  lcfg.width = 800;
  lcfg.height = 600;
  lcfg.detect_markers = true;
  lcfg.triangulation_method = TriangulationMethod::Q_MATRIX;

  LaserTriangulationPipeline pipe_q;
  ASSERT_TRUE(pipe_q.initialize(cal, lcfg, err)) << err;
  const LaserOutput out_q = pipe_q.process(frame);
  EXPECT_EQ(out_q.markers_3d.size(), 6u);
  EXPECT_GT(out_q.points.size(), 1500u);

  lcfg.triangulation_method = TriangulationMethod::TRIANGULATE_POINTS;
  LaserTriangulationPipeline pipe_tri;
  ASSERT_TRUE(pipe_tri.initialize(cal, lcfg, err)) << err;
  const LaserOutput out_tri = pipe_tri.process(frame);
  EXPECT_GT(out_tri.points.size(), 1500u);
}

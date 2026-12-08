# Revopoint MetroX RTAB-Map ROS 2 Plugin (`metrox_ros2`)

> **Experimental / Unofficial Project:** Community-developed C++17 ROS 2 driver bridge and real-time 3D triangulation plugin for the **Revopoint MetroX** 3D scanner (`VID 0x2207`, `PID 0x110c`), designed for live RGB-D and blue-laser SLAM + mesh reconstruction with **RTAB-Map** (`rtabmap_ros`). Not affiliated with or endorsed by Revopoint.

`metrox_ros2` supports both MetroX operating modes behind a unified `scan_mode` parameter (`full_field` vs. `laser`), includes a native Linux V4L2 + `libusb-1.0` HID driver alongside a clean stub interface for wrapping your own Linux driver callbacks, and ships with a built-in calibration-accurate synthetic simulator for offline pipeline testing.

---

## Architecture Overview

| Component | Description |
| :--- | :--- |
| **`metrox_core`** | Pure C++17 algorithmic core (`calibration`, `metrox_protocol`, `laser_core`, `marker_tracker`) with zero external dependencies. Parses both `metrox_calibration.yaml` and factory `camparam.yaml` + binary extrinsics (`LC_RT.bin`, `Prgb.bin`, `Distort.bin`), runs sub-pixel laser ridge extraction (`ZERO_FLANK_CENTROID`, `STEGER`, `GAUSSIAN_PEAK`), slope-aware curve linking across **7 parallel / 14 crossed** laser stripes, Hungarian + 2-opt epipolar-ordered stereo matching (and monotone epipolar DP), flying-edge depth cleaning, z-buffer RGB registration, and RANSAC + Kabsch SE(3) reflective marker tracking. |
| **`metrox_pipelines`** | OpenCV & hardware driver layer containing `NativeMetroXDriver` (V4L2 MMAP `Y16` / `MJPEG` + `libusb-1.0` HID Interface 4 control), `StubMetroXDriver` (external callback hook + synthetic generator), `StereoDepthPipeline` (Mode 1), and `LaserTriangulationPipeline` (Mode 2). |
| **`metrox_node`** | Multi-threaded ROS 2 node with single-slot latest-frame handoff, dynamic parameter tuning (`exposure_us`, `gain`, `laser_power`, `laser_threshold`), calibrated `/tf_static` broadcasting, and mode-specific ROS 2 publishers. |
| **`metrox_rtabmap.launch.py`** | Unified ROS 2 launch file switching cleanly between Mode 1 (`rgbd_odometry` + RGB-D `rtabmap`) and Mode 2 (`icp_odometry` + 3D point-cloud `rtabmap`), plus static TFs and `rtabmap_viz`. |

---

## Published ROS 2 Topics & TF Tree

### Frame Tree
- `metrox_link` → `metrox_depth_optical_frame` (optical frame convention: X-right, Y-down, Z-forward)
- `metrox_depth_optical_frame` → `metrox_laser_optical_frame` (identity)
- `metrox_depth_optical_frame` → `metrox_rgb_optical_frame` (calibrated static TF computed from `LC_RT.bin` / YAML extrinsics + `R1` and published on `/tf_static` by `metrox_node`)
- Optional `marker_odom` → `metrox_link` (when `publish_marker_odom:=true` and `broadcast_marker_tf:=true`)

### Mode 1: Full-Field Structured Light (`scan_mode:=full_field`)
| Topic | Type | Details |
| :--- | :--- | :--- |
| `/metrox/rgb/image_raw` | `sensor_msgs/msg/Image` | Undistorted RGB (`rgb8`), or rectified Left-IR grayscale fallback when `use_rgb_camera:=false` |
| `/metrox/rgb/camera_info` | `sensor_msgs/msg/CameraInfo` | Synchronized camera intrinsics matching the RGB stream |
| `/metrox/depth/image_raw` | `sensor_msgs/msg/Image` | Time-synchronized depth (`32FC1` meters or `16UC1` millimeters), registered to the RGB frame by default |
| `/metrox/depth/camera_info` | `sensor_msgs/msg/CameraInfo` | Synchronized depth intrinsics |

### Mode 2: Cross / Parallel Blue Laser (`scan_mode:=laser`)
| Topic | Type | Details |
| :--- | :--- | :--- |
| `/metrox/laser/points` | `sensor_msgs/msg/PointCloud2` | Triangulated 3D laser stripes (`x, y, z, intensity, rgb` in `metrox_laser_optical_frame`) |
| `/metrox/laser/markers` | `sensor_msgs/msg/PointCloud2` | Extracted 3D reflective marker centroids (`detect_markers:=true`) |
| `/metrox/laser/marker_array` | `visualization_msgs/msg/MarkerArray` | RViz sphere markers for detected reflective dots |
| `/metrox/marker_odom` | `nav_msgs/msg/Odometry` | Rigid SE(3) marker pose estimate for featureless surfaces (`publish_marker_odom:=true`) |
| `/metrox/laser/debug_image` | `sensor_msgs/msg/Image` | Stereo side-by-side peak & marker overlay (published lazily when subscribed) |

---

## Hardware & Calibration Nuances Handled Automatically

1. **Vertical Stereo Baseline (~145 mm Y-axis):** MetroX stereo IR cameras are mounted vertically (`|Ty| > |Tx|`), meaning epipolar lines run along image columns (`x = const`, disparity `y_L - y_R`). Both `StereoSGBM` (transposed internally) and laser curve/epipolar matching handle vertical and horizontal baselines automatically.
2. **Non-Zero `Q[3,3]` (Converged Optical Axes):** In factory calibration (`Q[3,3] ≈ 6.52`), `disp = 0` corresponds to `Z ≈ 320.1 mm`, so valid disparities span **both negative and positive values**. Disparity bounds `[d_lo, d_hi]` are computed directly from `Q` instead of discarding `disp <= 0`.
3. **Hardware-Rectified ISP Zero-Flanks:** Onboard Rockchip pre-ISP frames are already hardware-rectified (`frames_pre_rectified: true`) and exhibit 0-intensity flanking trenches next to laser stripes. A 4-tap outer median background estimator + zero-flank-bounded centroiding prevents sub-pixel bias. Set `frames_pre_rectified: false` if using raw unrectified frames calibrated with `camera_calibration`.
4. **Metric Units (`m`) & TF Polarity:** Factory calibration files are in millimeters; all ROS 2 `PointCloud2`, `32FC1` depth images, `CameraInfo`, and `tf2` transforms are scaled to **meters** (`unit_scale_to_m = 0.001`).

---

## Prerequisites & Build (ROS 2 Humble / Jazzy)

### 1. Install System Dependencies
Replace `$ROS_DISTRO` with `humble` (Ubuntu 22.04) or `jazzy` (Ubuntu 24.04):

```bash
sudo apt-get update
sudo apt-get install -y \
  ros-$ROS_DISTRO-rtabmap-ros \
  ros-$ROS_DISTRO-cv-bridge \
  ros-$ROS_DISTRO-image-transport \
  ros-$ROS_DISTRO-tf2-ros \
  libopencv-dev \
  libusb-1.0-0-dev \
  pkg-config
```

### 2. Clone into a ROS 2 Workspace & Install udev Rules
```bash
mkdir -p ~/metrox_ws/src
cd ~/metrox_ws/src
git clone https://github.com/Jason8-/Revopoint-MetroX-RTAB-Map-ROS2-Plugin.git

sudo cp Revopoint-MetroX-RTAB-Map-ROS2-Plugin/udev/99-revopoint-metrox.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger
```

### 3. Build & Run Tests with `colcon`
```bash
cd ~/metrox_ws
source /opt/ros/$ROS_DISTRO/setup.bash
colcon build --packages-select metrox_ros2 --cmake-args -DCMAKE_BUILD_TYPE=Release
colcon test --packages-select metrox_ros2
colcon test-result --verbose
```

#### Standalone Pure-C++ Core Tests (No ROS 2 / OpenCV Required)
From the repository root:
```bash
g++ -std=c++17 -O2 -Wall -Wextra -Werror \
  -Imetrox_ros2/include \
  metrox_ros2/src/calibration.cpp \
  metrox_ros2/src/metrox_protocol.cpp \
  metrox_ros2/src/laser_core.cpp \
  metrox_ros2/src/marker_tracker.cpp \
  metrox_ros2/test/test_metrox_core.cpp \
  -o /tmp/test_metrox_core && /tmp/test_metrox_core && rm -f /tmp/test_metrox_core
```

---

## Usage

### Mode 1: Full-Field Structured Light (`scan_mode:=full_field`)
Launches `metrox_node`, static TFs, `rgbd_odometry`, `rtabmap`, and `rtabmap_viz`:

```bash
source ~/metrox_ws/install/setup.bash
ros2 launch metrox_ros2 metrox_rtabmap.launch.py scan_mode:=full_field
```

Useful Mode 1 overrides:
- Compute depth on-host with `StereoSGBM` instead of onboard depth: `depth_source:=stereo_sgbm`
- Publish `16UC1` depth in millimeters: `depth_encoding:=16UC1`
- Use monochrome Left-IR instead of the RGB camera: `use_rgb_camera:=false`

### Mode 2: Cross / Parallel Blue Laser (`scan_mode:=laser`)
Launches `metrox_node`, static TFs, `icp_odometry`, `rtabmap`, and `rtabmap_viz` tuned for small-to-medium object scanning (`Icp/VoxelSize:=0.0015`, `Icp/MaxCorrespondenceDistance:=0.015`):

```bash
source ~/metrox_ws/install/setup.bash
ros2 launch metrox_ros2 metrox_rtabmap.launch.py \
  scan_mode:=laser \
  width:=1600 height:=1200 \
  exposure_us:=1200 gain:=4
```

Useful Mode 2 overrides:
- Select centerline detector (`zero_flank_centroid`, `steger`, or `gaussian_peak`): `laser_centerline_method:=steger`
- Select stereo matcher (`curve_1to1` or `epipolar_dp`): `laser_matching_mode:=epipolar_dp`
- Select triangulation backend (`q_matrix` or `triangulate_points`): `laser_triangulation_method:=triangulate_points`
- Enable reflective marker motion guess for `icp_odometry` on smooth/featureless objects:
  ```bash
  ros2 launch metrox_ros2 metrox_rtabmap.launch.py \
    scan_mode:=laser \
    detect_markers:=true \
    publish_marker_odom:=true \
    icp_guess_frame_id:=marker_odom
  ```

### Offline Synthetic Verification (No Scanner Required)
Test the complete ROS 2 + RTAB-Map pipeline offline using the calibration-accurate synthetic stream:

```bash
# Mode 1: Full-Field RGB-D simulation
ros2 launch metrox_ros2 metrox_rtabmap.launch.py \
  scan_mode:=full_field driver_backend:=stub synthetic_mode:=true

# Mode 2: 14-line Crossed Blue Laser + Markers simulation
ros2 launch metrox_ros2 metrox_rtabmap.launch.py \
  scan_mode:=laser driver_backend:=stub synthetic_mode:=true synthetic_crossed_laser:=true
```

---

## Launch Arguments Reference

| Argument | Default | Description |
| :--- | :--- | :--- |
| `scan_mode` | `full_field` | `full_field` (RGB-D SLAM) or `laser` (3D point-cloud ICP SLAM) |
| `driver_backend` | `v4l2_libusb` | `v4l2_libusb` (built-in Linux driver) or `stub` (custom driver / synthetic) |
| `synthetic_mode` | `false` | Enable synthetic stereo/depth/laser frame generation (`stub` backend) |
| `calibration_file` | `config/metrox_calibration.yaml` | Path to `metrox_calibration.yaml` or factory `camparam.yaml` |
| `width` / `height` | `800` / `600` | Stereo IR sensor resolution (`800x600` or `1600x1200` 2MP laser) |
| `depth_source` | `auto` | `auto`, `onboard`, or `stereo_sgbm` |
| `depth_encoding` | `32FC1` | `32FC1` (meters) or `16UC1` (millimeters) |
| `laser_centerline_method` | `zero_flank_centroid` | `zero_flank_centroid`, `steger`, or `gaussian_peak` |
| `laser_matching_mode` | `curve_1to1` | `curve_1to1` (Hungarian + 2-opt) or `epipolar_dp` |
| `detect_markers` | `true` | Extract 3D retro-reflective circular markers in laser mode |
| `publish_marker_odom` | `false` | Publish marker-based SE(3) odometry on `/metrox/marker_odom` |
| `icp_guess_frame_id` | `""` | Optional TF frame (e.g., `marker_odom`) passed to `icp_odometry` |
| `use_viz` | `true` | Launch `rtabmap_viz` for live 3D display and mesh export |
| `delete_db_on_start` | `true` | Pass `-d` to `rtabmap` to start with a fresh database |

---

## Plugging In Your Own Custom Linux Driver

To wrap an existing C/C++ Linux driver instead of using `NativeMetroXDriver`:
1. Edit the marked `TODO(user)` blocks in [metrox_ros2/src/stub_driver.cpp](metrox_ros2/src/stub_driver.cpp) (`initialize`, `start`, `stop`, `setExposureGain`, `setLaserEnabled`).
2. Inside your driver's frame callback, populate a `metrox_ros2::MetroXFrame` (`ir_left`, `ir_right`, optional `depth_u16`, optional `rgb_bgr`, `timestamp_ns`) and call `pushExternalFrame(std::move(frame))` on `StubMetroXDriver` (or `MetroxNode::pushExternalFrame`).
3. Launch with `driver_backend:=stub synthetic_mode:=false`.

---

## Calibration Guide (`metrox_calibration.yaml` & `camera_calibration`)

[metrox_ros2/config/metrox_calibration.yaml](metrox_ros2/config/metrox_calibration.yaml) ships pre-populated with a working template so synthetic testing works out of the box. For your own MetroX unit:

- **Option A — Factory Calibration Dump:** Point `calibration_file:=/path/to/camparam.yaml`. When `LC_RT.bin`, `Prgb.bin`, and `Distort.bin` reside in the same directory, `metrox_node` loads RGB intrinsics and Depth-to-RGB extrinsics automatically.
- **Option B — ROS 2 `camera_calibration`:**
  1. Run stereo checkerboard calibration on raw left/right IR image topics:
     ```bash
     ros2 run camera_calibration cameracalibrator \
       --size 8x6 --square 0.020 \
       --ros-args -r left:=/metrox/ir_left/image_raw -r right:=/metrox/ir_right/image_raw
     ```
  2. Copy `K1`, `D1`, `K2`, `D2`, `R`, `T`, `R1`, `R2`, `P1`, `P2`, and `Q` into `metrox_ros2/config/metrox_calibration.yaml`.
  3. Set `calibration_units: "m"` (since `camera_calibration` outputs meters) and `frames_pre_rectified: false` if your calibration was computed on unrectified frames so `StereoDepthPipeline` and `LaserTriangulationPipeline` apply `cv::initUndistortRectifyMap` + `cv::remap`.

---

## Live Visualization & Mesh Export

- **Live GUI (`rtabmap_viz`):** Enabled by default (`use_viz:=true`). During or after scanning, use **File → Export 3D clouds (.ply, .pcd, .obj)...** or **Export 3D meshes...** (Poisson / Greedy Projection triangulation).
- **Headless CLI Export:** After closing the scan (`~/.ros/rtabmap.db`):
  ```bash
  rtabmap-export --mesh --poisson_depth 9 --output metrox_scan ~/.ros/rtabmap.db
  ```

---

## Repository Layout

```text
.
├── .gitignore
├── LICENSE
├── README.md
├── udev/
│   └── 99-revopoint-metrox.rules
└── metrox_ros2/
    ├── CMakeLists.txt
    ├── package.xml
    ├── config/
    │   ├── metrox_calibration.yaml
    │   └── metrox_params.yaml
    ├── include/metrox_ros2/
    │   ├── calibration.hpp
    │   ├── driver_interface.hpp
    │   ├── laser_core.hpp
    │   ├── laser_triangulation_pipeline.hpp
    │   ├── marker_tracker.hpp
    │   ├── metrox_node.hpp
    │   ├── metrox_protocol.hpp
    │   ├── native_metrox_driver.hpp
    │   ├── stereo_depth_pipeline.hpp
    │   └── stub_driver.hpp
    ├── launch/
    │   └── metrox_rtabmap.launch.py
    ├── src/
    │   ├── calibration.cpp
    │   ├── laser_core.cpp
    │   ├── laser_triangulation_pipeline.cpp
    │   ├── main.cpp
    │   ├── marker_tracker.cpp
    │   ├── metrox_node.cpp
    │   ├── metrox_protocol.cpp
    │   ├── native_metrox_driver.cpp
    │   ├── stereo_depth_pipeline.cpp
    │   └── stub_driver.cpp
    └── test/
        ├── test_metrox_core.cpp
        └── test_pipelines_opencv.cpp
```

---

## License

Licensed under the [MIT License](LICENSE).

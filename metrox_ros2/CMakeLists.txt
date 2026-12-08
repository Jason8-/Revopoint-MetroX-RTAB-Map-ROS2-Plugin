cmake_minimum_required(VERSION 3.16)
project(metrox_ros2 VERSION 0.2.0 LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
  if(CMAKE_BUILD_TYPE STREQUAL "Release" OR NOT CMAKE_BUILD_TYPE)
    add_compile_options(-O3)
  endif()
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(image_transport REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc calib3d imgcodecs videoio)

find_package(OpenMP QUIET)
find_package(PkgConfig QUIET)
if(PkgConfig_FOUND)
  pkg_check_modules(LIBUSB QUIET libusb-1.0)
endif()

# ---------------------------------------------------------------------------
# 1. Pure C++17 core library (protocol, YAML/.bin calibration, laser & marker math)
# ---------------------------------------------------------------------------
add_library(metrox_core SHARED
  src/calibration.cpp
  src/metrox_protocol.cpp
  src/laser_core.cpp
  src/marker_tracker.cpp
)
target_include_directories(metrox_core
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_compile_features(metrox_core PUBLIC cxx_std_17)

# ---------------------------------------------------------------------------
# 2. OpenCV & Linux hardware driver pipelines library
# ---------------------------------------------------------------------------
add_library(metrox_pipelines SHARED
  src/stub_driver.cpp
  src/native_metrox_driver.cpp
  src/stereo_depth_pipeline.cpp
  src/laser_triangulation_pipeline.cpp
)
target_include_directories(metrox_pipelines
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
    ${OpenCV_INCLUDE_DIRS}
)
target_link_libraries(metrox_pipelines
  PUBLIC
    metrox_core
    ${OpenCV_LIBS}
)
if(OpenMP_CXX_FOUND)
  target_link_libraries(metrox_pipelines PRIVATE OpenMP::OpenMP_CXX)
endif()
if(LIBUSB_FOUND)
  target_compile_definitions(metrox_pipelines PUBLIC METROX_HAS_LIBUSB=1)
  target_include_directories(metrox_pipelines PRIVATE ${LIBUSB_INCLUDE_DIRS})
  target_link_libraries(metrox_pipelines PRIVATE ${LIBUSB_LIBRARIES})
  if(LIBUSB_LIBRARY_DIRS)
    target_link_directories(metrox_pipelines PRIVATE ${LIBUSB_LIBRARY_DIRS})
  endif()
else()
  message(WARNING "libusb-1.0 not found; native MetroX HID control will be disabled (V4L2 + stub remain available)")
endif()

# ---------------------------------------------------------------------------
# 3. ROS 2 node executable
# ---------------------------------------------------------------------------
add_executable(metrox_node
  src/metrox_node.cpp
  src/main.cpp
)
target_include_directories(metrox_node
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(metrox_node
  metrox_pipelines
)
ament_target_dependencies(metrox_node
  rclcpp
  sensor_msgs
  geometry_msgs
  nav_msgs
  std_msgs
  visualization_msgs
  cv_bridge
  image_transport
  tf2
  tf2_ros
)

# ---------------------------------------------------------------------------
# Install artifacts
# ---------------------------------------------------------------------------
install(TARGETS metrox_core metrox_pipelines
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS metrox_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

# ---------------------------------------------------------------------------
# Unit tests
# ---------------------------------------------------------------------------
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_metrox_core test/test_metrox_core.cpp)
  if(TARGET test_metrox_core)
    target_compile_definitions(test_metrox_core PRIVATE
      METROX_USE_GTEST=1
      METROX_CALIB_DIR="${CMAKE_CURRENT_SOURCE_DIR}/config"
    )
    target_link_libraries(test_metrox_core metrox_core)
  endif()

  ament_add_gtest(test_pipelines_opencv test/test_pipelines_opencv.cpp)
  if(TARGET test_pipelines_opencv)
    target_compile_definitions(test_pipelines_opencv PRIVATE
      METROX_CALIB_DIR="${CMAKE_CURRENT_SOURCE_DIR}/config"
    )
    target_link_libraries(test_pipelines_opencv metrox_pipelines)
  endif()
endif()

ament_export_include_directories(include)
ament_export_libraries(metrox_core metrox_pipelines)
ament_package()

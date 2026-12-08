"""Dual-mode RTAB-Map launch file for the Revopoint MetroX 3D scanner (ROS 2 Humble / Jazzy)."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _as_bool(val: str) -> bool:
    return val.strip().lower() in ("true", "1", "yes", "on")


def _build_nodes(context):
    pkg_share = get_package_share_directory("metrox_ros2")
    params_file = os.path.join(pkg_share, "config", "metrox_params.yaml")

    scan_mode = LaunchConfiguration("scan_mode").perform(context).strip().lower()
    if scan_mode not in ("full_field", "laser"):
        raise ValueError(f"Unsupported scan_mode='{scan_mode}'; expected 'full_field' or 'laser'")

    driver_backend = LaunchConfiguration("driver_backend").perform(context)
    synthetic_mode = _as_bool(LaunchConfiguration("synthetic_mode").perform(context))
    synthetic_crossed_laser = _as_bool(
        LaunchConfiguration("synthetic_crossed_laser").perform(context)
    )
    calibration_file = LaunchConfiguration("calibration_file").perform(context)
    width = int(LaunchConfiguration("width").perform(context))
    height = int(LaunchConfiguration("height").perform(context))
    exposure_us = int(LaunchConfiguration("exposure_us").perform(context))
    gain = int(LaunchConfiguration("gain").perform(context))
    laser_power = int(LaunchConfiguration("laser_power").perform(context))
    target_fps = float(LaunchConfiguration("target_fps").perform(context))

    depth_source = LaunchConfiguration("depth_source").perform(context)
    depth_encoding = LaunchConfiguration("depth_encoding").perform(context)
    use_rgb_camera = _as_bool(LaunchConfiguration("use_rgb_camera").perform(context))
    register_depth_to_rgb = _as_bool(LaunchConfiguration("register_depth_to_rgb").perform(context))
    laser_centerline_method = LaunchConfiguration("laser_centerline_method").perform(context)
    laser_matching_mode = LaunchConfiguration("laser_matching_mode").perform(context)
    laser_triangulation_method = LaunchConfiguration("laser_triangulation_method").perform(context)
    detect_markers = _as_bool(LaunchConfiguration("detect_markers").perform(context))
    publish_marker_odom = _as_bool(LaunchConfiguration("publish_marker_odom").perform(context))
    icp_guess_frame_id = LaunchConfiguration("icp_guess_frame_id").perform(context).strip()

    approx_sync = _as_bool(LaunchConfiguration("approx_sync").perform(context))
    use_viz = _as_bool(LaunchConfiguration("use_viz").perform(context))
    delete_db = _as_bool(LaunchConfiguration("delete_db_on_start").perform(context))
    database_path = os.path.expanduser(LaunchConfiguration("database_path").perform(context))
    publish_launch_rgb_tf = _as_bool(LaunchConfiguration("publish_launch_rgb_tf").perform(context))

    actions = []

    # 1. Revopoint MetroX C++ ROS 2 driver node
    actions.append(
        Node(
            package="metrox_ros2",
            executable="metrox_node",
            name="metrox_node",
            output="screen",
            parameters=[
                params_file,
                {
                    "scan_mode": scan_mode,
                    "driver_backend": driver_backend,
                    "synthetic_mode": synthetic_mode,
                    "synthetic_crossed_laser": synthetic_crossed_laser,
                    "calibration_file": calibration_file,
                    "width": width,
                    "height": height,
                    "exposure_us": exposure_us,
                    "gain": gain,
                    "laser_power": laser_power,
                    "target_fps": target_fps,
                    "depth_source": depth_source,
                    "depth_encoding": depth_encoding,
                    "use_rgb_camera": use_rgb_camera,
                    "register_depth_to_rgb": register_depth_to_rgb,
                    "laser_centerline_method": laser_centerline_method,
                    "laser_matching_mode": laser_matching_mode,
                    "laser_triangulation_method": laser_triangulation_method,
                    "detect_markers": detect_markers,
                    "publish_marker_odom": publish_marker_odom,
                    "broadcast_marker_tf": bool(icp_guess_frame_id),
                },
            ],
        )
    )

    # 2. Static TF tree:
    #    metrox_link (X-fwd, Y-left, Z-up) -> optical frames (X-right, Y-down, Z-fwd)
    actions.append(
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="metrox_link_to_depth_optical",
            arguments=[
                "--x", "0.0",
                "--y", "0.0",
                "--z", "0.0",
                "--roll", "-1.57079632679",
                "--pitch", "0.0",
                "--yaw", "-1.57079632679",
                "--frame-id", "metrox_link",
                "--child-frame-id", "metrox_depth_optical_frame",
            ],
        )
    )

    actions.append(
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="metrox_depth_to_laser_optical",
            arguments=[
                "--x", "0.0",
                "--y", "0.0",
                "--z", "0.0",
                "--roll", "0.0",
                "--pitch", "0.0",
                "--yaw", "0.0",
                "--frame-id", "metrox_depth_optical_frame",
                "--child-frame-id", "metrox_laser_optical_frame",
            ],
        )
    )

    # Optional launch-time static TF to RGB optical frame (disabled by default because
    # metrox_node publishes the exact calibrated transform from LC_RT/YAML onto /tf_static).
    if publish_launch_rgb_tf:
        actions.append(
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                name="metrox_depth_to_rgb_optical",
                arguments=[
                    "--x", "-0.0004",
                    "--y", "-0.0363",
                    "--z", "0.0069",
                    "--roll", "0.0",
                    "--pitch", "0.0",
                    "--yaw", "0.0",
                    "--frame-id", "metrox_depth_optical_frame",
                    "--child-frame-id", "metrox_rgb_optical_frame",
                ],
            )
        )

    rtabmap_args = ["-d"] if delete_db else []

    # 3. Mode-specific RTAB-Map Odometry, SLAM, and Visualization
    if scan_mode == "full_field":
        # Note: all RTAB-Map core parameters containing '/' MUST be strings.
        rgbd_odom_params = {
            "frame_id": "metrox_link",
            "odom_frame_id": "odom",
            "publish_tf": True,
            "wait_for_transform": 0.2,
            "approx_sync": approx_sync,
            "subscribe_depth": True,
            "subscribe_rgb": True,
            "Odom/Strategy": "0",
            "Odom/ResetCountdown": "1",
            "Vis/MinInliers": "12",
            "Vis/MaxDepth": "0.80",
            "Vis/FeatureType": "6",  # GFTT/BRIEF
        }

        rtabmap_ff_params = {
            "frame_id": "metrox_link",
            "odom_frame_id": "odom",
            "map_frame_id": "map",
            "database_path": database_path,
            "subscribe_depth": True,
            "subscribe_rgb": True,
            "subscribe_scan_cloud": False,
            "approx_sync": approx_sync,
            "wait_for_transform": 0.2,
            "Rtabmap/DetectionRate": "5.0",
            "RGBD/LinearUpdate": "0.01",
            "RGBD/AngularUpdate": "0.05",
            "RGBD/ProximityBySpace": "true",
            "Mem/IncrementalMemory": "true",
            "Mem/InitWMWithAllNodes": "false",
            "Grid/FromDepth": "true",
            "Grid/CellSize": "0.002",
            "Grid/RangeMax": "0.75",
            "Grid/RangeMin": "0.10",
            "Vis/MinInliers": "12",
        }

        rgbd_remaps = [
            ("rgb/image", "/metrox/rgb/image_raw"),
            ("rgb/camera_info", "/metrox/rgb/camera_info"),
            ("depth/image", "/metrox/depth/image_raw"),
        ]

        actions.append(
            Node(
                package="rtabmap_odom",
                executable="rgbd_odometry",
                namespace="rtabmap",
                name="rgbd_odometry",
                output="screen",
                parameters=[rgbd_odom_params],
                remappings=rgbd_remaps,
            )
        )

        actions.append(
            Node(
                package="rtabmap_slam",
                executable="rtabmap",
                namespace="rtabmap",
                name="rtabmap",
                output="screen",
                arguments=rtabmap_args,
                parameters=[rtabmap_ff_params],
                remappings=rgbd_remaps,
            )
        )

        if use_viz:
            actions.append(
                Node(
                    package="rtabmap_viz",
                    executable="rtabmap_viz",
                    namespace="rtabmap",
                    name="rtabmap_viz",
                    output="screen",
                    parameters=[
                        {
                            "frame_id": "metrox_link",
                            "odom_frame_id": "odom",
                            "subscribe_depth": True,
                            "subscribe_rgb": True,
                            "subscribe_odom_info": True,
                            "approx_sync": approx_sync,
                        }
                    ],
                    remappings=rgbd_remaps,
                )
            )
    else:
        # Mode 2: Cross / Parallel Blue Laser -> 3D ICP Odometry + PointCloud SLAM
        icp_odom_params = {
            "frame_id": "metrox_link",
            "odom_frame_id": "odom",
            "publish_tf": True,
            "wait_for_transform": 0.2,
            "scan_cloud_max_points": 0,
            "Odom/ResetCountdown": "2",
            "OdomF2M/ScanSubtractRadius": "0.0015",
            "OdomF2M/ScanMaxSize": "30000",
            "Icp/VoxelSize": "0.0015",
            "Icp/MaxCorrespondenceDistance": "0.015",
            "Icp/PointToPlane": "true",
            "Icp/PointToPlaneK": "10",
            "Icp/PointToPlaneRadius": "0.01",
            "Icp/Iterations": "30",
            "Icp/Epsilon": "0.0001",
            "Icp/CorrespondenceRatio": "0.15",
            "Icp/MaxTranslation": "0.08",
            "Icp/MaxRotation": "0.5",
        }
        if icp_guess_frame_id:
            icp_odom_params["guess_frame_id"] = icp_guess_frame_id

        rtabmap_laser_params = {
            "frame_id": "metrox_link",
            "odom_frame_id": "odom",
            "map_frame_id": "map",
            "database_path": database_path,
            "subscribe_depth": False,
            "subscribe_rgb": False,
            "subscribe_scan_cloud": True,
            "approx_sync": False,
            "wait_for_transform": 0.2,
            "Rtabmap/DetectionRate": "10.0",
            "RGBD/LinearUpdate": "0.005",
            "RGBD/AngularUpdate": "0.03",
            "RGBD/ProximityBySpace": "true",
            "RGBD/ProximityPathMaxNeighbors": "10",
            "Reg/Strategy": "1",  # 1 = ICP
            "Icp/VoxelSize": "0.0015",
            "Icp/MaxCorrespondenceDistance": "0.020",
            "Icp/PointToPlane": "true",
            "Icp/CorrespondenceRatio": "0.15",
            "Grid/FromDepth": "false",
            "Grid/CellSize": "0.0015",
            "Grid/RangeMax": "0.75",
            "Grid/RangeMin": "0.10",
        }

        laser_remaps = [("scan_cloud", "/metrox/laser/points")]

        actions.append(
            Node(
                package="rtabmap_odom",
                executable="icp_odometry",
                namespace="rtabmap",
                name="icp_odometry",
                output="screen",
                parameters=[icp_odom_params],
                remappings=laser_remaps,
            )
        )

        actions.append(
            Node(
                package="rtabmap_slam",
                executable="rtabmap",
                namespace="rtabmap",
                name="rtabmap",
                output="screen",
                arguments=rtabmap_args,
                parameters=[rtabmap_laser_params],
                remappings=laser_remaps,
            )
        )

        if use_viz:
            actions.append(
                Node(
                    package="rtabmap_viz",
                    executable="rtabmap_viz",
                    namespace="rtabmap",
                    name="rtabmap_viz",
                    output="screen",
                    parameters=[
                        {
                            "frame_id": "metrox_link",
                            "odom_frame_id": "odom",
                            "subscribe_depth": False,
                            "subscribe_rgb": False,
                            "subscribe_scan_cloud": True,
                            "subscribe_odom_info": True,
                            "approx_sync": False,
                        }
                    ],
                    remappings=laser_remaps,
                )
            )

    return actions


def generate_launch_description() -> LaunchDescription:
    default_calib = PathJoinSubstitution(
        [FindPackageShare("metrox_ros2"), "config", "metrox_calibration.yaml"]
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "scan_mode",
                default_value="full_field",
                choices=["full_field", "laser"],
                description="MetroX operating mode: 'full_field' (RGB-D) or 'laser' (blue laser cloud)",
            ),
            DeclareLaunchArgument(
                "driver_backend",
                default_value="v4l2_libusb",
                choices=["v4l2_libusb", "stub"],
                description="Hardware backend: 'v4l2_libusb' or 'stub'",
            ),
            DeclareLaunchArgument("synthetic_mode", default_value="false"),
            DeclareLaunchArgument("synthetic_crossed_laser", default_value="true"),
            DeclareLaunchArgument("calibration_file", default_value=default_calib),
            DeclareLaunchArgument("width", default_value="800"),
            DeclareLaunchArgument("height", default_value="600"),
            DeclareLaunchArgument("exposure_us", default_value="1350"),
            DeclareLaunchArgument("gain", default_value="8"),
            DeclareLaunchArgument("laser_power", default_value="255"),
            DeclareLaunchArgument("target_fps", default_value="15.0"),
            DeclareLaunchArgument("depth_source", default_value="auto"),
            DeclareLaunchArgument("depth_encoding", default_value="32FC1"),
            DeclareLaunchArgument("use_rgb_camera", default_value="true"),
            DeclareLaunchArgument("register_depth_to_rgb", default_value="true"),
            DeclareLaunchArgument(
                "laser_centerline_method", default_value="zero_flank_centroid"
            ),
            DeclareLaunchArgument("laser_matching_mode", default_value="curve_1to1"),
            DeclareLaunchArgument("laser_triangulation_method", default_value="q_matrix"),
            DeclareLaunchArgument("detect_markers", default_value="true"),
            DeclareLaunchArgument("publish_marker_odom", default_value="false"),
            DeclareLaunchArgument(
                "icp_guess_frame_id",
                default_value="",
                description="Optional TF frame (e.g. 'marker_odom') used as motion guess for icp_odometry",
            ),
            DeclareLaunchArgument("approx_sync", default_value="false"),
            DeclareLaunchArgument("use_viz", default_value="true"),
            DeclareLaunchArgument("delete_db_on_start", default_value="true"),
            DeclareLaunchArgument("database_path", default_value="~/.ros/rtabmap.db"),
            DeclareLaunchArgument("publish_launch_rgb_tf", default_value="false"),
            OpaqueFunction(function=_build_nodes),
        ]
    )

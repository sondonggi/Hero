from launch import LaunchDescription
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution, TextSubstitution
from launch_ros.substitutions import FindPackageShare
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.conditions import IfCondition
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import os
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    hero_package_dir = get_package_share_directory("hero")

    # --- Paths ---
    xacro_file = PathJoinSubstitution([
        FindPackageShare("hero"), "urdf", "amr_robot_inwheel.xacro"
    ])
    robot_description = {
        "robot_description": ParameterValue(
            Command([TextSubstitution(text="xacro "), xacro_file]),
            value_type=str,
        )
    }

    nav2_param_file = os.path.join(hero_package_dir, "config", "nav2_params.yaml")
    map_file = os.path.join(hero_package_dir, "maps", "map", "my_map.yaml")
    pcd_map_file = os.path.join(hero_package_dir, "maps", "map", "scans.pcd")

    fastlio_config = os.path.join(hero_package_dir, "config", "fastlio_mid360.yaml")
    pc2ls_config = os.path.join(hero_package_dir, "config", "pointcloud_to_laserscan.yaml")

    # Persisted last pose lives outside the (reinstalled) package share so it
    # survives colcon rebuilds; HERO_LAST_POSE_FILE can override the location.
    last_pose_file = os.environ.get(
        "HERO_LAST_POSE_FILE",
        os.path.join(os.path.expanduser("~"), ".hero", "last_pose.txt"),
    )

    livox_config_path = os.path.join(
        get_package_share_directory("livox_ros_driver2"),
        "config", "MID360_config.json"
    )

    def float_param(name):
        return ParameterValue(LaunchConfiguration(name), value_type=float)

    def int_param(name):
        return ParameterValue(LaunchConfiguration(name), value_type=int)

    def bool_param(name):
        return ParameterValue(LaunchConfiguration(name), value_type=bool)

    return LaunchDescription([
        DeclareLaunchArgument("pcd_map_path", default_value=pcd_map_file),
        # 2026-06-18: loc_eval A/B 결과 dense 설정 채택(회전 보정지터 12.5->8.2mm).
        # ndt_resolution 0.8->0.5, voxel_leaf 0.2->0.1, scan_voxel 0.3->0.15.
        # 희박 맵에서 점을 덜 버려 정합/회전안정 개선. CPU 부하 시 0.5/0.15/0.6 로 절충.
        DeclareLaunchArgument("ndt_resolution", default_value="0.5"),
        DeclareLaunchArgument("ndt_step_size", default_value="0.1"),
        # 0.01이면 PCL NDT가 1회 반복 후 멈춰 매칭당 ~0.1m밖에 못 당긴다(10/23 벤치).
        DeclareLaunchArgument("ndt_epsilon", default_value="0.0001"),
        DeclareLaunchArgument("ndt_max_iterations", default_value="50"),
        DeclareLaunchArgument("voxel_leaf_size", default_value="0.1"),
        DeclareLaunchArgument("scan_voxel_leaf_size", default_value="0.15"),
        # 매칭은 2 Hz + alpha 0.7 + 0.2s 보간(위치·방향 모두, 로봇 위치 기준).
        # trans/yaw 한도까지 줄이면 맵 원점(0,0) 정렬이 못 따라가서
        # home 근처가 밀린 것처럼 보인다. 한도는 원래대로 둔다.
        # 천장+12m 스캔이면 매칭 1회 ~250ms라 4 Hz는 여유가 없다.
        DeclareLaunchArgument("match_frequency", default_value="2.0"),
        DeclareLaunchArgument("min_scan_points", default_value="200"),
        DeclareLaunchArgument("ndt_smoothing_alpha", default_value="0.25"), ##0.4 11/10: 정지 중에도 매칭이 4~5cm씩 흔들려 좁은 복도에서 좌우 5~7cm 흔들림
        # 0.25만 쓰면 긴 직선(T1->M3-C9-33)에서 FAST-LIO 오차를 못 따라가 20~85cm로 벌어지고 1m 넘으면 거부됨(11/10 21:36, 거부 20회).
        # 차이가 noise_band 보다 크면 실제 드리프트로 보고 drift_alpha 로 빨리 따라간다.
        DeclareLaunchArgument("ndt_drift_alpha", default_value="0.5"),
        DeclareLaunchArgument("ndt_noise_band_m", default_value="0.10"),
        DeclareLaunchArgument("ndt_score_threshold", default_value="3.0"),
        DeclareLaunchArgument("use_local_map_crop", default_value="true"),
        DeclareLaunchArgument("local_map_radius", default_value="12.0"),  ##4.0 10/23: 실제 스캔 벤치에서 4m는 0.3m 밀림도 복구 실패 다수
        DeclareLaunchArgument("local_map_min_points", default_value="500"),
        DeclareLaunchArgument("multi_resolution_ndt", default_value="true"),
        DeclareLaunchArgument("ndt_coarse_resolution_factor", default_value="2.0"),
        DeclareLaunchArgument("gicp_fallback_enabled", default_value="true"),
        DeclareLaunchArgument("matcher", default_value="ndt"),
        DeclareLaunchArgument("gicp_max_iterations", default_value="50"),
        DeclareLaunchArgument("gicp_max_correspondence_distance", default_value="2.0"),
        DeclareLaunchArgument("gicp_transformation_epsilon", default_value="0.001"),
        DeclareLaunchArgument("gicp_euclidean_fitness_epsilon", default_value="0.001"),
        DeclareLaunchArgument("gicp_score_threshold", default_value="1.0"),
        DeclareLaunchArgument("max_correction_trans", default_value="0.30"),
        DeclareLaunchArgument("max_correction_yaw_deg", default_value="8.0"),
        DeclareLaunchArgument("correction_duration", default_value="0.5"), ##0.2 11/10: 매칭 주기(0.5s) 전체에 나눠 적용해 계단식 보정을 없앤다
        DeclareLaunchArgument("tf_publish_period_ms", default_value="20.0"),
        DeclareLaunchArgument("max_imu_extrapolation_sec", default_value="0.50"),
        DeclareLaunchArgument("max_cloud_odom_sync_error_sec", default_value="0.10"),
        DeclareLaunchArgument("map_odom_publish_period_ms", default_value="0.0"),
        DeclareLaunchArgument("scan_range_min", default_value="1.0"), ### 0.3 10/23
        DeclareLaunchArgument("scan_range_max", default_value="12.0"), ### 4.0 10/23
        DeclareLaunchArgument("scan_z_min", default_value="-0.2"),
        DeclareLaunchArgument("scan_z_max", default_value="3.2"), ##10/23
        DeclareLaunchArgument("map_z_min", default_value="-0.2"),
        DeclareLaunchArgument("map_z_max", default_value="3.5"), ###1.2 10/22, 10/23
        DeclareLaunchArgument("front_stop_enabled", default_value="true"),
        DeclareLaunchArgument("front_stop_distance", default_value="0.7"),
        DeclareLaunchArgument("front_clear_distance", default_value="0.8"),
        DeclareLaunchArgument("front_stop_angle_deg", default_value="30.0"),
        DeclareLaunchArgument("front_min_valid_range", default_value="0.05"),
        DeclareLaunchArgument("front_lidar_offset_x", default_value="0.269"),
        DeclareLaunchArgument("front_lidar_offset_y", default_value="-0.175"),
        DeclareLaunchArgument("front_lidar_yaw_offset_deg", default_value="0.0"),
        DeclareLaunchArgument("front_allow_rotate_in_place", default_value="true"),
        DeclareLaunchArgument("publish_base_cloud", default_value="true"),
        DeclareLaunchArgument("nav2_cloud_topic", default_value="/cloud_registered_base"),
        DeclareLaunchArgument("base_cloud_publish_period", default_value="0.2"),
        DeclareLaunchArgument("fastlio_point_filter_num", default_value="3"),
        DeclareLaunchArgument("fastlio_max_iteration", default_value="3"),
        DeclareLaunchArgument("fastlio_filter_size_surf", default_value="0.5"),
        DeclareLaunchArgument("fastlio_filter_size_map", default_value="0.5"),
        DeclareLaunchArgument("imu_to_base_x", default_value="-0.269"),
        DeclareLaunchArgument("imu_to_base_y", default_value="0.175"),
        DeclareLaunchArgument("imu_to_base_z", default_value="-0.26"),
        DeclareLaunchArgument("imu_to_base_roll", default_value="0.0"),
        DeclareLaunchArgument("imu_to_base_pitch", default_value="0.0"),
        DeclareLaunchArgument("imu_to_base_yaw", default_value="0.0"),
        # Operation-mode FAST-LIO overrides (mapping.launch.py keeps the yaml
        # defaults). pcd_save_en MUST be false here: with interval=-1 FAST-LIO
        # accumulates every scan in RAM for a final save, which is an unbounded
        # memory leak over 24/7 navigation. cube_side_length bounds the local
        # ikd-tree map; dense_publish_en off drops the unused world cloud.
        DeclareLaunchArgument("fastlio_pcd_save_en", default_value="false"),
        DeclareLaunchArgument("fastlio_cube_side_length", default_value="100.0"),
        DeclareLaunchArgument("fastlio_dense_publish_en", default_value="false"),
        # Persist last-known pose so a watchdog/CPU-overload restart re-localizes
        # automatically instead of requiring a manual respawn at a known station.
        DeclareLaunchArgument("robot_arm_enabled", default_value="true"),
        DeclareLaunchArgument("arm_io_enabled", default_value="true"),
        DeclareLaunchArgument("equipment_tcp_enabled", default_value="true"),
        DeclareLaunchArgument("save_last_pose", default_value="true"),
        DeclareLaunchArgument("last_pose_file", default_value=last_pose_file),
        DeclareLaunchArgument("last_pose_save_period", default_value="1.0"),
        DeclareLaunchArgument("last_pose_max_age_sec", default_value="0.0"),
        DeclareLaunchArgument("localization_auto_recovery", default_value="true"),
        DeclareLaunchArgument("lost_data_recorder", default_value="true"),

        # ===== Robot Description =====
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            output="both",
            parameters=[
                robot_description,
                {"use_sim_time": False},
                {"use_tf_static": True},
                {"publish_default_positions": True},
            ]
        ),

        Node(
            package="joint_state_publisher",
            executable="joint_state_publisher",
            name="joint_state_publisher",
            output="both",
        ),

        # ===== Motor Driver =====
        # Run the underlay md nodes directly so we can gate motor commands:
        # Nav2 -> /cmd_vel -> front_obstacle_stop -> /cmd_vel_safe -> md_robot_node.
        Node(
            package="md",
            executable="md_robot_node",
            name="md_robot_node",
            output="both",
            # 모터 시리얼 노드가 죽으면(관측된 SIGSEGV/-11) 모터가 영영 정지하고
            # odom->base_link TF 가 끊겨 워치독이 스택 전체를 재시작(라이다까지
            # 다운)한다. 자동 복구시켜 크래시가 전체 정지로 번지지 않게 한다.
            respawn=True,
            respawn_delay=2.0,
            remappings=[("cmd_vel", "cmd_vel_safe")],
            parameters=[{
                "use_MDUI": 0,
                "serial_port": "ttymotor",
                "serial_baudrate": 115200,
                "wheel_radius": 0.090,
                "wheel_length": 0.464,
                "reduction": 4.33,
                "reverse_direction": 0,
                "left_wheel_scale": 1.0,
                "right_wheel_scale": 1.0,
                "maxrpm": 700,
                "enable_encoder": 1,
                "encoder_PPR": 5542,
                "slow_start": 300,
                "slow_down": 300,
            }],
        ),
        Node(
            package="md",
            executable="odom_publisher",
            name="odom_publisher",
            output="both",
            # odom 및 odom->base_link TF 발행 노드. 끊기면 워치독이 TF 지연으로
            # 전체 재시작하므로 자동 복구시킨다.
            respawn=True,
            respawn_delay=2.0,
            parameters=[{
                "wheel_radius": 0.090,
                "wheel_length": 0.464,
                "reduction": 4.33,
                "encoder_ppr": 5542,
            }],
        ),

        # ===== Livox MID-360 Driver =====
        # FAST-LIO uses the MID-360's built-in IMU (/livox/imu); there is no
        # separate IMU driver.
        Node(
            package="livox_ros_driver2",
            executable="livox_ros_driver2_node",
            name="livox_lidar_publisher",
            output="both",
            respawn=True,
            respawn_delay=3.0,
            parameters=[
                {"xfer_format": 1},
                {"multi_topic": 0},
                {"data_src": 0},
                {"publish_freq": 10.0},
                {"output_data_type": 0},
                {"frame_id": "mid360_link"},
                {"lvx_file_path": ""},
                {"user_config_path": livox_config_path},
                {"cmdline_input_bd_code": "livox0000000001"},
            ],
        ),

        # Wait for Livox IMU+cloud before LIO/reloc. Cold-boot only fails when
        # these start in parallel with the driver; a software relaunch works
        # because the sensor is already streaming.
        TimerAction(
            period=8.0,
            actions=[
        # ===== FAST-LIO2 Real-time LIO =====
        Node(
            package="fast_lio",
            executable="fastlio_mapping",
            name="fastlio_mapping",
            output="both",
            # localization_recovery 가 발산한 FAST-LIO 를 종료하면 새로 띄운다.
            # 크래시로 죽어도 같은 경로로 복구된다.
            respawn=True,
            respawn_delay=1.0,
            parameters=[
                fastlio_config,
                {
                    "use_sim_time": False,
                    "point_filter_num": int_param("fastlio_point_filter_num"),
                    "max_iteration": int_param("fastlio_max_iteration"),
                    "filter_size_surf": float_param("fastlio_filter_size_surf"),
                    "filter_size_map": float_param("fastlio_filter_size_map"),
                    # Override yaml for 24/7 operation (see DeclareLaunchArgument above).
                    "pcd_save.pcd_save_en": bool_param("fastlio_pcd_save_en"),
                    "cube_side_length": float_param("fastlio_cube_side_length"),
                    "publish.dense_publish_en": bool_param("fastlio_dense_publish_en"),
                },
            ],
        ),

        # ===== PCD NDT Relocalization (map->odom + odom->base_link) =====
        Node(
            package="hero",
            executable="pcd_relocalization_node",
            name="pcd_relocalization_node",
            output="both",
            parameters=[{
                "pcd_map_path": LaunchConfiguration("pcd_map_path"),
                "ndt_resolution": float_param("ndt_resolution"),
                "ndt_step_size": float_param("ndt_step_size"),
                "ndt_epsilon": float_param("ndt_epsilon"),
                "ndt_max_iterations": int_param("ndt_max_iterations"),
                "voxel_leaf_size": float_param("voxel_leaf_size"),
                "scan_voxel_leaf_size": float_param("scan_voxel_leaf_size"),
                "match_frequency": float_param("match_frequency"),
                "min_scan_points": int_param("min_scan_points"),
                "ndt_smoothing_alpha": float_param("ndt_smoothing_alpha"),
                "ndt_drift_alpha": float_param("ndt_drift_alpha"),
                "ndt_noise_band_m": float_param("ndt_noise_band_m"),
                "ndt_score_threshold": float_param("ndt_score_threshold"),
                "use_local_map_crop": bool_param("use_local_map_crop"),
                "local_map_radius": float_param("local_map_radius"),
                "local_map_min_points": int_param("local_map_min_points"),
                "multi_resolution_ndt": bool_param("multi_resolution_ndt"),
                "ndt_coarse_resolution_factor": float_param("ndt_coarse_resolution_factor"),
                "gicp_fallback_enabled": bool_param("gicp_fallback_enabled"),
                "matcher": LaunchConfiguration("matcher"),
                "gicp_max_iterations": int_param("gicp_max_iterations"),
                "gicp_max_correspondence_distance": float_param("gicp_max_correspondence_distance"),
                "gicp_transformation_epsilon": float_param("gicp_transformation_epsilon"),
                "gicp_euclidean_fitness_epsilon": float_param("gicp_euclidean_fitness_epsilon"),
                "gicp_score_threshold": float_param("gicp_score_threshold"),
                "max_correction_trans": float_param("max_correction_trans"),
                "max_correction_yaw_deg": float_param("max_correction_yaw_deg"),
                "correction_duration": float_param("correction_duration"),
                "tf_publish_period_ms": float_param("tf_publish_period_ms"),
                "max_imu_extrapolation_sec": float_param("max_imu_extrapolation_sec"),
                "max_cloud_odom_sync_error_sec": float_param("max_cloud_odom_sync_error_sec"),
                "map_odom_publish_period_ms": float_param("map_odom_publish_period_ms"),
                # Scan preprocessing (z/range gating to reduce dynamic/ground noise)
                "scan_range_min": float_param("scan_range_min"),
                "scan_range_max": float_param("scan_range_max"),
                "scan_z_min": float_param("scan_z_min"),
                "scan_z_max": float_param("scan_z_max"),
                "map_z_min": float_param("map_z_min"),
                "map_z_max": float_param("map_z_max"),
                # Keep in sync with lidar_sensor_f.xacro (base_link -> mid360_link).
                # These are the inverse transform (FAST-LIO body/IMU frame -> base_link).
                "imu_to_base_x": float_param("imu_to_base_x"),
                "imu_to_base_y": float_param("imu_to_base_y"),
                "imu_to_base_z": float_param("imu_to_base_z"),
                "imu_to_base_roll": float_param("imu_to_base_roll"),
                "imu_to_base_pitch": float_param("imu_to_base_pitch"),
                "imu_to_base_yaw": float_param("imu_to_base_yaw"),
                "publish_base_cloud": bool_param("publish_base_cloud"),
                "base_cloud_topic": "/cloud_registered_base",
                "base_cloud_publish_period": float_param("base_cloud_publish_period"),
                "fastlio_odom_frame": "camera_init",
                "fastlio_body_frame": "body",
                "map_frame": "map",
                "odom_frame": "odom",
                "base_frame": "base_link",
                # Auto-recovery: persist + reload last-known global pose.
                "save_last_pose": bool_param("save_last_pose"),
                "last_pose_file": LaunchConfiguration("last_pose_file"),
                "last_pose_save_period": float_param("last_pose_save_period"),
                "last_pose_max_age_sec": float_param("last_pose_max_age_sec"),
            }],
        ),

        # ===== 위치 상실 자동 복구 / 상실 순간 센서 데이터 저장 =====
        Node(
            package="hero",
            executable="localization_recovery.py",
            name="localization_recovery",
            output="both",
            respawn=True,
            respawn_delay=2.0,
            parameters=[{"enabled": bool_param("localization_auto_recovery")}],
        ),
        Node(
            package="hero",
            executable="lost_data_recorder.py",
            name="lost_data_recorder",
            output="both",
            respawn=True,
            respawn_delay=2.0,
            condition=IfCondition(LaunchConfiguration("lost_data_recorder")),
        ),

        # ===== PointCloud to LaserScan (for Nav2 costmap) =====
        Node(
            package="pointcloud_to_laserscan",
            executable="pointcloud_to_laserscan_node",
            name="pointcloud_to_laserscan_node",
            output="both",
            parameters=[pc2ls_config],
            remappings=[
                ("cloud_in", LaunchConfiguration("nav2_cloud_topic")),
                ("scan", "/scan"),
            ],
        ),
            ],
        ),

        # ===== Safety gate: stop if an obstacle is within the forward zone =====
        # Nav2 publishes /cmd_vel. This node gates it to /cmd_vel_safe.
        # The motor driver is remapped to consume /cmd_vel_safe below.
        Node(
            package="hero",
            executable="front_obstacle_stop.py",
            name="front_obstacle_stop",
            output="both",
            # The whole robot's mobility flows through this gate
            # (/cmd_vel -> /cmd_vel_safe). If it ever dies, auto-restart it so a
            # single transient exception cannot silently disable driving for the
            # rest of the session.
            respawn=True,
            respawn_delay=2.0,
            condition=IfCondition(LaunchConfiguration("front_stop_enabled")),
            parameters=[{
                "stop_distance_m": float_param("front_stop_distance"),
                "clear_distance_m": float_param("front_clear_distance"),
                "front_angle_deg": float_param("front_stop_angle_deg"),
                "min_valid_range_m": float_param("front_min_valid_range"),
                "lidar_offset_x_m": float_param("front_lidar_offset_x"),
                "lidar_offset_y_m": float_param("front_lidar_offset_y"),
                "lidar_yaw_offset_deg": float_param("front_lidar_yaw_offset_deg"),
                "allow_rotate_in_place": bool_param("front_allow_rotate_in_place"),
            }],
        ),

        # ===== Nav2 Map Server =====
        Node(
            package="nav2_map_server",
            executable="map_server",
            name="map_server",
            output="both",
            parameters=[
                nav2_param_file,
                {"yaml_filename": map_file},
                {"use_sim_time": False},
            ],
        ),

        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_localization",
            output="both",
            parameters=[
                {"use_sim_time": False},
                {"autostart": True},
                {"node_names": ["map_server"]},
            ],
        ),

        # ===== Nav2 Navigation Stack (taught-path AGV: controller only) =====
        # No bt_navigator / planner_server / behavior server / global costmap.
        # navi.py builds the taught-edge Path itself and calls FollowPath (RPP)
        # directly, which keeps the Orin Nano free of planning/BT load.
        Node(
            package="nav2_controller",
            executable="controller_server",
            name="controller_server",
            output="both",
            respawn=True,
            respawn_delay=2.0,
            parameters=[nav2_param_file, {"use_sim_time": False}],
        ),
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_navigation",
            output="both",
            parameters=[
                {"use_sim_time": False},
                {"autostart": True},
                {"node_names": ["controller_server"]},
                # navi 가 /tf 를 못 받는 controller_server 를 재시작하면
                # respawn 된 노드를 다시 configure/activate 한다.
                {"attempt_respawn_reconnection": True},
                {"bond_respawn_max_duration": 20.0},
            ],
        ),

        # ===== Robot arm hardwire I/O (Crevis GL-9089) =====
        # Channel map is this robot's robot_arm_io.yaml, not the status-lamp map.
        Node(
            package="hero",
            executable="arm_io_node.py",
            name="arm_io_node",
            output="both",
            condition=IfCondition(LaunchConfiguration("arm_io_enabled")),
        ),

        # ===== Vision hub (RealSense D435i + AprilTag, TCP 50000, headless) =====
        # AMR(vision_robot_bridge) and the FAIRINO robot (robot_main.lua) connect
        # as clients. reference_config.json is read next to the script source.
        Node(
            package="hero",
            executable="apriltag_detect_v7_amr.py",
            name="apriltag_vision_hub",
            output="both",
            # lower priority so tag detection bursts never starve the HMI / nav stack
            prefix="nice -n 10",
            additional_env={"PYTHONUNBUFFERED": "1"},
            # camera unplug / stream failure: retry instead of staying down
            respawn=True,
            respawn_delay=5.0,
            condition=IfCondition(LaunchConfiguration("robot_arm_enabled")),
        ),

        # ===== Robot arm work via vision hub (apriltag_detect_v7_amr.py, TCP 50000) =====
        # Provides trigger_robot_work for navi.py: pick*/place* work_job ->
        # DOCK_DONE_FOR_PICK/PLACE, waits PICKING_DONE/PLACE_DONE.
        Node(
            package="hero",
            executable="vision_robot_bridge.py",
            name="vision_robot_bridge",
            output="both",
            condition=IfCondition(LaunchConfiguration("robot_arm_enabled")),
        ),

        # ===== Equipment TCP link (AMR server :9000 <- equipment PC 192.168.0.20) =====
        # equipment/tx -> TCP line, TCP line -> equipment/rx. config/equipment_tcp.yaml
        Node(
            package="hero",
            executable="equipment_tcp_server.py",
            name="equipment_tcp_server",
            output="both",
            respawn=True,
            respawn_delay=5.0,
            condition=IfCondition(LaunchConfiguration("equipment_tcp_enabled")),
        ),

        # ===== Navigation Application =====
        # The HMI publishes destination *names* on /goal_node; this small node
        # looks them up in local_graph.json, interpolates the taught edges into
        # a Path and forwards it to Nav2 FollowPath.
        Node(
            package="hero",
            executable="navi.py",
            name="simple_nav2_navigation",
            output="both",
        ),
    ])

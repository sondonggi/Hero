#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2/LinearMath/Quaternion.h>

#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <pcl/io/pcd_io.h>
#include <pcl/filters/passthrough.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/registration/gicp.h>
#include <pcl/registration/ndt.h>
#include <pcl_conversions/pcl_conversions.h>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <mutex>
#include <atomic>
#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cmath>
#include <fstream>
#include <sstream>
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <future>
#include <limits>
#include <memory>
#include <string>
#include <vector>
#include <deque>

class PcdRelocalizationNode : public rclcpp::Node
{
public:
  PcdRelocalizationNode() : Node("pcd_relocalization_node")
  {
    this->declare_parameter("pcd_map_path", "");
    this->declare_parameter("ndt_resolution", 1.0);
    this->declare_parameter("ndt_step_size", 0.1);
    this->declare_parameter("ndt_epsilon", 0.01);
    this->declare_parameter("ndt_max_iterations", 30);
    this->declare_parameter("voxel_leaf_size", 0.3);
    this->declare_parameter("scan_voxel_leaf_size", 0.5);
    this->declare_parameter("match_frequency", 5.0);
    this->declare_parameter("min_scan_points", 100);
    this->declare_parameter("ndt_smoothing_alpha", 0.3);
    // Above ndt_noise_band_m the gap is real odometry drift, not match jitter:
    // apply ndt_drift_alpha so a long straight cannot outrun the correction.
    // 0 disables (always ndt_smoothing_alpha).
    this->declare_parameter("ndt_drift_alpha", 0.0);
    this->declare_parameter("ndt_noise_band_m", 0.10);
    this->declare_parameter("ndt_score_threshold", 1.0);
    this->declare_parameter("use_local_map_crop", true);
    this->declare_parameter("local_map_radius", 18.0);
    this->declare_parameter("local_map_min_points", 500);
    this->declare_parameter("local_map_refresh_distance", 3.0);
    this->declare_parameter("multi_resolution_ndt", true);
    this->declare_parameter("ndt_coarse_resolution_factor", 2.0);
    this->declare_parameter("gicp_fallback_enabled", true);
    this->declare_parameter("matcher", "ndt");  // ndt | gicp
    this->declare_parameter("gicp_max_iterations", 50);
    this->declare_parameter("gicp_max_correspondence_distance", 2.0);
    this->declare_parameter("gicp_transformation_epsilon", 1e-3);
    this->declare_parameter("gicp_euclidean_fitness_epsilon", 1e-3);
    this->declare_parameter("gicp_score_threshold", 1.0);
    this->declare_parameter("max_correction_trans", 0.05);
    this->declare_parameter("max_correction_yaw_deg", 3.0);
    this->declare_parameter("correction_duration", 0.5);
    this->declare_parameter("tf_publish_period_ms", 33.3);
    // Bridge short FAST-LIO stalls with sensor-time-based prediction. Unlike
    // wall-clock prediction, this advances only when a newer IMU sample exists.
    this->declare_parameter("max_imu_extrapolation_sec", 0.50);
    // NDT must compare a cloud with the FAST-LIO pose from the same instant.
    this->declare_parameter("max_cloud_odom_sync_error_sec", 0.10);
    // map->odom barely moves (only NDT corrections), yet every Python TF
    // listener (navi.py, HMI) deserializes it. Throttling its publish rate
    // cuts that load. 0 => publish every extrapolation tick. odom->base is
    // unaffected (still gated to the FAST-LIO stamp).
    this->declare_parameter("map_odom_publish_period_ms", 0.0);

    // Localization-lost detection. A diverged FAST-LIO (few lidar points,
    // bump) flings the pose off the map within one step; NDT then only sees
    // an empty local crop and every match is rejected, while readiness used
    // to stay READY and the robot vanished from the HMI with "no route".
    this->declare_parameter("fastlio_max_speed", 3.0);
    this->declare_parameter("fastlio_max_jump", 0.5);
    this->declare_parameter("max_consecutive_match_failures", 10);
    // After a loss, only a match this close to the current pose re-arms
    // readiness; a farther accepted match is still a pose being dragged back.
    this->declare_parameter("lost_recover_max_trans", 0.2);

    // Scan/map preprocessing (helps reject ground/roof + far noise)
    this->declare_parameter("scan_range_min", 0.0);
    this->declare_parameter("scan_range_max", 80.0);
    this->declare_parameter("scan_z_min", -2.0);
    this->declare_parameter("scan_z_max", 2.0);
    this->declare_parameter("map_z_min", -2.0);
    this->declare_parameter("map_z_max", 2.0);

    this->declare_parameter("imu_to_base_x", -0.18);
    this->declare_parameter("imu_to_base_y", 0.0);
    this->declare_parameter("imu_to_base_z", -0.26);
    this->declare_parameter("imu_to_base_roll", 0.0);
    this->declare_parameter("imu_to_base_pitch", 0.0);
    this->declare_parameter("imu_to_base_yaw", 0.0);
    this->declare_parameter("publish_base_cloud", true);
    this->declare_parameter("base_cloud_topic", "/cloud_registered_base");
    // Throttle the base-frame cloud republish (per-point transform every frame
    // is a real CPU cost on the Jetson). 0 => republish every incoming frame.
    this->declare_parameter("base_cloud_publish_period", 0.0);

    this->declare_parameter("fastlio_odom_frame", "camera_init");
    this->declare_parameter("fastlio_body_frame", "body");
    this->declare_parameter("map_frame", "map");
    this->declare_parameter("odom_frame", "odom");
    this->declare_parameter("base_frame", "base_link");

    // Persisted last-known pose: survive node/stack restarts (e.g. when the
    // Jetson is overloaded and the watchdog restarts everything) so we can
    // re-seed the global pose automatically instead of dragging the robot to a
    // known station for a manual /initialpose respawn.
    this->declare_parameter("save_last_pose", true);
    this->declare_parameter("last_pose_file", "");
    this->declare_parameter("last_pose_save_period", 1.0);
    this->declare_parameter("last_pose_save_score_max", 0.0);  // 0 => use ndt/gicp score threshold
    this->declare_parameter("last_pose_max_age_sec", 0.0);     // 0 => never expire (robot does not teleport)

    pcd_map_path_ = this->get_parameter("pcd_map_path").as_string();
    ndt_resolution_ = this->get_parameter("ndt_resolution").as_double();
    match_frequency_ = this->get_parameter("match_frequency").as_double();
    min_scan_points_ = this->get_parameter("min_scan_points").as_int();
    smoothing_alpha_ = this->get_parameter("ndt_smoothing_alpha").as_double();
    drift_alpha_ = this->get_parameter("ndt_drift_alpha").as_double();
    noise_band_m_ = this->get_parameter("ndt_noise_band_m").as_double();
    ndt_score_threshold_ = this->get_parameter("ndt_score_threshold").as_double();
    use_local_map_crop_ = this->get_parameter("use_local_map_crop").as_bool();
    local_map_radius_ = this->get_parameter("local_map_radius").as_double();
    local_map_min_points_ = this->get_parameter("local_map_min_points").as_int();
    target_refresh_distance_ = this->get_parameter("local_map_refresh_distance").as_double();
    multi_resolution_ndt_ = this->get_parameter("multi_resolution_ndt").as_bool();
    ndt_coarse_resolution_factor_ = this->get_parameter("ndt_coarse_resolution_factor").as_double();
    gicp_fallback_enabled_ = this->get_parameter("gicp_fallback_enabled").as_bool();
    matcher_ = this->get_parameter("matcher").as_string();
    gicp_score_threshold_ = this->get_parameter("gicp_score_threshold").as_double();
    max_correction_trans_ = this->get_parameter("max_correction_trans").as_double();
    max_correction_yaw_ = this->get_parameter("max_correction_yaw_deg").as_double() * M_PI / 180.0;
    correction_duration_ = this->get_parameter("correction_duration").as_double();
    tf_publish_period_sec_ = std::max(0.005, this->get_parameter("tf_publish_period_ms").as_double() / 1000.0);
    max_imu_extrapolation_sec_ =
        std::max(0.0, this->get_parameter("max_imu_extrapolation_sec").as_double());
    max_cloud_odom_sync_error_sec_ =
        std::max(0.0, this->get_parameter("max_cloud_odom_sync_error_sec").as_double());
    map_odom_publish_period_sec_ = std::max(0.0, this->get_parameter("map_odom_publish_period_ms").as_double() / 1000.0);
    fastlio_max_speed_ = this->get_parameter("fastlio_max_speed").as_double();
    fastlio_max_jump_ = this->get_parameter("fastlio_max_jump").as_double();
    max_consecutive_match_failures_ =
        std::max(1, static_cast<int>(this->get_parameter("max_consecutive_match_failures").as_int()));
    lost_recover_max_trans_ = this->get_parameter("lost_recover_max_trans").as_double();

    fastlio_odom_frame_ = this->get_parameter("fastlio_odom_frame").as_string();
    fastlio_body_frame_ = this->get_parameter("fastlio_body_frame").as_string();
    map_frame_ = this->get_parameter("map_frame").as_string();
    odom_frame_ = this->get_parameter("odom_frame").as_string();
    base_frame_ = this->get_parameter("base_frame").as_string();

    double imu_to_base_x = this->get_parameter("imu_to_base_x").as_double();
    double imu_to_base_y = this->get_parameter("imu_to_base_y").as_double();
    double imu_to_base_z = this->get_parameter("imu_to_base_z").as_double();
    double imu_to_base_roll = this->get_parameter("imu_to_base_roll").as_double();
    double imu_to_base_pitch = this->get_parameter("imu_to_base_pitch").as_double();
    double imu_to_base_yaw = this->get_parameter("imu_to_base_yaw").as_double();
    publish_base_cloud_ = this->get_parameter("publish_base_cloud").as_bool();
    base_cloud_topic_ = this->get_parameter("base_cloud_topic").as_string();
    base_cloud_publish_period_ = this->get_parameter("base_cloud_publish_period").as_double();

    T_imu_to_base_ = Eigen::Affine3d::Identity();
    Eigen::AngleAxisd roll_rotation(imu_to_base_roll, Eigen::Vector3d::UnitX());
    Eigen::AngleAxisd pitch_rotation(imu_to_base_pitch, Eigen::Vector3d::UnitY());
    Eigen::AngleAxisd yaw_rotation(imu_to_base_yaw, Eigen::Vector3d::UnitZ());
    T_imu_to_base_.linear() = (yaw_rotation * pitch_rotation * roll_rotation).toRotationMatrix();
    T_imu_to_base_.translation() = Eigen::Vector3d(imu_to_base_x, imu_to_base_y, imu_to_base_z);
    // T_imu_to_base_ is body_T_base (the base pose expressed in the body/IMU
    // frame) and is correct for the odom->base TF composition below
    // (odom_T_base = fastlio_odom_T_body * T_imu_to_base_). To re-express
    // body-frame *points* in the base frame we need the INVERSE (base_T_body);
    // applying T_imu_to_base_ directly double-applies the mounting offset and
    // shifts /cloud_registered_base by ~2x the offset (visible as scan/map
    // misalignment + costmap obstacles placed ~0.4 m off).
    T_base_from_body_ = T_imu_to_base_.inverse();

    map_to_odom_ = Eigen::Affine3d::Identity();
    target_map_to_odom_ = Eigen::Affine3d::Identity();

    save_last_pose_ = this->get_parameter("save_last_pose").as_bool();
    last_pose_file_ = this->get_parameter("last_pose_file").as_string();
    last_pose_save_period_ = this->get_parameter("last_pose_save_period").as_double();
    last_pose_save_score_max_ = this->get_parameter("last_pose_save_score_max").as_double();
    last_pose_max_age_sec_ = this->get_parameter("last_pose_max_age_sec").as_double();
    if (last_pose_save_score_max_ <= 0.0) {
      last_pose_save_score_max_ = (matcher_ == "gicp") ? gicp_score_threshold_ : ndt_score_threshold_;
    }
    if (last_pose_file_.empty()) {
      const char *home = std::getenv("HOME");
      std::string base = home ? std::string(home) : std::string("/tmp");
      last_pose_file_ = base + "/.hero/last_pose.txt";
    }
    loadLastPose();

    if (pcd_map_path_.empty()) {
      RCLCPP_WARN(this->get_logger(), "No PCD map path specified. NDT matching disabled.");
      ndt_ready_ = false;
    } else {
      loadMap();
    }

    tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(*this);
    odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("/odom", 50);
    ndt_score_pub_ = this->create_publisher<std_msgs::msg::Float32>("/ndt_match_score", 10);
    localization_ready_pub_ = this->create_publisher<std_msgs::msg::Bool>(
        "/localization_ready",
        rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local());
    setLocalizationReady(false);
    // localization_recovery.py / lost_data_recorder.py 가 구독한다.
    localization_lost_pub_ = this->create_publisher<std_msgs::msg::Bool>(
        "/localization_lost",
        rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local());
    publishLocalizationLost(false);
    good_pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "/localization/good_pose", 10);
    if (publish_base_cloud_) {
      base_cloud_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(base_cloud_topic_, 10);
    }

    // NDT must not share a thread with TF/odom publish. A single rclcpp::spin()
    // used to stall /odom for 200ms–1s during match, which Nav2 RPP sees as a
    // heading jump → fishtail. Three mutually exclusive groups + MT executor.
    tf_callback_group_ = this->create_callback_group(
        rclcpp::CallbackGroupType::MutuallyExclusive);
    match_callback_group_ = this->create_callback_group(
        rclcpp::CallbackGroupType::MutuallyExclusive);
    cloud_callback_group_ = this->create_callback_group(
        rclcpp::CallbackGroupType::MutuallyExclusive);
    spawn_callback_group_ = this->create_callback_group(
        rclcpp::CallbackGroupType::MutuallyExclusive);

    rclcpp::SubscriptionOptions tf_opt;
    tf_opt.callback_group = tf_callback_group_;
    rclcpp::SubscriptionOptions spawn_opt;
    spawn_opt.callback_group = spawn_callback_group_;
    rclcpp::SubscriptionOptions cloud_opt;
    cloud_opt.callback_group = cloud_callback_group_;

    cloud_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        "/cloud_registered_body", 10,
        std::bind(&PcdRelocalizationNode::cloudCallback, this, std::placeholders::_1),
        cloud_opt);

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
        "/Odometry", 50,
        std::bind(&PcdRelocalizationNode::odomCallback, this, std::placeholders::_1),
        tf_opt);

    initialpose_sub_ = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "/initialpose", 10,
        std::bind(&PcdRelocalizationNode::initialposeCallback, this, std::placeholders::_1),
        spawn_opt);

    imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
        "/livox/imu", 200,
        std::bind(&PcdRelocalizationNode::imuCallback, this, std::placeholders::_1),
        tf_opt);

    double period = 1.0 / match_frequency_;
    match_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(static_cast<int>(period * 1000)),
        std::bind(&PcdRelocalizationNode::matchTimerCallback, this),
        match_callback_group_);

    extrapolation_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(static_cast<int>(tf_publish_period_sec_ * 1000.0)),
        std::bind(&PcdRelocalizationNode::extrapolateAndPublish, this),
        tf_callback_group_);

    RCLCPP_INFO(this->get_logger(), "PCD Relocalization Node started.");
    RCLCPP_INFO(this->get_logger(), "  TF chain: %s -> %s -> %s",
                map_frame_.c_str(), odom_frame_.c_str(), base_frame_.c_str());
    RCLCPP_INFO(this->get_logger(), "  FAST-LIO frames: %s -> %s",
                fastlio_odom_frame_.c_str(), fastlio_body_frame_.c_str());
    RCLCPP_INFO(this->get_logger(), "  FAST-LIO2 velocity + IMU extrapolation, continuous NDT correction (%.1fs)",
                correction_duration_);
    RCLCPP_INFO(this->get_logger(), "  TF publish period: %.1f ms", tf_publish_period_sec_ * 1000.0);
    RCLCPP_INFO(this->get_logger(), "  Executor: MultiThreaded (TF / NDT / cloud / spawn groups)");
    RCLCPP_INFO(this->get_logger(), "  Matcher: %s", matcher_.c_str());
    if (publish_base_cloud_) {
      RCLCPP_INFO(this->get_logger(), "  Publishing base-frame cloud: %s", base_cloud_topic_.c_str());
    }
    RCLCPP_INFO(this->get_logger(), "  Last-pose persistence: %s (file: %s)",
                save_last_pose_ ? "ON" : "OFF", last_pose_file_.c_str());
    if (has_saved_pose_) {
      RCLCPP_INFO(this->get_logger(),
                  "  Loaded saved pose (%.2f, %.2f); will auto-seed on first odometry.",
                  saved_map_T_base_.translation().x(), saved_map_T_base_.translation().y());
    }
  }

private:
  pcl::PointCloud<pcl::PointXYZ>::Ptr filterCloudByZ(
      const pcl::PointCloud<pcl::PointXYZ>::Ptr &in, double z_min, double z_max)
  {
    pcl::PointCloud<pcl::PointXYZ>::Ptr out(new pcl::PointCloud<pcl::PointXYZ>());
    pcl::PassThrough<pcl::PointXYZ> pass;
    pass.setInputCloud(in);
    pass.setFilterFieldName("z");
    pass.setFilterLimits(z_min, z_max);
    pass.filter(*out);
    return out;
  }

  pcl::PointCloud<pcl::PointXYZ>::Ptr filterCloudByRangeXY(
      const pcl::PointCloud<pcl::PointXYZ>::Ptr &in, double r_min, double r_max)
  {
    pcl::PointCloud<pcl::PointXYZ>::Ptr out(new pcl::PointCloud<pcl::PointXYZ>());
    out->reserve(in->size());
    const double rmin2 = r_min * r_min;
    const double rmax2 = r_max * r_max;
    for (const auto &p : *in) {
      const double r2 = static_cast<double>(p.x) * p.x + static_cast<double>(p.y) * p.y;
      if (r2 >= rmin2 && r2 <= rmax2) {
        out->push_back(p);
      }
    }
    return out;
  }

  struct MatchResult
  {
    bool converged{false};
    bool accepted{false};
    std::string matcher;
    double score{0.0};
    int iterations{-1};
    Eigen::Matrix4d final_tf{Eigen::Matrix4d::Identity()};
  };

  pcl::PointCloud<pcl::PointXYZ>::Ptr cropMapAround(const Eigen::Affine3d &map_T_body)
  {
    if (!use_local_map_crop_ || local_map_radius_ <= 0.0) {
      return map_cloud_;
    }

    pcl::PointCloud<pcl::PointXYZ>::Ptr local(new pcl::PointCloud<pcl::PointXYZ>());
    local->reserve(map_cloud_->size() / 4);
    const Eigen::Vector3d center = map_T_body.translation();
    const double radius2 = local_map_radius_ * local_map_radius_;
    for (const auto &p : *map_cloud_) {
      const double dx = static_cast<double>(p.x) - center.x();
      const double dy = static_cast<double>(p.y) - center.y();
      if ((dx * dx + dy * dy) <= radius2) {
        local->push_back(p);
      }
    }

    if (static_cast<int>(local->size()) < local_map_min_points_) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                           "Local map crop too small (%zu < %d); using full map",
                           local->size(), local_map_min_points_);
      return map_cloud_;
    }
    return local;
  }

  using Ndt = pcl::NormalDistributionsTransform<pcl::PointXYZ, pcl::PointXYZ>;

  // Local map crop with its NDT voxel grids already built. Building the grids
  // (setInputTarget / setResolution) dominated match time when it was redone
  // every match, so targets are reused until the robot moves away from center.
  struct NdtTarget
  {
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud;
    std::shared_ptr<Ndt> coarse;  // null when multi-resolution is off
    std::shared_ptr<Ndt> fine;
    Eigen::Vector2d center{Eigen::Vector2d::Zero()};
    bool full_map{false};
  };

  std::shared_ptr<Ndt> makeNdt(double resolution, const pcl::PointCloud<pcl::PointXYZ>::Ptr &cloud) const
  {
    auto ndt = std::make_shared<Ndt>();
    ndt->setTransformationEpsilon(ndt_epsilon_);
    ndt->setStepSize(ndt_step_size_);
    ndt->setMaximumIterations(ndt_max_iterations_);
    ndt->setResolution(resolution);
    ndt->setInputTarget(cloud);
    return ndt;
  }

  std::shared_ptr<NdtTarget> buildNdtTarget(const Eigen::Vector3d &center)
  {
    auto target = std::make_shared<NdtTarget>();
    Eigen::Affine3d pose = Eigen::Affine3d::Identity();
    pose.translation() = center;
    target->cloud = cropMapAround(pose);
    target->full_map = (target->cloud == map_cloud_);
    target->center = center.head<2>();
    if (multi_resolution_ndt_ && ndt_coarse_resolution_factor_ > 1.01) {
      target->coarse = makeNdt(ndt_resolution_ * ndt_coarse_resolution_factor_, target->cloud);
    }
    target->fine = makeNdt(ndt_resolution_, target->cloud);
    return target;
  }

  // Returns a ready target around `center`. Rebuilds in the background once
  // the robot is refresh distance from the cached center; blocks only when no
  // usable target exists (startup, HMI spawn, or moved past the hard limit).
  std::shared_ptr<NdtTarget> acquireNdtTarget(const Eigen::Vector3d &center)
  {
    if (pending_target_.valid() &&
        pending_target_.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
      ndt_target_ = pending_target_.get();
      ++target_rebuilds_async_;
    }

    if (ndt_target_ && ndt_target_->full_map && !use_local_map_crop_) {
      return ndt_target_;
    }

    const double dist = ndt_target_ ?
        (center.head<2>() - ndt_target_->center).norm() :
        std::numeric_limits<double>::infinity();
    const double hard_limit = 0.5 * local_map_radius_;
    const double refresh = std::min(target_refresh_distance_, hard_limit);

    if (dist > hard_limit) {
      if (pending_target_.valid()) {
        pending_target_.wait();
        auto pending = pending_target_.get();
        if ((center.head<2>() - pending->center).norm() <= hard_limit) {
          ndt_target_ = pending;
          ++target_rebuilds_async_;
          return ndt_target_;
        }
      }
      ndt_target_ = buildNdtTarget(center);
      ++target_rebuilds_sync_;
    } else if (dist > refresh && !pending_target_.valid()) {
      pending_target_ = std::async(std::launch::async, [this, center]() {
        return buildNdtTarget(center);
      });
    }
    return ndt_target_;
  }

  MatchResult runNdtMatch(
      const pcl::PointCloud<pcl::PointXYZ>::Ptr &scan,
      const NdtTarget &target,
      const Eigen::Matrix4f &initial_guess)
  {
    MatchResult result;
    result.matcher = "ndt";

    // Fine-only matching cannot pull back offsets beyond ~5 cm reliably, so the
    // coarse stage runs on every match.
    std::vector<Ndt *> stages;
    if (target.coarse) stages.push_back(target.coarse.get());
    stages.push_back(target.fine.get());

    Eigen::Matrix4f guess = initial_guess;
    pcl::PointCloud<pcl::PointXYZ> aligned;
    for (Ndt *ndt : stages) {
      ndt->setInputSource(scan);
      ndt->align(aligned, guess);
      result.converged = ndt->hasConverged();
      result.score = ndt->getFitnessScore();
      result.iterations = ndt->getFinalNumIteration();
      result.final_tf = ndt->getFinalTransformation().cast<double>();
      if (!result.converged) {
        break;
      }
      guess = ndt->getFinalTransformation();
    }

    result.accepted = result.converged && result.score <= ndt_score_threshold_;
    return result;
  }

  void recordMatchTime(double seconds)
  {
    match_time_sum_ += seconds;
    match_time_max_ = std::max(match_time_max_, seconds);
    ++match_time_count_;
    const auto now = std::chrono::steady_clock::now();
    if (last_match_stats_tp_.time_since_epoch().count() == 0) {
      last_match_stats_tp_ = now;
      return;
    }
    if (now - last_match_stats_tp_ < std::chrono::seconds(30)) return;
    RCLCPP_INFO(this->get_logger(),
                "Match time (30s): avg %.0f ms, max %.0f ms, n=%d | map target rebuilds: "
                "background %d, blocking %d",
                1000.0 * match_time_sum_ / match_time_count_, 1000.0 * match_time_max_,
                match_time_count_, target_rebuilds_async_, target_rebuilds_sync_);
    match_time_sum_ = 0.0;
    match_time_max_ = 0.0;
    match_time_count_ = 0;
    target_rebuilds_async_ = 0;
    target_rebuilds_sync_ = 0;
    last_match_stats_tp_ = now;
  }

  MatchResult runGicpMatch(
      const pcl::PointCloud<pcl::PointXYZ>::Ptr &scan,
      const pcl::PointCloud<pcl::PointXYZ>::Ptr &target,
      const Eigen::Matrix4f &initial_guess)
  {
    MatchResult result;
    result.matcher = "gicp";
    pcl::PointCloud<pcl::PointXYZ> aligned;
    gicp_.setInputTarget(target);
    gicp_.setInputSource(scan);
    gicp_.align(aligned, initial_guess);
    result.converged = gicp_.hasConverged();
    result.score = gicp_.getFitnessScore();
    result.final_tf = gicp_.getFinalTransformation().cast<double>();
    result.accepted = result.converged && result.score <= gicp_score_threshold_;
    return result;
  }

  static Eigen::Affine3d poseFromOdom(const nav_msgs::msg::Odometry::SharedPtr &odom)
  {
    Eigen::Affine3d pose = Eigen::Affine3d::Identity();
    pose.translation() = Eigen::Vector3d(
        odom->pose.pose.position.x,
        odom->pose.pose.position.y,
        odom->pose.pose.position.z);
    Eigen::Quaterniond q(
        odom->pose.pose.orientation.w,
        odom->pose.pose.orientation.x,
        odom->pose.pose.orientation.y,
        odom->pose.pose.orientation.z);
    pose.linear() = q.toRotationMatrix();
    return pose;
  }

  void loadLastPose()
  {
    std::ifstream in(last_pose_file_);
    if (!in.is_open()) {
      RCLCPP_INFO(this->get_logger(), "No saved last_pose file at %s (first run?)",
                  last_pose_file_.c_str());
      return;
    }
    std::string line;
    while (std::getline(in, line)) {
      if (line.empty() || line[0] == '#') continue;
      std::istringstream iss(line);
      double x, y, z, qx, qy, qz, qw, unix_time = 0.0, score = 0.0;
      if (!(iss >> x >> y >> z >> qx >> qy >> qz >> qw)) {
        RCLCPP_WARN(this->get_logger(), "Malformed last_pose file, ignoring.");
        return;
      }
      iss >> unix_time >> score;  // optional trailing fields

      if (last_pose_max_age_sec_ > 0.0 && unix_time > 0.0) {
        double now_unix = std::chrono::duration<double>(
            std::chrono::system_clock::now().time_since_epoch()).count();
        double age = now_unix - unix_time;
        if (age > last_pose_max_age_sec_) {
          RCLCPP_WARN(this->get_logger(),
                      "Saved pose is too old (%.0fs > %.0fs); ignoring.",
                      age, last_pose_max_age_sec_);
          return;
        }
      }

      saved_map_T_base_ = Eigen::Affine3d::Identity();
      saved_map_T_base_.translation() = Eigen::Vector3d(x, y, z);
      Eigen::Quaterniond q(qw, qx, qy, qz);
      q.normalize();
      saved_map_T_base_.linear() = q.toRotationMatrix();
      has_saved_pose_ = true;
      return;
    }
  }

  void saveLastPose(const Eigen::Affine3d &map_T_base, double score)
  {
    if (!save_last_pose_) return;

    auto now = std::chrono::steady_clock::now();
    double since_last = std::chrono::duration<double>(now - last_pose_save_tp_).count();
    if (since_last < last_pose_save_period_) return;
    last_pose_save_tp_ = now;

    const Eigen::Vector3d t = map_T_base.translation();
    Eigen::Quaterniond q(map_T_base.rotation());
    q.normalize();
    double unix_time = std::chrono::duration<double>(
        std::chrono::system_clock::now().time_since_epoch()).count();

    try {
      std::filesystem::path path(last_pose_file_);
      if (path.has_parent_path()) {
        std::filesystem::create_directories(path.parent_path());
      }
      std::filesystem::path tmp = path;
      tmp += ".tmp";

      {
        std::ofstream out(tmp, std::ios::trunc);
        if (!out.is_open()) {
          RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 10000,
                               "Cannot open %s for writing last_pose", tmp.string().c_str());
          return;
        }
        out << "# hero last_pose: x y z qx qy qz qw unix_time score\n";
        out << t.x() << " " << t.y() << " " << t.z() << " "
            << q.x() << " " << q.y() << " " << q.z() << " " << q.w() << " "
            << unix_time << " " << score << "\n";
      }
      std::filesystem::rename(tmp, path);  // atomic replace
    } catch (const std::exception &e) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 10000,
                           "Failed to save last_pose: %s", e.what());
    }
  }

  // After a restart, FAST-LIO re-zeroes its odom origin at the robot's current
  // physical location. We re-anchor map->odom from the persisted global pose so
  // the very first NDT match starts from the correct place instead of the map
  // origin. Skips itself once localization is initialized (manual /initialpose
  // takes precedence because it also sets ndt_initialized_).
  void maybeSeedFromSavedPose()
  {
    if (!has_saved_pose_) return;
    {
      std::lock_guard<std::mutex> lock(ndt_mutex_);
      if (ndt_initialized_) return;
    }

    nav_msgs::msg::Odometry::SharedPtr odom;
    {
      std::lock_guard<std::mutex> lock(odom_mutex_);
      if (!has_odom_) return;
      odom = latest_odom_;
    }

    Eigen::Affine3d odom_T_base = poseFromOdom(odom) * T_imu_to_base_;
    Eigen::Affine3d new_map_to_odom = saved_map_T_base_ * odom_T_base.inverse();

    {
      std::lock_guard<std::mutex> lock(ndt_mutex_);
      if (ndt_initialized_) return;
      map_to_odom_ = new_map_to_odom;
      target_map_to_odom_ = new_map_to_odom;
      correction_remaining_ = 0.0;
      ndt_initialized_ = true;
    }

    Eigen::Quaterniond q(saved_map_T_base_.rotation());
    double yaw = std::atan2(2.0 * (q.w() * q.z() + q.x() * q.y()),
                            1.0 - 2.0 * (q.y() * q.y() + q.z() * q.z()));
    RCLCPP_INFO(this->get_logger(),
                "Auto-seeded pose from saved last_pose: (%.2f, %.2f, yaw=%.1f deg). "
                "NDT will refine from here.",
                saved_map_T_base_.translation().x(),
                saved_map_T_base_.translation().y(),
                yaw * 180.0 / M_PI);
  }

  void loadMap()
  {
    RCLCPP_INFO(this->get_logger(), "Loading PCD map: %s", pcd_map_path_.c_str());
    pcl::PointCloud<pcl::PointXYZ>::Ptr raw_map(new pcl::PointCloud<pcl::PointXYZ>());

    if (pcl::io::loadPCDFile<pcl::PointXYZ>(pcd_map_path_, *raw_map) == -1) {
      RCLCPP_ERROR(this->get_logger(), "Failed to load PCD file: %s", pcd_map_path_.c_str());
      ndt_ready_ = false;
      return;
    }
    RCLCPP_INFO(this->get_logger(), "  Raw map points: %zu", raw_map->size());

    const double map_z_min = this->get_parameter("map_z_min").as_double();
    const double map_z_max = this->get_parameter("map_z_max").as_double();
    pcl::PointCloud<pcl::PointXYZ>::Ptr map_pre = filterCloudByZ(raw_map, map_z_min, map_z_max);
    RCLCPP_INFO(this->get_logger(), "  Map z-filtered points: %zu (z=[%.2f,%.2f])",
                map_pre->size(), map_z_min, map_z_max);

    double leaf = this->get_parameter("voxel_leaf_size").as_double();
    map_cloud_.reset(new pcl::PointCloud<pcl::PointXYZ>());
    pcl::VoxelGrid<pcl::PointXYZ> voxel;
    voxel.setInputCloud(map_pre);
    voxel.setLeafSize(leaf, leaf, leaf);
    voxel.filter(*map_cloud_);
    RCLCPP_INFO(this->get_logger(), "  Downsampled map points: %zu (leaf=%.2f)",
                map_cloud_->size(), leaf);

    ndt_epsilon_ = this->get_parameter("ndt_epsilon").as_double();
    ndt_step_size_ = this->get_parameter("ndt_step_size").as_double();
    ndt_max_iterations_ = this->get_parameter("ndt_max_iterations").as_int();

    gicp_.setMaximumIterations(this->get_parameter("gicp_max_iterations").as_int());
    gicp_.setMaxCorrespondenceDistance(this->get_parameter("gicp_max_correspondence_distance").as_double());
    gicp_.setTransformationEpsilon(this->get_parameter("gicp_transformation_epsilon").as_double());
    gicp_.setEuclideanFitnessEpsilon(this->get_parameter("gicp_euclidean_fitness_epsilon").as_double());
    gicp_.setInputTarget(map_cloud_);

    ndt_ready_ = true;
    RCLCPP_INFO(this->get_logger(), "NDT initialized with resolution=%.2f", ndt_resolution_);
  }

  void cloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    {
      std::lock_guard<std::mutex> lock(cloud_mutex_);
      latest_cloud_ = msg;
    }
    warnIfCloudFrameLooksAmbiguous(msg);
    publishBaseCloud(msg);
  }

  void warnIfCloudFrameLooksAmbiguous(const sensor_msgs::msg::PointCloud2::SharedPtr &msg)
  {
    if (cloud_frame_warned_) return;
    if (msg->header.frame_id == base_frame_ || msg->header.frame_id == fastlio_body_frame_) {
      cloud_frame_warned_ = true;
      return;
    }

    RCLCPP_WARN(
        this->get_logger(),
        "Input cloud frame_id is '%s', but this node treats /cloud_registered_body coordinates as FAST-LIO body '%s'. "
        "If the frame_id names the LiDAR while the points are already in body/IMU coordinates, use the republished %s for Nav2.",
        msg->header.frame_id.c_str(), fastlio_body_frame_.c_str(), base_cloud_topic_.c_str());
    cloud_frame_warned_ = true;
  }

  void publishMatchScore(double score)
  {
    std_msgs::msg::Float32 msg;
    msg.data = static_cast<float>(score);
    ndt_score_pub_->publish(msg);
  }

  void setLocalizationReady(bool ready)
  {
    const bool previous = localization_ready_.exchange(ready);
    if (previous == ready && localization_ready_published_) return;

    std_msgs::msg::Bool msg;
    msg.data = ready;
    localization_ready_pub_->publish(msg);
    localization_ready_published_ = true;
    RCLCPP_INFO(
        this->get_logger(), "Localization readiness: %s",
        ready ? "READY" : "NOT READY");
  }

  // ERROR level also makes spdlog flush the log file and shows up in the HMI
  // alarm tab via /rosout.
  void declareLocalizationLost(const std::string &reason)
  {
    if (!localization_ready_.load() || localization_lost_.exchange(true)) return;
    setLocalizationReady(false);
    publishLocalizationLost(true);
    RCLCPP_ERROR(this->get_logger(),
                 "Localization LOST: %s. Robot held; set initial pose on HMI if it does not recover.",
                 reason.c_str());
  }

  void publishLocalizationLost(bool lost)
  {
    std_msgs::msg::Bool msg;
    msg.data = lost;
    localization_lost_pub_->publish(msg);
  }

  void publishGoodPose(const Eigen::Affine3d &map_T_base, const rclcpp::Time &stamp, double score)
  {
    geometry_msgs::msg::PoseWithCovarianceStamped msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = map_frame_;
    msg.pose.pose.position.x = map_T_base.translation().x();
    msg.pose.pose.position.y = map_T_base.translation().y();
    msg.pose.pose.position.z = map_T_base.translation().z();
    Eigen::Quaterniond q(map_T_base.rotation());
    q.normalize();
    msg.pose.pose.orientation.x = q.x();
    msg.pose.pose.orientation.y = q.y();
    msg.pose.pose.orientation.z = q.z();
    msg.pose.pose.orientation.w = q.w();
    // covariance[0] 에 매칭 점수를 실어 보낸다(복구 노드가 기록용으로 쓴다).
    msg.pose.covariance[0] = score;
    good_pose_pub_->publish(msg);
  }

  void countMatchFailure(const char *what)
  {
    const int failures = ++consecutive_match_failures_;
    if (failures >= max_consecutive_match_failures_) {
      declareLocalizationLost(
          std::to_string(failures) + " consecutive match failures (last: " + what + ")");
    }
  }

  void publishBaseCloud(const sensor_msgs::msg::PointCloud2::SharedPtr &msg)
  {
    if (!publish_base_cloud_ || !base_cloud_pub_) return;

    if (base_cloud_publish_period_ > 0.0) {
      auto now = std::chrono::steady_clock::now();
      double since_last = std::chrono::duration<double>(now - last_base_cloud_tp_).count();
      if (since_last < base_cloud_publish_period_) return;
      last_base_cloud_tp_ = now;
    }

    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_body(new pcl::PointCloud<pcl::PointXYZ>());
    pcl::fromROSMsg(*msg, *cloud_body);

    pcl::PointCloud<pcl::PointXYZ> cloud_base;
    cloud_base.reserve(cloud_body->size());
    for (const auto &p : *cloud_body) {
      Eigen::Vector3d p_base = T_base_from_body_ * Eigen::Vector3d(p.x, p.y, p.z);
      pcl::PointXYZ out;
      out.x = static_cast<float>(p_base.x());
      out.y = static_cast<float>(p_base.y());
      out.z = static_cast<float>(p_base.z());
      cloud_base.push_back(out);
    }

    sensor_msgs::msg::PointCloud2 out_msg;
    pcl::toROSMsg(cloud_base, out_msg);
    out_msg.header.stamp = msg->header.stamp;
    out_msg.header.frame_id = base_frame_;
    base_cloud_pub_->publish(out_msg);
  }

  void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(imu_mutex_);
    raw_imu_angular_vel_ = Eigen::Vector3d(
        msg->angular_velocity.x,
        msg->angular_velocity.y,
        msg->angular_velocity.z);
    latest_imu_stamp_ = rclcpp::Time(msg->header.stamp);
    if (imu_history_.empty() || latest_imu_stamp_ > imu_history_.back().stamp) {
      imu_history_.push_back({latest_imu_stamp_, raw_imu_angular_vel_});
      while (imu_history_.size() > kMaxImuHistorySize) {
        imu_history_.pop_front();
      }
    }
    has_imu_ = true;
  }

  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    auto now = this->get_clock()->now();
    std::lock_guard<std::mutex> lock(odom_mutex_);
    latest_odom_ = msg;
    last_odom_receive_time_ = now;
    has_odom_ = true;

    const rclcpp::Time msg_stamp(msg->header.stamp);
    checkFastlioJump(*msg);
    if (odom_history_.empty() ||
        msg_stamp >= rclcpp::Time(odom_history_.back()->header.stamp)) {
      odom_history_.push_back(msg);
      while (odom_history_.size() > kMaxOdomHistorySize) {
        odom_history_.pop_front();
      }
    }

    fastlio_vel_global_ = Eigen::Vector3d(
        msg->twist.twist.linear.x,
        msg->twist.twist.linear.y,
        msg->twist.twist.linear.z);

    if (std::abs(msg->twist.twist.angular.x) > 1e-9 ||
        std::abs(msg->twist.twist.angular.y) > 1e-9 ||
        std::abs(msg->twist.twist.angular.z) > 1e-9) {
      fastlio_ang_vel_ = Eigen::Vector3d(
          msg->twist.twist.angular.x,
          msg->twist.twist.angular.y,
          msg->twist.twist.angular.z);
      has_fastlio_angvel_ = true;
    }
  }

  // Called with odom_mutex_ held, before the message joins odom_history_.
  void checkFastlioJump(const nav_msgs::msg::Odometry &msg)
  {
    const Eigen::Vector2d pos(msg.pose.pose.position.x, msg.pose.pose.position.y);
    const rclcpp::Time stamp(msg.header.stamp);
    const Eigen::Vector2d vel(msg.twist.twist.linear.x, msg.twist.twist.linear.y);

    std::string reason;
    char buf[160];
    if (fastlio_max_speed_ > 0.0 && vel.norm() > fastlio_max_speed_) {
      std::snprintf(buf, sizeof(buf), "FAST-LIO velocity %.2f m/s > %.2f m/s",
                    vel.norm(), fastlio_max_speed_);
      reason = buf;
    } else if (has_prev_fastlio_pos_) {
      const double dt = (stamp - prev_fastlio_stamp_).seconds();
      const double step = (pos - prev_fastlio_pos_).norm();
      // Tiny dt makes step/dt noisy; require a real displacement as well.
      const bool too_fast = dt > 0.0 && step > 0.15 && step / dt > fastlio_max_speed_;
      if (dt > 0.0 && dt < 1.0 && (step > fastlio_max_jump_ || too_fast)) {
        std::snprintf(buf, sizeof(buf), "FAST-LIO pose jumped %.2f m in %.3f s",
                      step, dt);
        reason = buf;
      }
    }
    prev_fastlio_pos_ = pos;
    prev_fastlio_stamp_ = stamp;
    has_prev_fastlio_pos_ = true;

    if (!reason.empty()) {
      declareLocalizationLost(reason);
    }
  }

  void initialposeCallback(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
  {
    if (!has_odom_) {
      RCLCPP_WARN(this->get_logger(), "Cannot set initial pose: no odometry received yet.");
      return;
    }
    setLocalizationReady(false);
    if (localization_lost_.exchange(false)) {
      publishLocalizationLost(false);
    }
    consecutive_match_failures_.store(0);

    Eigen::Affine3d map_T_base = Eigen::Affine3d::Identity();
    map_T_base.translation() = Eigen::Vector3d(
        msg->pose.pose.position.x,
        msg->pose.pose.position.y,
        msg->pose.pose.position.z);
    Eigen::Quaterniond q_init(
        msg->pose.pose.orientation.w,
        msg->pose.pose.orientation.x,
        msg->pose.pose.orientation.y,
        msg->pose.pose.orientation.z);
    map_T_base.linear() = q_init.toRotationMatrix();

    nav_msgs::msg::Odometry::SharedPtr odom;
    {
      std::lock_guard<std::mutex> lock(odom_mutex_);
      odom = latest_odom_;
    }

    Eigen::Affine3d fastlio_pose = Eigen::Affine3d::Identity();
    fastlio_pose.translation() = Eigen::Vector3d(
        odom->pose.pose.position.x,
        odom->pose.pose.position.y,
        odom->pose.pose.position.z);
    Eigen::Quaterniond q_odom(
        odom->pose.pose.orientation.w,
        odom->pose.pose.orientation.x,
        odom->pose.pose.orientation.y,
        odom->pose.pose.orientation.z);
    fastlio_pose.linear() = q_odom.toRotationMatrix();

    Eigen::Affine3d odom_T_base = fastlio_pose * T_imu_to_base_;
    Eigen::Affine3d new_map_to_odom = map_T_base * odom_T_base.inverse();

    {
      std::lock_guard<std::mutex> lock(ndt_mutex_);
      map_to_odom_ = new_map_to_odom;
      target_map_to_odom_ = new_map_to_odom;
      correction_remaining_ = 0.0;
      ndt_initialized_ = true;
      pose_epoch_.fetch_add(1, std::memory_order_relaxed);
    }
    const auto hold_until = this->get_clock()->now() + rclcpp::Duration::from_seconds(2.0);
    ndt_hold_until_ns_.store(hold_until.nanoseconds(), std::memory_order_relaxed);

    RCLCPP_INFO(this->get_logger(),
                "Initial pose set via /initialpose: (%.2f, %.2f, yaw=%.1f deg)",
                msg->pose.pose.position.x,
                msg->pose.pose.position.y,
                std::atan2(2.0 * (q_init.w() * q_init.z() + q_init.x() * q_init.y()),
                           1.0 - 2.0 * (q_init.y() * q_init.y() + q_init.z() * q_init.z())) * 180.0 / M_PI);
  }

  void extrapolateAndPublish()
  {
    nav_msgs::msg::Odometry::SharedPtr odom;
    Eigen::Vector3d vel_global;
    Eigen::Vector3d ang_vel_body;
    bool use_fastlio_angvel = false;
    {
      std::lock_guard<std::mutex> lock(odom_mutex_);
      if (!has_odom_) return;
      odom = latest_odom_;
      vel_global = fastlio_vel_global_;
      if (has_fastlio_angvel_) {
        ang_vel_body = fastlio_ang_vel_;
        use_fastlio_angvel = true;
      }
    }

    std::deque<ImuSample> imu_samples;
    Eigen::Vector3d imu_ang_vel = Eigen::Vector3d::Zero();
    bool has_imu_sample = false;
    {
      std::lock_guard<std::mutex> lock(imu_mutex_);
      if (has_imu_) {
        imu_ang_vel = raw_imu_angular_vel_;
        imu_samples = imu_history_;
        has_imu_sample = true;
      }
    }

    Eigen::Affine3d fastlio_odom_T_body = Eigen::Affine3d::Identity();
    fastlio_odom_T_body.translation() = Eigen::Vector3d(
        odom->pose.pose.position.x,
        odom->pose.pose.position.y,
        odom->pose.pose.position.z);
    Eigen::Quaterniond q(
        odom->pose.pose.orientation.w,
        odom->pose.pose.orientation.x,
        odom->pose.pose.orientation.y,
        odom->pose.pose.orientation.z);
    fastlio_odom_T_body.linear() = q.toRotationMatrix();

    const rclcpp::Time odom_stamp(odom->header.stamp);
    rclcpp::Time stamp = odom_stamp;
    double prediction_dt = 0.0;
    Eigen::Vector3d estimated_gyro_bias = Eigen::Vector3d::Zero();

    // FAST-LIO's single-threaded scan update can pause /Odometry for
    // 200-300 ms. Continue the pose to the newest sensor timestamp so Nav2
    // never steers from a frozen heading. This deliberately uses message
    // timestamps, not callback receive time, avoiding scheduling-jitter noise.
    if (has_imu_sample && !imu_samples.empty() &&
        imu_samples.back().stamp > odom_stamp &&
        max_imu_extrapolation_sec_ > 0.0) {
      const rclcpp::Time max_prediction_stamp =
          odom_stamp +
          rclcpp::Duration::from_seconds(max_imu_extrapolation_sec_);
      stamp = (imu_samples.back().stamp < max_prediction_stamp)
          ? imu_samples.back().stamp
          : max_prediction_stamp;
      prediction_dt = (stamp - odom_stamp).seconds();
      fastlio_odom_T_body.translation() += vel_global * prediction_dt;

      // Integrate every IMU sample after the odometry timestamp. Using only
      // the newest angular velocity for the whole 200-300 ms FAST-LIO gap
      // underestimates yaw during deceleration and overestimates it during
      // acceleration, which produces a correction snap and fishtail.
      Eigen::Vector3d previous_rate = imu_samples.front().angular_velocity;
      bool have_rate_at_odom = false;
      for (const auto &sample : imu_samples) {
        if (sample.stamp <= odom_stamp) {
          previous_rate = sample.angular_velocity;
          have_rate_at_odom = true;
        } else {
          break;
        }
      }
      if (!have_rate_at_odom) {
        const auto first_newer = std::find_if(
            imu_samples.begin(), imu_samples.end(),
            [&odom_stamp](const ImuSample &sample) {
              return sample.stamp > odom_stamp;
            });
        if (first_newer != imu_samples.end()) {
          previous_rate = first_newer->angular_velocity;
        }
      }
      if (use_fastlio_angvel) {
        estimated_gyro_bias = previous_rate - ang_vel_body;
      }

      rclcpp::Time previous_stamp = odom_stamp;
      auto integrate_rate = [&fastlio_odom_T_body](
          const Eigen::Vector3d &rate, double dt) {
        const double angular_speed = rate.norm();
        if (dt > 0.0 && angular_speed > 1e-9) {
          fastlio_odom_T_body.linear() =
              fastlio_odom_T_body.linear() *
              Eigen::AngleAxisd(angular_speed * dt, rate / angular_speed)
                  .toRotationMatrix();
        }
      };

      for (const auto &sample : imu_samples) {
        if (sample.stamp <= odom_stamp) continue;
        const rclcpp::Time segment_end =
            (sample.stamp < stamp) ? sample.stamp : stamp;
        if (segment_end > previous_stamp) {
          const Eigen::Vector3d average_rate =
              0.5 * (previous_rate + sample.angular_velocity) -
              estimated_gyro_bias;
          integrate_rate(
              average_rate, (segment_end - previous_stamp).seconds());
          previous_stamp = segment_end;
          previous_rate = sample.angular_velocity;
        }
        if (sample.stamp >= stamp) break;
      }
      if (previous_stamp < stamp) {
        integrate_rate(
            previous_rate - estimated_gyro_bias,
            (stamp - previous_stamp).seconds());
      }
    }

    Eigen::Vector3d ang_vel_for_prediction =
        has_imu_sample ? (imu_ang_vel - estimated_gyro_bias) :
        (use_fastlio_angvel ? ang_vel_body : Eigen::Vector3d::Zero());

    Eigen::Affine3d odom_T_base = fastlio_odom_T_body * T_imu_to_base_;

    const bool odom_stamp_is_new = (stamp > last_published_odom_stamp_);

    Eigen::Affine3d current_map_to_odom;
    {
      std::lock_guard<std::mutex> lock(ndt_mutex_);

      if (correction_remaining_ > 0.0) {
        double step = tf_publish_period_sec_ / correction_remaining_;
        if (step > 1.0) step = 1.0;
        correction_remaining_ -= tf_publish_period_sec_;
        if (correction_remaining_ < 0.0) correction_remaining_ = 0.0;

        Eigen::Quaterniond q_cur(map_to_odom_.rotation());
        Eigen::Quaterniond q_tgt(target_map_to_odom_.rotation());

        // Spread both heading and position over correction_duration and
        // interpolate the body position in map, not the map->odom translation:
        // far from the odom origin a rotation step would otherwise swing the
        // body by |p_odom| * dyaw (the old fishtail when yaw was slerped).
        const Eigen::Vector3d p_odom = fastlio_odom_T_body.translation();
        const Eigen::Vector3d p_old = map_to_odom_ * p_odom;
        const Eigen::Vector3d p_tgt = target_map_to_odom_ * p_odom;
        const Eigen::Vector3d p_interp = p_old + step * (p_tgt - p_old);
        map_to_odom_.linear() = q_cur.slerp(step, q_tgt).normalized().toRotationMatrix();
        map_to_odom_.translation() = p_interp - map_to_odom_.linear() * p_odom;
      }

      current_map_to_odom = map_to_odom_;
    }

    Eigen::Quaterniond q_out(odom_T_base.rotation());

    // Publish only monotonically increasing sensor timestamps. This also
    // rejects a delayed FAST-LIO scan result older than an already predicted
    // transform, which tf2 otherwise treats as an out-of-order jump.
    if (odom_stamp_is_new) {
      geometry_msgs::msg::TransformStamped odom_to_base;
      odom_to_base.header.stamp = stamp;
      odom_to_base.header.frame_id = odom_frame_;
      odom_to_base.child_frame_id = base_frame_;
      odom_to_base.transform.translation.x = odom_T_base.translation().x();
      odom_to_base.transform.translation.y = odom_T_base.translation().y();
      odom_to_base.transform.translation.z = odom_T_base.translation().z();
      odom_to_base.transform.rotation.x = q_out.x();
      odom_to_base.transform.rotation.y = q_out.y();
      odom_to_base.transform.rotation.z = q_out.z();
      odom_to_base.transform.rotation.w = q_out.w();
      tf_broadcaster_->sendTransform(odom_to_base);

      Eigen::Vector3d body_vel_local = fastlio_odom_T_body.linear().transpose() * vel_global;

      nav_msgs::msg::Odometry odom_msg;
      odom_msg.header.stamp = stamp;
      odom_msg.header.frame_id = odom_frame_;
      odom_msg.child_frame_id = base_frame_;
      odom_msg.pose.pose.position.x = odom_T_base.translation().x();
      odom_msg.pose.pose.position.y = odom_T_base.translation().y();
      odom_msg.pose.pose.position.z = odom_T_base.translation().z();
      odom_msg.pose.pose.orientation.x = q_out.x();
      odom_msg.pose.pose.orientation.y = q_out.y();
      odom_msg.pose.pose.orientation.z = q_out.z();
      odom_msg.pose.pose.orientation.w = q_out.w();
      odom_msg.twist.twist.linear.x = body_vel_local.x();
      odom_msg.twist.twist.linear.y = body_vel_local.y();
      odom_msg.twist.twist.angular.z = ang_vel_for_prediction.z();
      odom_pub_->publish(odom_msg);

      last_published_odom_stamp_ = stamp;
    }

    // Publish map->odom with the SAME FAST-LIO stamp as odom->base.
    // Stamping map->odom with now() while odom->base uses LIO time makes
    // tf2 lookup(map, base) interpolate/extrapolate a lagged heading.
    // Throttling map->odom independently has the same effect.
    if (!odom_stamp_is_new) {
      return;
    }

    geometry_msgs::msg::TransformStamped map_to_odom_tf;
    map_to_odom_tf.header.stamp = stamp;
    map_to_odom_tf.header.frame_id = map_frame_;
    map_to_odom_tf.child_frame_id = odom_frame_;
    map_to_odom_tf.transform.translation.x = current_map_to_odom.translation().x();
    map_to_odom_tf.transform.translation.y = current_map_to_odom.translation().y();
    map_to_odom_tf.transform.translation.z = current_map_to_odom.translation().z();
    Eigen::Quaterniond q_map(current_map_to_odom.rotation());
    map_to_odom_tf.transform.rotation.x = q_map.x();
    map_to_odom_tf.transform.rotation.y = q_map.y();
    map_to_odom_tf.transform.rotation.z = q_map.z();
    map_to_odom_tf.transform.rotation.w = q_map.w();
    tf_broadcaster_->sendTransform(map_to_odom_tf);
  }

  void matchTimerCallback()
  {
    if (!ndt_ready_ || !has_odom_) return;

    const auto match_t0 = std::chrono::steady_clock::now();
    const std::uint64_t epoch_at_start = pose_epoch_.load(std::memory_order_relaxed);

    maybeSeedFromSavedPose();

    sensor_msgs::msg::PointCloud2::SharedPtr cloud_msg;
    nav_msgs::msg::Odometry::SharedPtr odom_msg;
    {
      std::lock_guard<std::mutex> lock(cloud_mutex_);
      cloud_msg = latest_cloud_;
    }
    {
      std::lock_guard<std::mutex> lock(odom_mutex_);
      if (cloud_msg && !odom_history_.empty()) {
        const rclcpp::Time cloud_stamp(cloud_msg->header.stamp);
        int64_t best_delta_ns = std::numeric_limits<int64_t>::max();
        for (const auto &candidate : odom_history_) {
          const int64_t delta_ns = std::llabs(
              (rclcpp::Time(candidate->header.stamp) - cloud_stamp).nanoseconds());
          if (delta_ns < best_delta_ns) {
            best_delta_ns = delta_ns;
            odom_msg = candidate;
          }
        }
        const double best_delta_sec =
            static_cast<double>(best_delta_ns) / 1.0e9;
        if (max_cloud_odom_sync_error_sec_ > 0.0 &&
            best_delta_sec > max_cloud_odom_sync_error_sec_) {
          RCLCPP_WARN_THROTTLE(
              this->get_logger(), *this->get_clock(), 3000,
              "Skipping NDT: nearest odom is %.0f ms from cloud stamp",
              best_delta_sec * 1000.0);
          odom_msg.reset();
        }
      }
    }

    if (!cloud_msg || !odom_msg) return;

    pcl::PointCloud<pcl::PointXYZ>::Ptr scan(new pcl::PointCloud<pcl::PointXYZ>());
    pcl::fromROSMsg(*cloud_msg, *scan);

    const double scan_r_min = this->get_parameter("scan_range_min").as_double();
    const double scan_r_max = this->get_parameter("scan_range_max").as_double();
    const double scan_z_min = this->get_parameter("scan_z_min").as_double();
    const double scan_z_max = this->get_parameter("scan_z_max").as_double();

    pcl::PointCloud<pcl::PointXYZ>::Ptr scan_pre = filterCloudByZ(scan, scan_z_min, scan_z_max);
    scan_pre = filterCloudByRangeXY(scan_pre, scan_r_min, scan_r_max);

    if (static_cast<int>(scan_pre->size()) < min_scan_points_) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                           "Scan too small after filter: %zu points", scan_pre->size());
      countMatchFailure("scan too small");
      return;
    }

    double scan_leaf = this->get_parameter("scan_voxel_leaf_size").as_double();
    pcl::PointCloud<pcl::PointXYZ>::Ptr scan_filtered(new pcl::PointCloud<pcl::PointXYZ>());
    pcl::VoxelGrid<pcl::PointXYZ> voxel;
    voxel.setInputCloud(scan_pre);
    voxel.setLeafSize(scan_leaf, scan_leaf, scan_leaf);
    voxel.filter(*scan_filtered);

    Eigen::Affine3d fastlio_pose = Eigen::Affine3d::Identity();
    fastlio_pose.translation() = Eigen::Vector3d(
        odom_msg->pose.pose.position.x,
        odom_msg->pose.pose.position.y,
        odom_msg->pose.pose.position.z);
    Eigen::Quaterniond q(
        odom_msg->pose.pose.orientation.w,
        odom_msg->pose.pose.orientation.x,
        odom_msg->pose.pose.orientation.y,
        odom_msg->pose.pose.orientation.z);
    fastlio_pose.linear() = q.toRotationMatrix();

    Eigen::Affine3d current_map_to_odom;
    {
      std::lock_guard<std::mutex> lock(ndt_mutex_);
      current_map_to_odom = map_to_odom_;
    }

    Eigen::Affine3d init_guess = current_map_to_odom * fastlio_pose;

    const auto ndt_t0 = std::chrono::steady_clock::now();
    const std::shared_ptr<NdtTarget> target = acquireNdtTarget(init_guess.translation());
    if (use_local_map_crop_ && target->full_map && ndt_initialized_) {
      // No map point within local_map_radius: the pose is off the map. A
      // full-map NDT from there never converges and took up to 17 s per try.
      char buf[128];
      std::snprintf(buf, sizeof(buf), "pose (%.1f, %.1f) is off the map",
                    init_guess.translation().x(), init_guess.translation().y());
      declareLocalizationLost(buf);
      countMatchFailure("off map");
      publishMatchScore(kOffMapScore);
      return;
    }
    const pcl::PointCloud<pcl::PointXYZ>::Ptr &match_map = target->cloud;
    const Eigen::Matrix4f initial_guess_f = init_guess.matrix().cast<float>();

    MatchResult match;
    if (matcher_ == "gicp") {
      match = runGicpMatch(scan_filtered, match_map, initial_guess_f);
    } else {
      match = runNdtMatch(scan_filtered, *target, initial_guess_f);
      if (!match.accepted && gicp_fallback_enabled_) {
        Eigen::Matrix4f gicp_guess = initial_guess_f;
        if (match.converged) {
          gicp_guess = match.final_tf.cast<float>();
        }
        MatchResult fallback = runGicpMatch(scan_filtered, match_map, gicp_guess);
        if (fallback.accepted) {
          RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 3000,
                               "NDT weak (conv=%d score=%.4f); accepted GICP fallback score=%.4f",
                               match.converged ? 1 : 0, match.score, fallback.score);
          match = fallback;
        }
      }
    }
    recordMatchTime(std::chrono::duration<double>(std::chrono::steady_clock::now() - ndt_t0).count());

    publishMatchScore(match.score);
    if (pose_epoch_.load(std::memory_order_relaxed) != epoch_at_start) {
      RCLCPP_INFO(this->get_logger(),
                  "Discarding %s result; pose was reset (HMI spawn) during match",
                  match.matcher.c_str());
      return;
    }
    const int64_t hold_until_ns = ndt_hold_until_ns_.load(std::memory_order_relaxed);
    if (hold_until_ns > 0 && this->get_clock()->now().nanoseconds() < hold_until_ns) {
      RCLCPP_INFO_THROTTLE(
          this->get_logger(), *this->get_clock(), 1000,
          "NDT hold after spawn; keeping HMI pose");
      return;
    }
    if (!match.accepted) {
      if (match.converged) {
        const double threshold = (match.matcher == "gicp") ? gicp_score_threshold_ : ndt_score_threshold_;
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 3000,
                             "%s score too high (%.4f > %.4f), rejecting",
                             match.matcher.c_str(), match.score, threshold);
      } else {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                             "%s did not converge", match.matcher.c_str());
      }
      countMatchFailure(match.converged ? "score too high" : "not converged");
      return;
    }

    if (match.converged) {
      double accepted_trans_diff = 0.0;
      Eigen::Affine3d map_T_body;
      map_T_body.matrix() = match.final_tf;
      Eigen::Affine3d new_map_to_odom = map_T_body * fastlio_pose.inverse();

      {
        std::lock_guard<std::mutex> lock(ndt_mutex_);
        if (!ndt_initialized_) {
          map_to_odom_ = new_map_to_odom;
          target_map_to_odom_ = new_map_to_odom;
          correction_remaining_ = 0.0;
          ndt_initialized_ = true;
          RCLCPP_INFO(this->get_logger(),
                      "First convergence (%s). Score: %.4f", match.matcher.c_str(), match.score);
        } else {
          // Gate and damp the correction of the body pose in map, not of
          // map->odom: a small yaw fix far from the odom origin moves the
          // map->odom translation by |p_odom| * dyaw and was rejected as a jump.
          const Eigen::Affine3d map_T_body_pred = map_to_odom_ * fastlio_pose;
          Eigen::Vector3d t_old = map_T_body_pred.translation();
          Eigen::Vector3d t_diff = map_T_body.translation() - t_old;

          // Correct heading only (rotation about map Z). Roll/pitch stay as
          // predicted: the robot drives on a flat floor, and NDT tilt noise
          // otherwise leaks into the 2D heading Nav2/RPP steer on.
          const Eigen::Matrix3d R_old = map_T_body_pred.rotation();
          const Eigen::Matrix3d R_delta = map_T_body.rotation() * R_old.transpose();
          const double yaw_diff = std::atan2(R_delta(1, 0), R_delta(0, 0));
          double angle_diff = std::abs(yaw_diff);

          double trans_diff = t_diff.head<2>().norm();

          const double reject_trans = std::max(1.0, max_correction_trans_ * 3.0);
          const double reject_yaw = std::max(20.0 * M_PI / 180.0, max_correction_yaw_ * 3.0);
          if (trans_diff > reject_trans || angle_diff > reject_yaw) {
            RCLCPP_WARN_THROTTLE(
                this->get_logger(), *this->get_clock(), 2000,
                "Rejecting %s outlier t=%.2fm yaw=%.1fdeg (keep spawn/seed pose)",
                match.matcher.c_str(), trans_diff, angle_diff * 180.0 / M_PI);
            countMatchFailure("outlier");
            return;
          }
          accepted_trans_diff = trans_diff;

          // Do not boost alpha on a "good" score: that used to snap yaw
          // (alpha 0.75 @ 5 Hz) and make RPP fishtail. Only damp when weak.
          // Boost only when two consecutive corrections point the same way:
          // real drift is persistent, while an ambiguous match (crowd around
          // the robot, two NDT minima) flips direction and would otherwise
          // make the pose hop ~0.1m per match.
          const Eigen::Vector2d diff_xy = t_diff.head<2>();
          double effective_alpha = smoothing_alpha_;
          if (drift_alpha_ > smoothing_alpha_ && trans_diff > noise_band_m_ &&
              prev_diff_xy_.norm() > noise_band_m_ &&
              diff_xy.dot(prev_diff_xy_) > 0.5 * trans_diff * prev_diff_xy_.norm()) {
            effective_alpha = drift_alpha_;
          }
          prev_diff_xy_ = diff_xy;
          if (match.score > 0.5) {
            effective_alpha = smoothing_alpha_ * 0.5;
          }
          if (effective_alpha > 1.0) effective_alpha = 1.0;

          if (trans_diff > max_correction_trans_) {
            t_diff = t_diff * (max_correction_trans_ / trans_diff);
          }

          double rot_alpha = effective_alpha;
          if (angle_diff > max_correction_yaw_) {
            rot_alpha = effective_alpha * (max_correction_yaw_ / angle_diff);
          }

          Eigen::Vector3d t_target = t_old + effective_alpha * t_diff;

          Eigen::Affine3d map_T_body_target = Eigen::Affine3d::Identity();
          map_T_body_target.translation() = t_target;
          map_T_body_target.linear() =
              Eigen::AngleAxisd(rot_alpha * yaw_diff, Eigen::Vector3d::UnitZ()).toRotationMatrix() * R_old;
          target_map_to_odom_ = map_T_body_target * fastlio_pose.inverse();
          correction_remaining_ = correction_duration_;

          RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 3000,
                               "%s: score=%.4f, iter=%d, alpha=%.3f, t_diff=%.3fm, yaw=%.1fdeg",
                               match.matcher.c_str(), match.score, match.iterations,
                               effective_alpha, trans_diff,
                               angle_diff * 180.0 / M_PI);
        }
      }

      consecutive_match_failures_.store(0);
      if (localization_lost_.load()) {
        if (accepted_trans_diff > lost_recover_max_trans_) {
          RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 3000,
                               "Localization still lost: match %.2fm from pose (need <= %.2fm)",
                               accepted_trans_diff, lost_recover_max_trans_);
          return;
        }
        localization_lost_.store(false);
        publishLocalizationLost(false);
        RCLCPP_WARN(this->get_logger(),
                    "Localization recovered (match %.3fm from pose, score %.4f)",
                    accepted_trans_diff, match.score);
      }

      // Persist the freshly matched global pose so a restart can auto-recover.
      if (match.score <= last_pose_save_score_max_) {
        Eigen::Affine3d map_T_base = map_T_body * T_imu_to_base_;
        saveLastPose(map_T_base, match.score);
        publishGoodPose(map_T_base, rclcpp::Time(cloud_msg->header.stamp), match.score);
      }
      setLocalizationReady(true);
    }

    const double match_dt = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - match_t0).count();
    const double period = 1.0 / std::max(0.1, match_frequency_);
    if (match_dt > period) {
      RCLCPP_WARN_THROTTLE(
          this->get_logger(), *this->get_clock(), 5000,
          "NDT match took %.0f ms (period %.0f ms); TF thread is independent",
          match_dt * 1000.0, period * 1000.0);
    }
  }

  std::string pcd_map_path_;
  double ndt_resolution_;
  double match_frequency_;
  int min_scan_points_;
  double smoothing_alpha_;
  double drift_alpha_{0.0};
  double noise_band_m_{0.10};
  Eigen::Vector2d prev_diff_xy_{Eigen::Vector2d::Zero()};
  double ndt_score_threshold_;
  bool use_local_map_crop_{true};
  double local_map_radius_{18.0};
  int local_map_min_points_{500};
  bool multi_resolution_ndt_{true};
  double ndt_coarse_resolution_factor_{2.0};
  bool gicp_fallback_enabled_{true};
  double max_correction_trans_;
  double max_correction_yaw_;
  double correction_duration_;
  double tf_publish_period_sec_;
  double max_imu_extrapolation_sec_{0.50};
  double max_cloud_odom_sync_error_sec_{0.10};
  double map_odom_publish_period_sec_{0.0};
  std::chrono::steady_clock::time_point last_map_odom_pub_tp_{};
  bool ndt_initialized_{false};

  double fastlio_max_speed_{3.0};
  double fastlio_max_jump_{0.5};
  int max_consecutive_match_failures_{10};
  double lost_recover_max_trans_{0.2};
  std::atomic<int> consecutive_match_failures_{0};
  std::atomic<bool> localization_lost_{false};
  Eigen::Vector2d prev_fastlio_pos_{Eigen::Vector2d::Zero()};
  rclcpp::Time prev_fastlio_stamp_{0, 0, RCL_ROS_TIME};
  bool has_prev_fastlio_pos_{false};

  std::string fastlio_odom_frame_;
  std::string fastlio_body_frame_;
  std::string map_frame_;
  std::string odom_frame_;
  std::string base_frame_;

  Eigen::Affine3d T_imu_to_base_;
  Eigen::Affine3d T_base_from_body_;  // = T_imu_to_base_.inverse(); for point transforms
  Eigen::Affine3d map_to_odom_;
  Eigen::Affine3d target_map_to_odom_;
  double correction_remaining_{0.0};

  // Last-pose persistence (auto-recovery across restarts)
  bool save_last_pose_{true};
  std::string last_pose_file_;
  double last_pose_save_period_{1.0};
  double last_pose_save_score_max_{1.0};
  double last_pose_max_age_sec_{0.0};
  Eigen::Affine3d saved_map_T_base_{Eigen::Affine3d::Identity()};
  bool has_saved_pose_{false};
  std::chrono::steady_clock::time_point last_pose_save_tp_{};

  pcl::PointCloud<pcl::PointXYZ>::Ptr map_cloud_;
  double ndt_epsilon_{0.01};
  double ndt_step_size_{0.1};
  int ndt_max_iterations_{30};
  double target_refresh_distance_{3.0};
  std::shared_ptr<NdtTarget> ndt_target_;
  std::future<std::shared_ptr<NdtTarget>> pending_target_;
  double match_time_sum_{0.0};
  double match_time_max_{0.0};
  int match_time_count_{0};
  int target_rebuilds_async_{0};
  int target_rebuilds_sync_{0};
  std::chrono::steady_clock::time_point last_match_stats_tp_{};
  pcl::GeneralizedIterativeClosestPoint<pcl::PointXYZ, pcl::PointXYZ> gicp_;
  std::string matcher_;
  double gicp_score_threshold_{1.0};
  bool publish_base_cloud_{true};
  std::string base_cloud_topic_;
  double base_cloud_publish_period_{0.0};
  std::chrono::steady_clock::time_point last_base_cloud_tp_{};
  bool cloud_frame_warned_{false};
  std::atomic<bool> ndt_ready_{false};
  std::atomic<bool> has_odom_{false};
  std::atomic<bool> localization_ready_{false};
  bool localization_ready_published_{false};

  sensor_msgs::msg::PointCloud2::SharedPtr latest_cloud_;
  nav_msgs::msg::Odometry::SharedPtr latest_odom_;
  static constexpr std::size_t kMaxOdomHistorySize = 300;
  std::deque<nav_msgs::msg::Odometry::SharedPtr> odom_history_;
  rclcpp::Time last_odom_receive_time_;
  rclcpp::Time last_published_odom_stamp_{0, 0, RCL_ROS_TIME};

  Eigen::Vector3d fastlio_vel_global_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d fastlio_ang_vel_{Eigen::Vector3d::Zero()};
  std::atomic<bool> has_fastlio_angvel_{false};

  Eigen::Vector3d raw_imu_angular_vel_{Eigen::Vector3d::Zero()};
  struct ImuSample
  {
    rclcpp::Time stamp;
    Eigen::Vector3d angular_velocity;
  };
  static constexpr std::size_t kMaxImuHistorySize = 600;
  // Published as the match score while off the map so the HMI score alarm
  // (and its localization hold) fires instead of showing a stale score.
  static constexpr double kOffMapScore = 9999.0;
  std::deque<ImuSample> imu_history_;
  rclcpp::Time latest_imu_stamp_{0, 0, RCL_ROS_TIME};
  std::atomic<bool> has_imu_{false};

  std::mutex cloud_mutex_;
  std::mutex odom_mutex_;
  std::mutex imu_mutex_;
  std::mutex ndt_mutex_;

  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr ndt_score_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr localization_ready_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr localization_lost_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr good_pose_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr base_cloud_pub_;

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initialpose_sub_;
  rclcpp::TimerBase::SharedPtr match_timer_;
  rclcpp::TimerBase::SharedPtr extrapolation_timer_;
  rclcpp::CallbackGroup::SharedPtr tf_callback_group_;
  rclcpp::CallbackGroup::SharedPtr match_callback_group_;
  rclcpp::CallbackGroup::SharedPtr cloud_callback_group_;
  rclcpp::CallbackGroup::SharedPtr spawn_callback_group_;
  std::atomic<std::uint64_t> pose_epoch_{0};
  std::atomic<int64_t> ndt_hold_until_ns_{0};
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<PcdRelocalizationNode>();
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}

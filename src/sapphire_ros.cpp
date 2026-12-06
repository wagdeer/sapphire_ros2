#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <exception>
#include <thread>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <memory>
#include <sapphire/common/config.hpp>
#include <sapphire/common/tum.hpp>
#include <sapphire/system/lidar_rig.hpp>
#include <sapphire_ros2/conversion.hpp>
#include <sapphire_ros2/sapphire_ros.hpp>
#include <stdexcept>
#include <string>
#include <utility>

namespace sapphire_ros2 {

SapphireRos::SapphireRos() : Node("sapphire_ros") {
  RCLCPP_INFO(this->get_logger(), "[sapphire_ros2] node starting");

  config_file_ = this->declare_parameter<std::string>("config_file", "");
  if (config_file_.empty()) {
    throw std::invalid_argument("config_file must not be empty");
  }
  world_frame_ = this->declare_parameter<std::string>("world_frame", "map");
  lidar_frame_ = this->declare_parameter<std::string>("lidar_frame", "lidar");
  imu_frame_ = this->declare_parameter<std::string>("imu_frame", "imu");
  pose_frame_ = this->declare_parameter<std::string>("pose_frame", "lidar");
  lidar_time_offset_s_ = this->declare_parameter<double>("lidar_time_offset", 0.0);
  imu_time_offset_s_ = this->declare_parameter<double>("imu_time_offset", 0.0);
  if (world_frame_.empty() || lidar_frame_.empty() || imu_frame_.empty()) {
    throw std::invalid_argument("world_frame, lidar_frame, and imu_frame must not be empty");
  }
  if (!std::isfinite(lidar_time_offset_s_) || !std::isfinite(imu_time_offset_s_)) {
    throw std::invalid_argument("sensor time offsets must be finite");
  }

  const auto sensor_file = this->declare_parameter<std::string>("sensor_file", "");
  auto rig = sapphire::loadLidarRig(config_file_, sensor_file);
  auto& config = rig.config;
  const bool multi_lidar = rig.lidars.size() > 1;
  if (multi_lidar) {
    if (pose_frame_ != "lidar" && pose_frame_ != "base") {
      throw std::invalid_argument("multi-LiDAR pose_frame must be 'base'");
    }
    pose_frame_ = "base";
    base_frame_ = this->declare_parameter<std::string>("base_frame", "base_link");
    if (base_frame_.empty()) throw std::invalid_argument("base_frame must not be empty");
  } else if (pose_frame_ != "lidar" && pose_frame_ != "imu") {
    throw std::invalid_argument("pose_frame must be either 'lidar' or 'imu'");
  }
  config.methodB.map_directory = this->declare_parameter<std::string>("map_directory", "");
  trajectory_output_path_ = sapphire::trajectoryOutputPath(config);
  const std::string trajectory_output_override = this->declare_parameter<std::string>("trajectory_output", "");
  if (!trajectory_output_override.empty()) {
    trajectory_output_path_ = trajectory_output_override;
  }
  if (pose_frame_ == "imu") {
    T_pose_lidar_ = config.extrinsics.T_imu_lidar.inverse();
  }
  RCLCPP_INFO(this->get_logger(), "[sapphire_ros2] loaded algorithm config: %s", config_file_.c_str());
  if (trajectory_output_path_.empty()) {
    RCLCPP_INFO(this->get_logger(),
                "[sapphire_ros2] TUM trajectory dump is off "
                "(output.trajectory_dir is empty)");
  } else {
    RCLCPP_INFO(this->get_logger(), "[sapphire_ros2] TUM trajectory will be saved on exit: %s", trajectory_output_path_.c_str());
  }
  pipeline_ = std::make_unique<sapphire::Pipeline>(config);
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

  lidar_cb_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  imu_cb_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

  auto deskewed_qos = rclcpp::SensorDataQoS();
  deskewed_qos.keep_last(1);
  auto reliable_qos = rclcpp::QoS(10).reliable();

  odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("sapphire/odometry", reliable_qos);
  // Method B records the trajectory and builds the global map without
  // consulting pgo.enabled. loadConfig leaves that flag false.
  auto trajectory_qos = rclcpp::QoS(1).reliable().transient_local();
  trajectory_pub_ = this->create_publisher<nav_msgs::msg::Path>("sapphire/trajectory", trajectory_qos);

  deskewed_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("sapphire/deskewed", deskewed_qos);
  auto visualization_qos = rclcpp::QoS(1).reliable().transient_local();
  pgo_map_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("sapphire/pgo/map", visualization_qos);
  pgo_graph_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("sapphire/pgo/graph", visualization_qos);
  pgo_visualization_timer_ = this->create_wall_timer(
      std::chrono::seconds(1), [this]() { pgo_visualization_callback(); }, lidar_cb_group_);

  acceleration_scale_ = rig.acceleration_scale;
  std::vector<sapphire::LidarInput::Source> sources;
  sources.reserve(rig.lidars.size());
  rclcpp::SubscriptionOptions lidar_options;
  lidar_options.callback_group = lidar_cb_group_;
  lidar_options.qos_overriding_options = rclcpp::QosOverridingOptions({rclcpp::QosPolicyKind::Reliability});
  const auto lidar_qos = rclcpp::SensorDataQoS().keep_last(32);
  for (const auto& lidar : rig.lidars) {
    sources.push_back(lidar.source);
    const auto index = lidar_streams_.size();
    auto subscription = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        lidar.topic, lidar_qos, [this, index](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) { lidar_callback(index, *msg); }, lidar_options);
    lidar_streams_.push_back({lidar.source.id, lidar.topic, sapphire::makeLidarTimeSession(lidar.decode), std::move(subscription)});
  }
  lidar_input_ = std::make_unique<sapphire::LidarInput>(*pipeline_, std::move(sources));

  rclcpp::SubscriptionOptions imu_options;
  imu_options.callback_group = imu_cb_group_;
  imu_options.qos_overriding_options = lidar_options.qos_overriding_options;
  imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
      rig.imu_topic, rclcpp::SensorDataQoS().keep_last(256), [this](sensor_msgs::msg::Imu::ConstSharedPtr msg) { imu_callback(*msg); }, imu_options);

  RCLCPP_INFO(this->get_logger(), "[sapphire_ros2] ready");
  lidar_worker_ = std::thread(&SapphireRos::run_lidar_worker, this);
}

SapphireRos::~SapphireRos() {
  try {
    (void)saveTrajectory();
  } catch (const std::exception& error) {
    RCLCPP_ERROR(this->get_logger(), "[sapphire_ros2] shutdown failed: %s", error.what());
  }
}

void SapphireRos::stopAcceptingSensorData() {
  {
    std::lock_guard work(lidar_work_mutex_);
    sensor_input_stopped_.store(true);
  }
  lidar_work_ready_.notify_one();
  lidar_worker_.join();

  // saveTrajectory() can run while the executor is still spinning. Wait for
  // callbacks that started before the stop request to queue their last points.
  {
    std::unique_lock callbacks(callback_gate_);
    lidar_streams_.clear();
    imu_sub_.reset();
  }
  pgo_visualization_timer_->cancel();
  process_lidar_batches(true);
  const auto stats = lidar_input_->stats();
  RCLCPP_INFO(this->get_logger(), "LiDAR input: packets=%zu batches=%zu joint=%zu abnormal=%zu overflow_points=%zu",
              stats.input_frames, stats.batches, stats.multi_lidar_batches, stats.abnormal.frames, stats.overflow_points);
}

bool SapphireRos::saveTrajectory() {
  if (trajectory_saved_.exchange(true)) {
    return true;
  }
  stopAcceptingSensorData();
  if (!pipeline_) {
    return true;
  }

  pipeline_->finishMapping();
  const sapphire::PoseGraphSnapshot snapshot = pipeline_->poseGraphSnapshot();
  const sapphire::PointCloudConstPtr map = pipeline_->latestPoseGraphMap();
  sapphire::MapTrajectory trajectory = pipeline_->mapTrajectory();
  publishFinalOutputs(snapshot, map, trajectory);
  if (trajectory_output_path_.empty()) {
    return true;
  }

  for (sapphire::MapTrajectorySample& sample : trajectory.samples) {
    sample.T_map_lidar = sample.T_map_lidar * T_pose_lidar_;
  }
  const sapphire::TrajectorySaveReport report = sapphire::saveMapTrajectory(trajectory_output_path_, trajectory);
  switch (report.status) {
    case sapphire::TrajectorySaveStatus::NotConfigured:
      return true;
    case sapphire::TrajectorySaveStatus::Empty:
      RCLCPP_ERROR(this->get_logger(), "[sapphire_ros2] empty TUM trajectory for %s", trajectory_output_path_.c_str());
      return false;
    case sapphire::TrajectorySaveStatus::Written:
      RCLCPP_INFO(this->get_logger(), "[sapphire_ros2] wrote %zu TUM poses to %s", report.result.written, trajectory_output_path_.c_str());
      if (report.result.skipped > 0) {
        RCLCPP_WARN(this->get_logger(),
                    "[sapphire_ros2] skipped %zu trajectory poses with "
                    "non-finite values or non-increasing timestamps",
                    report.result.skipped);
      }
      return true;
    case sapphire::TrajectorySaveStatus::IoFailure:
      RCLCPP_ERROR(this->get_logger(), "[sapphire_ros2] failed to write TUM trajectory: %s", report.error.c_str());
      return false;
  }
  return false;
}

void SapphireRos::wake_lidar_worker() {
  {
    std::lock_guard lock(lidar_work_mutex_);
    lidar_work_pending_ = true;
  }
  lidar_work_ready_.notify_one();
}

void SapphireRos::process_lidar_batches(bool flush) {
  using Result = sapphire::LidarInput::BatchResult;
  for (;;) {
    const auto result = lidar_input_->processNextBatch(flush);
    if (result == Result::empty) {
      return;
    }
    if (result == Result::corrected) {
      publish_tracked_scan();
    }
  }
}

void SapphireRos::run_lidar_worker() {
  for (;;) {
    {
      std::unique_lock lock(lidar_work_mutex_);
      lidar_work_ready_.wait(lock, [this] { return sensor_input_stopped_.load() || lidar_work_pending_; });
      if (sensor_input_stopped_.load()) {
        return;
      }
      lidar_work_pending_ = false;
    }
    try {
      process_lidar_batches(false);
    } catch (const std::exception& error) {
      RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "[sapphire_ros2] LiDAR processing failed: %s", error.what());
    }
  }
}

void SapphireRos::lidar_callback(std::size_t index, const sensor_msgs::msg::PointCloud2& msg) {
  std::shared_lock gate(callback_gate_);
  if (sensor_input_stopped_.load()) {
    return;
  }
  auto& stream = lidar_streams_[index];
  try {
    const auto raw_points = static_cast<std::size_t>(msg.width) * msg.height;
    if (lidar_input_->discardAbnormalPacket(stream.id, raw_points)) {
      return;
    }
    const auto view = make_cloud_view(msg);
    if (!std::isfinite(view.header_stamp)) {
      return;
    }
    const auto decoded = stream.time.decode(view);
    if (lidar_input_->discardAbnormalPacket(stream.id, raw_points, decoded.points.size())) {
      return;
    }

    auto time = stream.time;
    const auto classified = time.commit(decoded);
    if (!classified.accept) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "Dropping %s: %s", stream.topic.c_str(), classified.drop_reason.c_str());
      return;
    }
    if (!lidar_input_->queuePacket(stream.id, to_core_cloud(decoded, lidar_time_offset_s_), raw_points)) {
      return;
    }
    stream.time = std::move(time);
    if (classified.just_locked) {
      RCLCPP_INFO(this->get_logger(), "%s point time: field=%s unit=%s ref=%s span=%.6f s", stream.topic.c_str(),
                  decoded.time.field.c_str(), stream.time.config().time_unit.c_str(), stream.time.config().time_ref.c_str(), decoded.time.span_s);
    } else if (classified.warn_span_ratio) {
      RCLCPP_WARN(this->get_logger(), "%s scan duration changed from %.6f to %.6f s", stream.topic.c_str(), classified.locked_span_s, classified.span_s);
    }
    if (classified.warn_header_mismatch) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "%s point/header offset: %.6f s", stream.topic.c_str(),
                           classified.header_offset_s);
    }
    wake_lidar_worker();
  } catch (const std::exception& error) {
    RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "[sapphire_ros2] LiDAR input on %s failed: %s", stream.topic.c_str(), error.what());
  }
}

void SapphireRos::imu_callback(const sensor_msgs::msg::Imu& msg) {
  std::shared_lock gate(callback_gate_);
  if (sensor_input_stopped_.load()) {
    return;
  }
  try {
    auto reading = to_core_imu(msg);
    reading.stamp += imu_time_offset_s_;
    reading.accel *= acceleration_scale_;
    pipeline_->pushImu(reading);
    if (const auto propagated = pipeline_->latestPropagatedResult()) {
      publish_odometry(*propagated);
    }
    wake_lidar_worker();
  } catch (const std::exception& error) {
    RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "[sapphire_ros2] IMU input failed: %s", error.what());
  }
}

void SapphireRos::publish_tracked_scan() {
  const auto result = pipeline_->latestResult();
  if (!result.converged) return;
  const auto propagated = pipeline_->latestPropagatedResult();
  publish_odometry(propagated.value_or(result));
  publish_deskewed(result.stamp);
  publish_trajectory();
}

void SapphireRos::publish_odometry(const sapphire::OdometryResult& result) {
  const std::string& child_frame = pose_frame_ == "base" ? base_frame_ : (pose_frame_ == "imu" ? imu_frame_ : lidar_frame_);
  const auto msg = to_ros_odometry(result, world_frame_, child_frame, T_pose_lidar_);
  const int64_t stamp_ns = static_cast<int64_t>(msg.header.stamp.sec) * 1000000000LL + static_cast<int64_t>(msg.header.stamp.nanosec);

  std::lock_guard<std::mutex> lock(odometry_publish_mutex_);
  odom_pub_->publish(msg);
  if (stamp_ns <= last_tf_stamp_ns_) {
    return;
  }
  last_tf_stamp_ns_ = stamp_ns;

  geometry_msgs::msg::TransformStamped transform;
  transform.header = msg.header;
  transform.child_frame_id = msg.child_frame_id;
  transform.transform.translation.x = msg.pose.pose.position.x;
  transform.transform.translation.y = msg.pose.pose.position.y;
  transform.transform.translation.z = msg.pose.pose.position.z;
  transform.transform.rotation = msg.pose.pose.orientation;
  tf_broadcaster_->sendTransform(transform);
}

void SapphireRos::publish_trajectory() {
  if (!trajectory_pub_) {
    return;
  }

  // Lidar callbacks and the visualization timer both publish. Keep the
  // read, the freshness check, and the send under one lock so an older
  // snapshot cannot replace a path that already includes a later loop.
  std::lock_guard<std::mutex> lock(trajectory_publish_mutex_);
  const sapphire::MapTrajectory trajectory = pipeline_->mapTrajectory();
  if (trajectory.samples.empty()) {
    return;
  }
  const bool newer_revision = trajectory.revision > trajectory_revision_published_;
  const bool more_samples = trajectory.revision == trajectory_revision_published_ && trajectory.samples.size() > trajectory_samples_published_;
  const auto& last_pose = trajectory.samples.back().T_map_lidar;
  const bool corrected = trajectory.revision == trajectory_revision_published_ && trajectory.samples.size() == trajectory_samples_published_ &&
                         last_pose.matrix() != trajectory_last_pose_.matrix();
  if (trajectory_published_ && !newer_revision && !more_samples && !corrected) {
    return;
  }

  nav_msgs::msg::Path path;
  path.header.frame_id = world_frame_;
  path.header.stamp = stamp_from_seconds(trajectory.samples.back().stamp);
  path.poses.reserve(trajectory.samples.size());
  for (const sapphire::MapTrajectorySample& sample : trajectory.samples) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = world_frame_;
    pose.header.stamp = stamp_from_seconds(sample.stamp);
    pose.pose = to_ros_pose(sample.T_map_lidar * T_pose_lidar_);
    path.poses.push_back(std::move(pose));
  }
  trajectory_pub_->publish(path);
  trajectory_published_ = true;
  trajectory_last_pose_ = last_pose;
  trajectory_samples_published_ = trajectory.samples.size();
  trajectory_revision_published_ = trajectory.revision;
}

void SapphireRos::publishFinalOutputs(const sapphire::PoseGraphSnapshot& snapshot, const sapphire::PointCloudConstPtr& map,
                                        const sapphire::MapTrajectory& trajectory) {
  if (trajectory_pub_ && !trajectory.samples.empty()) {
    nav_msgs::msg::Path path;
    path.header.frame_id = world_frame_;
    path.header.stamp = stamp_from_seconds(trajectory.samples.back().stamp);
    path.poses.reserve(trajectory.samples.size());
    for (const sapphire::MapTrajectorySample& sample : trajectory.samples) {
      geometry_msgs::msg::PoseStamped pose;
      pose.header.frame_id = world_frame_;
      pose.header.stamp = stamp_from_seconds(sample.stamp);
      pose.pose = to_ros_pose(sample.T_map_lidar * T_pose_lidar_);
      path.poses.push_back(std::move(pose));
    }
    std::lock_guard<std::mutex> lock(trajectory_publish_mutex_);
    trajectory_pub_->publish(path);
    trajectory_published_ = true;
    trajectory_last_pose_ = trajectory.samples.back().T_map_lidar;
    trajectory_samples_published_ = trajectory.samples.size();
    trajectory_revision_published_ = trajectory.revision;
  }
  publishPoseGraphView(snapshot, map, static_cast<builtin_interfaces::msg::Time>(this->now()), false);
}

void SapphireRos::publishPoseGraphView(const sapphire::PoseGraphSnapshot& snapshot, const sapphire::PointCloudConstPtr& map,
                                       const builtin_interfaces::msg::Time& stamp, bool require_subscribers) {
  const bool publish_graph = pgo_graph_pub_ && (!require_subscribers || pgo_graph_pub_->get_subscription_count() > 0);
  if (publish_graph && !snapshot.optimized_poses.empty()) {
      visualization_msgs::msg::Marker odometry_edges;
      odometry_edges.header.stamp = stamp;
      odometry_edges.header.frame_id = world_frame_;
      odometry_edges.ns = "odometry_edges";
      odometry_edges.id = 0;
      odometry_edges.type = visualization_msgs::msg::Marker::LINE_LIST;
      odometry_edges.action = visualization_msgs::msg::Marker::ADD;
      odometry_edges.pose.orientation.w = 1.0;
      odometry_edges.scale.x = 0.05;
      odometry_edges.color.r = 0.1f;
      odometry_edges.color.g = 0.8f;
      odometry_edges.color.b = 0.2f;
      odometry_edges.color.a = 1.0f;
      odometry_edges.points.reserve((snapshot.optimized_poses.size() - 1) * 2);

      auto graph_point = [](const sapphire::Isometry3d& pose) {
        geometry_msgs::msg::Point point;
        point.x = pose.translation().x();
        point.y = pose.translation().y();
        point.z = pose.translation().z();
        return point;
      };
      for (size_t i = 1; i < snapshot.optimized_poses.size(); ++i) {
        odometry_edges.points.push_back(graph_point(snapshot.optimized_poses[i - 1]));
        odometry_edges.points.push_back(graph_point(snapshot.optimized_poses[i]));
      }

      visualization_msgs::msg::Marker loop_edges;
      loop_edges.header = odometry_edges.header;
      loop_edges.ns = "loop_edges";
      loop_edges.id = 0;
      loop_edges.type = visualization_msgs::msg::Marker::LINE_LIST;
      loop_edges.action = visualization_msgs::msg::Marker::ADD;
      loop_edges.pose.orientation.w = 1.0;
      loop_edges.scale.x = 0.12;
      loop_edges.color.r = 1.0f;
      loop_edges.color.g = 0.1f;
      loop_edges.color.b = 0.1f;
      loop_edges.color.a = 1.0f;
      loop_edges.points.reserve(snapshot.loop_edges.size() * 2);
      for (const sapphire::PoseGraphEdge& edge : snapshot.loop_edges) {
        if (edge.source >= snapshot.optimized_poses.size() || edge.target >= snapshot.optimized_poses.size()) {
          continue;
        }
        loop_edges.points.push_back(graph_point(snapshot.optimized_poses[edge.source]));
        loop_edges.points.push_back(graph_point(snapshot.optimized_poses[edge.target]));
      }

      visualization_msgs::msg::Marker nodes;
      nodes.header = odometry_edges.header;
      nodes.ns = "nodes";
      nodes.id = 0;
      nodes.type = visualization_msgs::msg::Marker::SPHERE_LIST;
      nodes.action = visualization_msgs::msg::Marker::ADD;
      nodes.pose.orientation.w = 1.0;
      nodes.scale.x = 0.15;
      nodes.scale.y = 0.15;
      nodes.scale.z = 0.15;
      nodes.color.r = 0.1f;
      nodes.color.g = 0.4f;
      nodes.color.b = 1.0f;
      nodes.color.a = 1.0f;
      nodes.points.reserve(snapshot.optimized_poses.size());
      for (const sapphire::Isometry3d& pose : snapshot.optimized_poses) {
        nodes.points.push_back(graph_point(pose));
      }

      visualization_msgs::msg::MarkerArray graph;
      graph.markers.push_back(std::move(odometry_edges));
      graph.markers.push_back(std::move(loop_edges));
      graph.markers.push_back(std::move(nodes));
      pgo_graph_pub_->publish(graph);
  }

  const bool publish_map = pgo_map_pub_ && (!require_subscribers || pgo_map_pub_->get_subscription_count() > 0);
  if (publish_map && map && !map->empty()) {
    pgo_map_pub_->publish(to_ros_point_cloud(*map, stamp, world_frame_));
  }
}

void SapphireRos::publish_pgo_visualization() {
  publish_trajectory();
  const auto stamp = static_cast<builtin_interfaces::msg::Time>(this->now());
  sapphire::PoseGraphSnapshot snapshot;
  sapphire::PointCloudConstPtr map;
  if (pgo_graph_pub_ && pgo_graph_pub_->get_subscription_count() > 0) {
    pipeline_->requestPoseGraphSnapshot();
    snapshot = pipeline_->poseGraphSnapshot();
  }
  if (pgo_map_pub_ && pgo_map_pub_->get_subscription_count() > 0) {
    pipeline_->requestPoseGraphMap();
    map = pipeline_->latestPoseGraphMap();
  }
  publishPoseGraphView(snapshot, map, stamp, true);
}

void SapphireRos::pgo_visualization_callback() {
  std::shared_lock gate(callback_gate_);
  if (sensor_input_stopped_.load()) {
    return;
  }
  try {
    publish_pgo_visualization();
  } catch (const std::exception& error) {
    RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "[sapphire_ros2] PGO visualization failed: %s", error.what());
  }
}

void SapphireRos::publish_deskewed(double stamp) {
  if (deskewed_pub_->get_subscription_count() == 0) return;

  auto cloud = pipeline_->latestDeskewed();
  if (!cloud || cloud->points.empty()) return;

  deskewed_pub_->publish(to_ros_point_cloud(*cloud, stamp_from_seconds(stamp), world_frame_));
}

}  // namespace sapphire_ros2

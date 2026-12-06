#include "lidar_ros.hpp"

#include <cmath>
#include <exception>
#include <sapphire/common/config.hpp>
#include <sapphire_ros2/conversion.hpp>
#include <utility>

namespace sapphire_ros2 {
namespace {

std::vector<sapphire::LidarInput::Source> sources(const sapphire::LidarRig& rig) {
  std::vector<sapphire::LidarInput::Source> result;
  result.reserve(rig.lidars.size());
  for (const auto& lidar : rig.lidars) result.push_back(lidar.source);
  return result;
}

}  // namespace

LidarRos::LidarRos(rclcpp::Node& node, sapphire::Pipeline& pipeline, const sapphire::LidarRig& rig,
                   const rclcpp::CallbackGroup::SharedPtr& lidar_group, const rclcpp::CallbackGroup::SharedPtr& imu_group, double lidar_offset_s,
                   double imu_offset_s, ImuCallback on_imu, ScanCallback on_scan)
    : node_(node),
      input_(pipeline, sources(rig)),
      lidar_offset_s_(lidar_offset_s),
      imu_offset_s_(imu_offset_s),
      acceleration_scale_(rig.acceleration_scale),
      on_imu_(std::move(on_imu)),
      on_scan_(std::move(on_scan)) {
  auto lidar_qos = rclcpp::SensorDataQoS().keep_last(32);
  auto imu_qos = rclcpp::SensorDataQoS().keep_last(256);
  rclcpp::SubscriptionOptions lidar_options;
  lidar_options.qos_overriding_options = rclcpp::QosOverridingOptions({rclcpp::QosPolicyKind::Reliability});
  lidar_options.callback_group = lidar_group;
  for (const auto& lidar : rig.lidars) {
    const auto index = streams_.size();
    streams_.push_back({lidar.source.id, lidar.topic, sapphire::makeLidarTimeSession(lidar.decode)});
    lidar_subscriptions_.push_back(node.create_subscription<sensor_msgs::msg::PointCloud2>(
        lidar.topic, lidar_qos,
        [this, index](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
          this->lidar(streams_[index], *msg);
        },
        lidar_options));
  }

  rclcpp::SubscriptionOptions imu_options;
  imu_options.qos_overriding_options = lidar_options.qos_overriding_options;
  imu_options.callback_group = imu_group;
  imu_subscription_ = node.create_subscription<sensor_msgs::msg::Imu>(
      rig.imu_topic, imu_qos,
      [this](sensor_msgs::msg::Imu::ConstSharedPtr msg) { imu(*msg); }, imu_options);
  worker_ = std::thread([this] { worker(); });
}

LidarRos::~LidarRos() {
  try {
    stop();
  } catch (const std::exception& error) {
    RCLCPP_ERROR(node_.get_logger(), "Multi-LiDAR shutdown failed: %s", error.what());
  }
}

void LidarRos::stop() {
  // A programmatic save may race an active executor. Drain its callbacks
  // before stopping the worker or flushing the last covered observation.
  {
    std::unique_lock gate(callback_gate_);
    accepting_ = false;
  }
  {
    std::lock_guard lock(mutex_);
    if (stopped_) return;
    stopped_ = true;
  }
  ready_.notify_one();
  if (worker_.joinable()) worker_.join();
  lidar_subscriptions_.clear();
  imu_subscription_.reset();
  drain(true);
  const auto stats = input_.stats();
  RCLCPP_INFO(node_.get_logger(), "LiDAR input: packets=%zu batches=%zu joint=%zu abnormal=%zu overflow_points=%zu",
              stats.input_frames, stats.batches, stats.multi_lidar_batches, stats.abnormal.frames, stats.overflow_points);
}

void LidarRos::wake() {
  {
    std::lock_guard lock(mutex_);
    work_pending_ = true;
  }
  ready_.notify_one();
}

void LidarRos::drain(bool flush) {
  using Result = sapphire::LidarInput::BatchResult;
  for (;;) {
    const auto result = input_.processNextBatch(flush);
    if (result == Result::empty) return;
    if (result == Result::corrected) on_scan_();
  }
}

void LidarRos::worker() {
  for (;;) {
    {
      std::unique_lock lock(mutex_);
      ready_.wait(lock, [this] { return stopped_ || work_pending_; });
      if (stopped_) return;
      work_pending_ = false;
    }
    try {
      drain(false);
    } catch (const std::exception& error) {
      RCLCPP_ERROR_THROTTLE(node_.get_logger(), *node_.get_clock(), 5000, "Multi-LiDAR processing failed: %s", error.what());
    }
  }
}

void LidarRos::lidar(Stream& stream, const sensor_msgs::msg::PointCloud2& msg) {
  std::shared_lock gate(callback_gate_);
  if (!accepting_) return;
  try {
    const auto raw_points = static_cast<std::size_t>(msg.width) * msg.height;
    if (input_.discardAbnormalPacket(stream.id, raw_points)) return;
    const auto view = make_cloud_view(msg);
    if (!std::isfinite(view.header_stamp)) return;
    const auto decoded = stream.time.decode(view);
    if (input_.discardAbnormalPacket(stream.id, raw_points, decoded.points.size())) return;

    auto time = stream.time;
    const auto classified = time.commit(decoded);
    if (!classified.accept) {
      RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), 5000, "Dropping %s: %s", stream.topic.c_str(), classified.drop_reason.c_str());
      return;
    }
    if (!input_.queuePacket(stream.id, to_core_cloud(decoded, lidar_offset_s_), raw_points)) return;
    stream.time = std::move(time);
    if (classified.just_locked) {
      RCLCPP_INFO(node_.get_logger(), "%s point time: field=%s unit=%s ref=%s span=%.6f s", stream.topic.c_str(),
                  decoded.time.field.c_str(), stream.time.config().time_unit.c_str(), stream.time.config().time_ref.c_str(), decoded.time.span_s);
    } else if (classified.warn_span_ratio) {
      RCLCPP_WARN(node_.get_logger(), "%s scan duration changed from %.6f to %.6f s", stream.topic.c_str(), classified.locked_span_s, classified.span_s);
    }
    if (classified.warn_header_mismatch)
      RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), 5000, "%s point/header offset: %.6f s", stream.topic.c_str(),
                           classified.header_offset_s);
    wake();
  } catch (const std::exception& error) {
    RCLCPP_ERROR_THROTTLE(node_.get_logger(), *node_.get_clock(), 5000, "Multi-LiDAR input on %s failed: %s", stream.topic.c_str(), error.what());
  }
}

void LidarRos::imu(const sensor_msgs::msg::Imu& msg) {
  std::shared_lock gate(callback_gate_);
  if (!accepting_) return;
  try {
    auto reading = to_core_imu(msg);
    reading.stamp += imu_offset_s_;
    reading.accel *= acceleration_scale_;
    on_imu_(reading);
    wake();
  } catch (const std::exception& error) {
    RCLCPP_ERROR_THROTTLE(node_.get_logger(), *node_.get_clock(), 5000, "Multi-LiDAR IMU input failed: %s", error.what());
  }
}

}  // namespace sapphire_ros2

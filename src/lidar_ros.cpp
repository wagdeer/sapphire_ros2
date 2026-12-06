#include "lidar_ros.hpp"

#include <chrono>
#include <cmath>
#include <iomanip>
#include <limits>
#include <sapphire/common/config.hpp>
#include <sapphire_ros2/conversion.hpp>
#include <stdexcept>
#include <utility>

namespace sapphire_ros2 {
namespace {

struct Arrival {
  std::int64_t monotonic = std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
  std::int64_t wall = std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::system_clock::now().time_since_epoch()).count();
};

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
      imu_offset_s_(imu_offset_s),
      acceleration_scale_(rig.acceleration_scale),
      on_imu_(std::move(on_imu)),
      on_scan_(std::move(on_scan)) {
  const auto timing_path = node.declare_parameter<std::string>("sensor_timing_csv", "");
  trace_arrivals_ = !timing_path.empty();
  if (trace_arrivals_) {
    timing_.open(timing_path);
    if (!timing_) throw std::runtime_error("cannot open sensor timing CSV");
    timing_ << std::setprecision(17) << "topic,monotonic_ns,callback_wall_ns,dds_source_ns,dds_receive_ns,header_s,first_s,last_s,points,accepted\n";
  }

  auto lidar_qos = rclcpp::SensorDataQoS().keep_last(32);
  auto imu_qos = rclcpp::SensorDataQoS().keep_last(256);
  rclcpp::SubscriptionOptions lidar_options;
  lidar_options.qos_overriding_options = rclcpp::QosOverridingOptions({rclcpp::QosPolicyKind::Reliability});
  lidar_options.callback_group = lidar_group;
  for (const auto& lidar : rig.lidars) {
    const auto prefix = "lidar_" + std::to_string(lidar.source.id);
    const double offset = lidar_offset_s + node.declare_parameter<double>(prefix + ".offset_s", 0.);
    const double drift = node.declare_parameter<double>(prefix + ".drift_ppm", 0.);
    const double epoch = node.declare_parameter<double>(prefix + ".drift_epoch_s", 0.);
    if (!std::isfinite(offset) || !std::isfinite(drift) || std::abs(drift) >= 1.e6 || !std::isfinite(epoch) || (drift != 0. && epoch == 0.)) {
      throw std::invalid_argument("invalid clock calibration for " + lidar.topic);
    }
    const auto index = streams_.size();
    streams_.push_back({lidar.source.id, lidar.topic, sapphire::makeLidarTimeSession(lidar.decode), offset, drift, epoch});
    lidar_subscriptions_.push_back(node.create_subscription<sensor_msgs::msg::PointCloud2>(
        lidar.topic, lidar_qos,
        [this, index](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg, const rclcpp::MessageInfo& info) {
          this->lidar(streams_[index], *msg, info);
        },
        lidar_options));
  }

  rclcpp::SubscriptionOptions imu_options;
  imu_options.qos_overriding_options = lidar_options.qos_overriding_options;
  imu_options.callback_group = imu_group;
  imu_subscription_ = node.create_subscription<sensor_msgs::msg::Imu>(
      rig.imu_topic, imu_qos,
      [this, topic = rig.imu_topic](sensor_msgs::msg::Imu::ConstSharedPtr msg, const rclcpp::MessageInfo& info) {
        imu(topic, *msg, info);
      }, imu_options);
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
  RCLCPP_INFO(node_.get_logger(),
              "[batch] frames=%zu windows=%zu multi=%zu points=%zu late=%zu overflow=%zu "
              "invalid=%zu no_imu=%zu filtered=%zu pending=%zu peak_pending=%zu splits=%zu tail_points=%zu abnormal_frames=%zu abnormal_points=%zu",
              stats.input_frames, stats.batches, stats.multi_lidar_batches, stats.emitted_points, stats.late_points, stats.overflow_points,
              stats.invalid_points, stats.imu_uncovered_points, stats.filtered_points, stats.pending_points, stats.peak_pending_points,
              stats.splits, stats.emitted_tail_points, stats.abnormal.frames, stats.abnormal.points);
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

void LidarRos::lidar(Stream& stream, const sensor_msgs::msg::PointCloud2& msg, const rclcpp::MessageInfo& info) {
  std::shared_lock gate(callback_gate_);
  if (!accepting_) return;
  const auto arrival = trace_arrivals_ ? std::optional<Arrival>{std::in_place} : std::nullopt;
  try {
    const auto raw_points = static_cast<std::size_t>(msg.width) * msg.height;
    if (input_.discardAbnormalPacket(stream.id, raw_points)) {
      if (arrival) {
        const double stamp = rclcpp::Time(msg.header.stamp).seconds();
        const double unknown = std::numeric_limits<double>::quiet_NaN();
        record(stream.topic, info, arrival->monotonic, arrival->wall, stamp, unknown, unknown, raw_points, false);
      }
      return;
    }
    const auto view = make_cloud_view(msg);
    const auto decoded = stream.time.decode(view);
    if (!std::isfinite(view.header_stamp)) return;
    if (input_.discardAbnormalPacket(stream.id, raw_points, decoded.points.size())) {
      if (arrival) {
        const double unknown = std::numeric_limits<double>::quiet_NaN();
        record(stream.topic, info, arrival->monotonic, arrival->wall, view.header_stamp, unknown, unknown, raw_points, false);
      }
      return;
    }
    auto time = stream.time;
    const auto classified = time.commit(decoded);
    const double first = decoded.time.ok ? decoded.time.t_min_abs : std::numeric_limits<double>::quiet_NaN();
    if (!classified.accept) {
      if (arrival) record(stream.topic, info, arrival->monotonic, arrival->wall, view.header_stamp, first, first + decoded.time.span_s,
                          raw_points, false);
      RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), 5000, "Dropping %s: %s", stream.topic.c_str(), classified.drop_reason.c_str());
      return;
    }
    const auto cloud = to_core_cloud(decoded, stream.offset_s);
    if (stream.drift_ppm != 0.) {
      for (auto& point : *cloud)
        point.timestamp += ((point.timestamp - stream.offset_s) - stream.drift_epoch_s) * (stream.drift_ppm * 1.e-6);
    }
    const bool queued = input_.queuePacket(stream.id, cloud, raw_points);
    if (arrival) record(stream.topic, info, arrival->monotonic, arrival->wall, view.header_stamp, first, first + decoded.time.span_s,
                        queued ? decoded.points.size() : raw_points, queued);
    if (!queued) return;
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

void LidarRos::imu(const std::string& topic, const sensor_msgs::msg::Imu& msg, const rclcpp::MessageInfo& info) {
  std::shared_lock gate(callback_gate_);
  if (!accepting_) return;
  const auto arrival = trace_arrivals_ ? std::optional<Arrival>{std::in_place} : std::nullopt;
  try {
    auto reading = to_core_imu(msg);
    if (arrival) record(topic, info, arrival->monotonic, arrival->wall, reading.stamp, reading.stamp, reading.stamp, 0, reading.isFinite());
    reading.stamp += imu_offset_s_;
    reading.accel *= acceleration_scale_;
    on_imu_(reading);
    wake();
  } catch (const std::exception& error) {
    RCLCPP_ERROR_THROTTLE(node_.get_logger(), *node_.get_clock(), 5000, "Multi-LiDAR IMU input failed: %s", error.what());
  }
}

void LidarRos::record(const std::string& topic, const rclcpp::MessageInfo& info, std::int64_t monotonic_ns, std::int64_t wall_ns, double header_s,
                      double first_s, double last_s, std::size_t points, bool accepted) {
  const auto& middleware = info.get_rmw_message_info();
  std::lock_guard lock(timing_mutex_);
  timing_ << topic << ',' << monotonic_ns << ',' << wall_ns << ',' << middleware.source_timestamp << ',' << middleware.received_timestamp << ','
          << header_s << ',' << first_s << ',' << last_s << ',' << points << ',' << accepted << '\n';
}

}  // namespace sapphire_ros2

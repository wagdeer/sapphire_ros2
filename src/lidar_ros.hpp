#pragma once

#include <condition_variable>
#include <fstream>
#include <functional>
#include <mutex>
#include <rclcpp/rclcpp.hpp>
#include <sapphire/common/cloud_decode.hpp>
#include <sapphire/system/lidar_rig.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <shared_mutex>
#include <thread>

namespace sapphire_ros2 {

class LidarRos {
 public:
  using ImuCallback = std::function<void(sapphire::ImuData)>;
  using ScanCallback = std::function<void()>;

  LidarRos(rclcpp::Node& node, sapphire::Pipeline& pipeline, const sapphire::LidarRig& rig, const rclcpp::CallbackGroup::SharedPtr& lidar_group,
           const rclcpp::CallbackGroup::SharedPtr& imu_group, double lidar_offset_s, double imu_offset_s, ImuCallback on_imu, ScanCallback on_scan);
  ~LidarRos();
  void stop();

 private:
  struct Stream {
    sapphire::LidarInput::Id id;
    std::string topic;
    sapphire::sensor::LidarTimeSession time;
    double offset_s;
    double drift_ppm;
    double drift_epoch_s;
  };

  void worker();
  void wake();
  void lidar(Stream& stream, const sensor_msgs::msg::PointCloud2& msg, const rclcpp::MessageInfo& info);
  void imu(const std::string& topic, const sensor_msgs::msg::Imu& msg, const rclcpp::MessageInfo& info, bool reference);
  void record(const std::string& topic, const rclcpp::MessageInfo& info, std::int64_t monotonic_ns, std::int64_t wall_ns, double header_s,
              double first_s, double last_s, std::size_t points, bool accepted);

  rclcpp::Node& node_;
  sapphire::LidarInput input_;
  double imu_offset_s_;
  double acceleration_scale_;
  ImuCallback on_imu_;
  ScanCallback on_scan_;
  std::vector<Stream> streams_;
  std::vector<rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr> lidar_subscriptions_;
  std::vector<rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr> imu_subscriptions_;
  std::shared_mutex callback_gate_;
  bool accepting_ = true;
  bool trace_arrivals_ = false;
  std::mutex timing_mutex_;
  std::ofstream timing_;
  std::mutex mutex_;
  std::condition_variable ready_;
  bool work_pending_ = false;
  bool stopped_ = false;
  std::thread worker_;
};

}  // namespace sapphire_ros2

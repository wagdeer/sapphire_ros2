#pragma once

#include <condition_variable>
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
  };

  void drain(bool flush);
  void worker();
  void wake();
  void lidar(Stream& stream, const sensor_msgs::msg::PointCloud2& msg);
  void imu(const sensor_msgs::msg::Imu& msg);

  rclcpp::Node& node_;
  sapphire::LidarInput input_;
  double lidar_offset_s_;
  double imu_offset_s_;
  double acceleration_scale_;
  ImuCallback on_imu_;
  ScanCallback on_scan_;
  std::vector<Stream> streams_;
  std::vector<rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr> lidar_subscriptions_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_subscription_;
  std::shared_mutex callback_gate_;
  bool accepting_ = true;
  std::mutex mutex_;
  std::condition_variable ready_;
  bool work_pending_ = false;
  bool stopped_ = false;
  std::thread worker_;
};

}  // namespace sapphire_ros2

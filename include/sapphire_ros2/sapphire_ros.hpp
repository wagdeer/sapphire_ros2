#pragma once

#include <tf2_ros/transform_broadcaster.h>

#include <atomic>
#include <builtin_interfaces/msg/time.hpp>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <mutex>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <sapphire/system/pipeline.hpp>
#include <sapphire/common/cloud_decode.hpp>
#include <sapphire/system/lidar_input.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <string>
#include <thread>
#include <vector>
#include <visualization_msgs/msg/marker_array.hpp>

namespace sapphire_ros2 {

/// Sapphire ROS2 wrapper — LiDAR + IMU → odometry
/// Handles ROS data I/O + message conversion. Core algorithms in sapphire::Pipeline.
class SapphireRos : public rclcpp::Node {
 public:
  SapphireRos();
  ~SapphireRos() override;

  /// Stop sensor input, finish mapping, then write the TUM trajectory.
  /// Safe to call more than once. The first call runs finishMapping() and
  /// reports the write. A repeated call returns true.
  /// Returns false when the configured trajectory is empty or the write
  /// fails. An empty output path and a missing pipeline are successful.
  /// Must not be called from a sensor callback.
  bool saveTrajectory();

 private:
  void stopAcceptingSensorData();
  // ── Callbacks ─────────────────────────────────────────────────
  void lidar_callback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg);
  void rig_callback(std::size_t index, const sensor_msgs::msg::PointCloud2& msg);
  void imu_callback(const sensor_msgs::msg::Imu::ConstSharedPtr msg);
  void pgo_visualization_callback();

  // ── Helpers ───────────────────────────────────────────────────
  void wake_lidar_worker();
  void run_lidar_worker();
  void process_lidar_batches(bool flush);
  void publish_odometry(const sapphire::OdometryResult& result, const sapphire::OdometryResult* correction = nullptr);
  void publish_odometry_locked(const sapphire::OdometryResult& result);
  void publish_deskewed(double stamp);
  void publish_pgo_visualization();
  /// Replace the whole lidar-rate path with the latest per-keyframe replay.
  void publish_trajectory();
  void publishFinalOutputs(const sapphire::PoseGraphSnapshot& snapshot, const sapphire::PointCloudConstPtr& map,
                           const sapphire::MapTrajectory& trajectory);
  void publishPoseGraphView(const sapphire::PoseGraphSnapshot& snapshot, const sapphire::PointCloudConstPtr& map,
                            const builtin_interfaces::msg::Time& stamp, bool require_subscribers);

  // ── Publishers ───────────────────────────────────────────────
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr trajectory_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr deskewed_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pgo_map_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pgo_graph_pub_;
  rclcpp::TimerBase::SharedPtr pgo_visualization_timer_;

  // ── Subscriptions ────────────────────────────────────────────
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_sub_;
  struct LidarStream {
    sapphire::LidarInput::Id id;
    std::string topic;
    sapphire::sensor::LidarTimeSession time;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription;
  };
  std::vector<LidarStream> lidar_streams_;
  bool multi_lidar_ = false;
  double multi_lidar_leaf_m_ = 0.;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::CallbackGroup::SharedPtr lidar_cb_group_;
  rclcpp::CallbackGroup::SharedPtr imu_cb_group_;

  // ── Core ─────────────────────────────────────────────────────
  sapphire::sensor::LidarTimeSession lidar_time_;
  std::string config_file_;
  std::string world_frame_ = "map";
  std::string lidar_frame_ = "lidar";
  std::string imu_frame_ = "imu";
  std::string base_frame_ = "base_link";
  std::string pose_frame_ = "lidar";
  double lidar_time_offset_s_ = 0.0;
  double imu_time_offset_s_ = 0.0;
  sapphire::Isometry3d T_pose_lidar_ = sapphire::Isometry3d::Identity();
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  std::unique_ptr<sapphire::Pipeline> pipeline_;
  std::unique_ptr<sapphire::LidarInput> lidar_input_;
  double acceleration_scale_ = 1.0;
  std::mutex lidar_work_mutex_;
  std::condition_variable lidar_work_ready_;
  bool lidar_work_pending_ = false;
  std::thread lidar_worker_;
  std::filesystem::path trajectory_output_path_;
  std::atomic<bool> trajectory_saved_{false};
  std::atomic<bool> sensor_input_stopped_{false};
  std::atomic<int> sensor_callbacks_in_flight_{0};
  std::optional<double> last_lidar_result_stamp_;
  std::mutex odometry_publish_mutex_;
  int64_t last_tf_stamp_ns_ = 0;
  std::mutex trajectory_publish_mutex_;
  bool trajectory_published_ = false;
  size_t trajectory_samples_published_ = 0;
  size_t trajectory_revision_published_ = 0;
};

}  // namespace sapphire_ros2

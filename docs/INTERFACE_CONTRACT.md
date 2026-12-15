# Interface

`sapphire_ros1` and `sapphire_ros2` take the same parameters and publish the same topics. Queue settings differ because ROS 1 has no QoS.

## Parameters

| Parameter | Default | Meaning |
|---|---|---|
| `config_file` | required | Absolute path to a TOML profile in the core `cfg/` directory |
| `world_frame` | `map` | Parent frame for poses and map-frame clouds |
| `lidar_frame` | `lidar` | LiDAR frame name |
| `imu_frame` | `imu` | IMU frame name |
| `pose_frame` | `lidar` | `lidar` or `imu`. Odometry, TF, the path, and the TUM file all use this frame |
| `lidar_time_offset` | `0.0` | Seconds added to the scan header and to every point time |
| `imu_time_offset` | `0.0` | Seconds added to every IMU stamp |
| `trajectory_output` | empty | TUM path. Empty uses `output.trajectory_dir` from the profile |
| `map_directory` | required | Fresh Method B map directory. The caller passes it. An empty path and a directory that already exists and is not empty are rejected before mapping starts |

For one LiDAR, launch arguments override the topic names. The node itself subscribes to `lidar/points` and `imu/data`, and the launch file remaps those names.

For a multi-LiDAR ROS 2 rig, pass its profile as `config_file`, or pass
`params.toml` as `config_file` and the profile as `sensor_file`. The node
uses the registered topics and publishes the base pose (`base_frame` defaults
to `base_link`). The default `pose_frame` selects `base` for a rig.
LiDAR and IMU queues keep 32 and 256 messages respectively. Each LiDAR is
sampled independently before merging. Set `multi_lidar_leaf_m` to -1 for
half the odometry voxel size, 0 for every valid return, or a positive size
in metres. Only complete, IMU-covered groups produce navigation clouds.
Their timestamp is the latest firing. Odometry and TF start at the first
correction and advance together, including during single-side outages.

## Topics

| Direction | Default name | Type |
|---|---|---|
| Input | `/front_lidar` | `sensor_msgs/PointCloud2` |
| Input | `/front_lidar/imu` | `sensor_msgs/Imu` |
| Output | `/sapphire/odometry` | `nav_msgs/Odometry` |
| Output | `/sapphire/deskewed` | `sensor_msgs/PointCloud2` |
| Output | `/sapphire/trajectory` | `nav_msgs/Path` |
| Output | `/sapphire/pgo/map` | `sensor_msgs/PointCloud2` |
| Output | `/sapphire/pgo/graph` | `visualization_msgs/MarkerArray` |

Odometry, the deskewed cloud, the trajectory, the PGO map, and the PGO graph are always advertised. An empty trajectory or an empty map is not published.

## Queues

| Stream | ROS 1 | ROS 2 |
|---|---|---|
| LiDAR | queue 1 | best effort, keep last 1 |
| IMU | queue 100 | best effort, keep last 100 |
| Odometry | queue 10 | reliable, keep last 10 |
| Deskewed cloud | queue 1 | best effort, keep last 1 |
| Trajectory | queue 1, latched | reliable, transient local, keep last 1 |
| PGO map and graph | queue 1, latched | reliable, transient local, keep last 1 |

LiDAR and IMU are processed on separate threads. A scan is dropped when IMU samples covering the end of that scan do not arrive in time.

## Trajectory file

On shutdown the node stops accepting LiDAR and IMU, calls `finishMapping()`, and waits for that call to return. It then reads the final pose-graph snapshot, global map, and trajectory, publishes those outputs, and writes the TUM file once. `trajectory_output` overrides `output.trajectory_dir`. An empty output path writes nothing and is not a failure. A configured trajectory with no poses fails shutdown. The live `/sapphire/trajectory` topic still updates during the run.

A malformed cloud or IMU message is logged and dropped. A bad `config_file` or an unknown parameter value stops the node at startup.

-- Custom Cartographer config for warehouse-robot (startover package)
-- Based on turtlebot3_lds_2d.lua but with tracking_frame fixed to imu_link
-- and tuned for the custom Gazebo bridge setup.
--
-- Key differences from the official TurtleBot3 config:
--   - tracking_frame uses "imu_link" (exists in URDF, published by robot_state_publisher)
--   - use_imu_data = false  (IMU data is bridged but not reliable enough for 2D SLAM)
--   - published_frame = "odom" (DiffDrive plugin publishes odom->base_footprint)
--   - Slightly relaxed constraint scores for warehouse-scale environments

include "map_builder.lua"
include "trajectory_builder.lua"

options = {
  map_builder = MAP_BUILDER,
  trajectory_builder = TRAJECTORY_BUILDER,
  map_frame = "map",
  tracking_frame = "imu_link",      -- Must exist in TF; published by robot_state_publisher
  published_frame = "odom",
  odom_frame = "odom",
  provide_odom_frame = false,
  publish_frame_projected_to_2d = true,
  use_odometry = true,
  use_nav_sat = false,
  use_landmarks = false,
  num_laser_scans = 1,
  num_multi_echo_laser_scans = 0,
  num_subdivisions_per_laser_scan = 1,
  num_point_clouds = 0,
  lookup_transform_timeout_sec = 0.5,   -- Increased from 0.2 to tolerate bridge latency
  submap_publish_period_sec = 0.3,
  pose_publish_period_sec = 5e-3,
  trajectory_publish_period_sec = 30e-3,
  rangefinder_sampling_ratio = 1.,
  odometry_sampling_ratio = 1.,
  fixed_frame_pose_sampling_ratio = 1.,
  imu_sampling_ratio = 1.,
  landmarks_sampling_ratio = 1.,
}

MAP_BUILDER.use_trajectory_builder_2d = true

TRAJECTORY_BUILDER_2D.min_range = 0.12
TRAJECTORY_BUILDER_2D.max_range = 12.0
TRAJECTORY_BUILDER_2D.missing_data_ray_length = 5.
TRAJECTORY_BUILDER_2D.use_imu_data = false   -- No IMU sensor data; lidar-only SLAM
TRAJECTORY_BUILDER_2D.use_online_correlative_scan_matching = true
TRAJECTORY_BUILDER_2D.motion_filter.max_angle_radians = math.rad(0.1)

POSE_GRAPH.constraint_builder.min_score = 0.65
POSE_GRAPH.constraint_builder.global_localization_min_score = 0.7

return options

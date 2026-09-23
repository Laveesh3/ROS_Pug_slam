include "map_builder.lua"
include "trajectory_builder.lua"

options = {
  map_builder = MAP_BUILDER,
  trajectory_builder = TRAJECTORY_BUILDER,
  map_frame = "map",
  tracking_frame = "imu_link",
  published_frame = "base_footprint",
  odom_frame = "odom",
  provide_odom_frame = true,
  publish_frame_projected_to_2d = true,
  use_odometry = true,
  use_nav_sat = false,
  use_landmarks = false,
  num_laser_scans = 1,
  num_multi_echo_laser_scans = 0,
  num_subdivisions_per_laser_scan = 1,
  num_point_clouds = 0,
  lookup_transform_timeout_sec = 0.2,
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

-- Tightly-Coupled IMU + LiDAR + Odometry Tuning
TRAJECTORY_BUILDER_2D.use_imu_data = true
TRAJECTORY_BUILDER_2D.min_range = 0.15
TRAJECTORY_BUILDER_2D.max_range = 10.0
TRAJECTORY_BUILDER_2D.missing_data_ray_length = 2.0 -- Keep this short to prevent erasing obstacles

TRAJECTORY_BUILDER_2D.submaps.grid_options_2d.resolution = 0.05 -- Revert to 0.05 so bouncing LiDAR hits can accumulate into solid lines

TRAJECTORY_BUILDER_2D.motion_filter.max_time_seconds = 1000.0
TRAJECTORY_BUILDER_2D.motion_filter.max_distance_meters = 0.1
TRAJECTORY_BUILDER_2D.motion_filter.max_angle_radians = math.rad(0.5)

-- Filter out laser hits on the floor caused by the robot pitching/bobbing
TRAJECTORY_BUILDER_2D.min_z = 0.05
TRAJECTORY_BUILDER_2D.max_z = 1.0
TRAJECTORY_BUILDER_2D.imu_gravity_time_constant = 1.0

-- Use correlative scan matcher to brute-force search and heal any physical foot slips or IMU drifts
TRAJECTORY_BUILDER_2D.use_online_correlative_scan_matching = true
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.linear_search_window = 0.1
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.angular_search_window = math.rad(5.)
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.translation_delta_cost_weight = 1e-1
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.rotation_delta_cost_weight = 1e-1
TRAJECTORY_BUILDER_2D.submaps.num_range_data = 45 -- Smaller submaps prevent odometry drift from blurring the inside of the submap

-- Give the laser scan enough 'muscle' (50.0) to overcome the massive odometry weights (150.0)
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.occupied_space_weight = 50.0
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.translation_weight = 150.0
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.rotation_weight = 150.0

-- Default probabilities for optimal quality (clean walls, no disappearing)
TRAJECTORY_BUILDER_2D.submaps.range_data_inserter.probability_grid_range_data_inserter.hit_probability = 0.55
TRAJECTORY_BUILDER_2D.submaps.range_data_inserter.probability_grid_range_data_inserter.miss_probability = 0.49

-- Pose Graph (Global SLAM Fusion)
POSE_GRAPH.optimize_every_n_nodes = 20
POSE_GRAPH.optimization_problem.huber_scale = 1e1

-- Tightly-couple odometry into the pose graph optimization
POSE_GRAPH.optimization_problem.odometry_translation_weight = 1e5
POSE_GRAPH.optimization_problem.odometry_rotation_weight = 1e5
POSE_GRAPH.optimization_problem.local_slam_pose_translation_weight = 1e5
POSE_GRAPH.optimization_problem.local_slam_pose_rotation_weight = 1e5

-- Lower loop closure score threshold so Cartographer can recognize previously
-- visited areas and heal map drift. 0.82 was too high and caused double walls.
POSE_GRAPH.constraint_builder.min_score                     = 0.60
POSE_GRAPH.constraint_builder.global_localization_min_score = 0.65

return options

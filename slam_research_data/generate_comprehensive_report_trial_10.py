import sys
import os
import math
import csv
import numpy as np
from scipy.spatial.transform import Rotation as R
from rosbag2_py import SequentialReader, StorageOptions, ConverterOptions
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

# Exactly 16 requested targets from the user's paper list
TARGETS = {
    'Obstacle (front)': (1.5, 0),
    'Obstacle (back)': (-1.5, 0),
    'Obstacle (right)': (0, -1.5),
    'Obstacle (left)': (0, 1.5),
    'Obstacle (front left)': (1.0, 1.0),
    'Obstacle (front right)': (1.0, -1.0),
    'Obstacle (back left)': (-1.0, 1.0),
    'Obstacle (back right)': (-1.0, -1.0),
    'Wall (front)': (2.0, 0),
    'Wall (back)': (-2.0, 0),
    'Wall (right)': (0, -2.0),
    'Wall (left)': (0, 2.0),
    'Wall (front right)': (2.0, -2.0),
    'Wall (front left)': (2.0, 2.0),
    'Wall (back right)': (-2.0, -2.0),
    'Wall (back left)': (-2.0, 2.0),
}

def euler_from_quaternion(x, y, z, w):
    r = R.from_quat([x, y, z, w])
    return r.as_euler('xyz', degrees=False)[2] # Return Yaw

def get_matrix(tx, ty, tz, qx, qy, qz, qw):
    mat = np.eye(4)
    mat[:3, :3] = R.from_quat([qx, qy, qz, qw]).as_matrix()
    mat[0, 3] = tx
    mat[1, 3] = ty
    mat[2, 3] = tz
    return mat

def get_pose_from_matrix(mat):
    tx, ty = mat[0,3], mat[1,3]
    yaw = R.from_matrix(mat[:3, :3]).as_euler('xyz')[2]
    return tx, ty, yaw

def main():
    bag_path = '/home/laveesh/pug2_ws/slam_research_data/trial_10'
    csv_path = '/home/laveesh/pug2_ws/slam_research_data/comprehensive_report_trial_10.csv'
    
    if not os.path.exists(bag_path):
        print(f"Error: Could not find the recorded data at {bag_path}")
        return
        
    print(f"Opening bag file: {bag_path}")
    storage_options = StorageOptions(uri=bag_path, storage_id='mcap')
    converter_options = ConverterOptions(
        input_serialization_format='cdr',
        output_serialization_format='cdr')
        
    reader = SequentialReader()
    reader.open(storage_options, converter_options)
    
    topic_types = reader.get_all_topics_and_types()
    type_map = {topic.name: topic.type for topic in topic_types}
    
    latest_imu = {'acc_x': 0.0, 'acc_y': 0.0, 'rot_z': 0.0}
    latest_vel = {'linear': 0.0, 'angular': 0.0}
    
    T_map_odom = np.eye(4)
    T_odom_base = np.eye(4)
    
    prev_gt_x, prev_gt_y = None, None
    prev_gt_yaw = None
    last_written_gt_x, last_written_gt_y = None, None
    prev_slam_x, prev_slam_y = None, None
    prev_slam_yaw = None
    prev_time = None
    prev_slam_v_local_x = None
    prev_slam_v_local_y = None
    slam_vel_linear = 0.0
    slam_vel_angular = 0.0
    slam_accel_x = 0.0
    slam_accel_y = 0.0
    cumulative_gt_dist = 0.0
    cumulative_slam_dist = 0.0
    
    first_timestamp = None
    last_csv_time = -1.0
    all_csv_rows = []
    history_poses = []
    
    print("Processing sensors and calculating true distances to 16 hardcoded targets...")
    
    while reader.has_next():
        (topic, data, t) = reader.read_next()
        msg_type = get_message(type_map[topic])
        msg = deserialize_message(data, msg_type)
        
        if first_timestamp is None:
            first_timestamp = t
        time_sec = (t - first_timestamp) / 1e9
        
        if topic == '/imu':
            latest_imu['acc_x'] = msg.linear_acceleration.x
            latest_imu['acc_y'] = msg.linear_acceleration.y
            latest_imu['rot_z'] = msg.angular_velocity.z
            
        elif topic == '/odom':
            tx = msg.pose.pose.position.x
            ty = msg.pose.pose.position.y
            qx = msg.pose.pose.orientation.x
            qy = msg.pose.pose.orientation.y
            qz = msg.pose.pose.orientation.z
            qw = msg.pose.pose.orientation.w
            
            latest_vel['linear'] = msg.twist.twist.linear.x
            latest_vel['angular'] = msg.twist.twist.angular.z
            
            if prev_gt_x is not None:
                cumulative_gt_dist += math.sqrt((tx - prev_gt_x)**2 + (ty - prev_gt_y)**2)
            prev_gt_x, prev_gt_y = tx, ty
            prev_gt_yaw = euler_from_quaternion(qx, qy, qz, qw)
            
            T_odom_base = get_matrix(tx, ty, msg.pose.pose.position.z, qx, qy, qz, qw)
            
        elif topic == '/tf':
            for transform in msg.transforms:
                if transform.header.frame_id == 'map' and transform.child_frame_id == 'odom':
                    trans = transform.transform.translation
                    rot = transform.transform.rotation
                    T_map_odom = get_matrix(trans.x, trans.y, trans.z, rot.x, rot.y, rot.z, rot.w)
                    
                    T_map_base = np.dot(T_map_odom, T_odom_base)
                    slam_x, slam_y, slam_yaw = get_pose_from_matrix(T_map_base)
                    
                    if prev_slam_x is not None and prev_time is not None and time_sec > prev_time:
                        dt = time_sec - prev_time
                        dx = slam_x - prev_slam_x
                        dy = slam_y - prev_slam_y
                        v_x_global = dx / dt
                        v_y_global = dy / dt
                        v_local_x = v_x_global * math.cos(slam_yaw) + v_y_global * math.sin(slam_yaw)
                        v_local_y = -v_x_global * math.sin(slam_yaw) + v_y_global * math.cos(slam_yaw)
                        slam_vel_linear = math.sqrt(v_local_x**2 + v_local_y**2)
                        
                        if prev_slam_v_local_x is not None:
                            slam_accel_x = (v_local_x - prev_slam_v_local_x) / dt
                            slam_accel_y = (v_local_y - prev_slam_v_local_y) / dt
                            
                        prev_slam_v_local_x = v_local_x
                        prev_slam_v_local_y = v_local_y
                        
                        dyaw = slam_yaw - prev_slam_yaw
                        dyaw = (dyaw + math.pi) % (2 * math.pi) - math.pi
                        slam_vel_angular = dyaw / dt
                        
                    prev_time = time_sec
                    prev_slam_yaw = slam_yaw
                    
                    if prev_slam_x is not None:
                        cumulative_slam_dist += math.sqrt((slam_x - prev_slam_x)**2 + (slam_y - prev_slam_y)**2)
                    prev_slam_x, prev_slam_y = slam_x, slam_y
                    
                    if prev_gt_x is not None and prev_gt_yaw is not None:
                        # ---------------------------------------------------------------------------------
                        # METRIC: Absolute Position Error (APE)
                        # Formula: sqrt((X_true - X_est)^2 + (Y_true - Y_est)^2)
                        # Explanation: Calculates the exact physical distance between the Gazebo ground 
                        # truth and the SLAM estimate at this exact millisecond.
                        # 
                        # Note on RPE (Relative Pose Error): RPE is calculated later in the graphing 
                        # scripts by looking at the difference between consecutive steps (dx/dy).
                        # ---------------------------------------------------------------------------------
                        pos_error = math.sqrt((prev_gt_x - slam_x)**2 + (prev_gt_y - slam_y)**2)
                        dist_error = abs(cumulative_gt_dist - cumulative_slam_dist)
                        
                        if prev_slam_x is not None and last_written_gt_x is not None:
                            dx_s_step = slam_x - prev_slam_x
                            dy_s_step = slam_y - prev_slam_y
                            dx_g_step = prev_gt_x - last_written_gt_x
                            dy_g_step = prev_gt_y - last_written_gt_y
                        else:
                            dx_s_step, dy_s_step, dx_g_step, dy_g_step = 0.0, 0.0, 0.0, 0.0
                            
                        last_written_gt_x = prev_gt_x
                        last_written_gt_y = prev_gt_y
                        # Store history for rolling 1-meter RPE
                        history_poses.append({
                            'time': time_sec,
                            'dist': cumulative_gt_dist,
                            'slam_x': slam_x, 'slam_y': slam_y,
                            'gt_x': prev_gt_x, 'gt_y': prev_gt_y
                        })
                        
                        # Find the pose from exactly ~1 second ago
                        past_pose = None
                        for p in reversed(history_poses):
                            if time_sec - p['time'] >= 1.0:
                                past_pose = p
                                break
                                
                        if past_pose is not None:
                            dx_s_1m = slam_x - past_pose['slam_x']
                            dy_s_1m = slam_y - past_pose['slam_y']
                            dx_g_1m = prev_gt_x - past_pose['gt_x']
                            dy_g_1m = prev_gt_y - past_pose['gt_y']
                            rpe = math.sqrt((dx_s_1m - dx_g_1m)**2 + (dy_s_1m - dy_g_1m)**2)
                        else:
                            rpe = 0.0

                        target_distances = []
                        for name, (tx, ty) in TARGETS.items():
                            d_g = math.hypot(prev_gt_x - tx, prev_gt_y - ty)
                            d_s = math.hypot(slam_x - tx, slam_y - ty)
                            target_distances.extend([f"{d_g:.4f}", f"{d_s:.4f}"])

                        if time_sec - last_csv_time >= 1.0:
                            t_int = int(round(time_sec))
                            rpe_interval_str = f"{max(0, t_int-1)}-{t_int}s"
                            
                            all_csv_rows.append([
                                f"{t_int}",
                                f"{prev_gt_x:.4f}", f"{prev_gt_y:.4f}", f"{cumulative_gt_dist:.4f}",
                                f"{slam_x:.4f}", f"{slam_y:.4f}", f"{cumulative_slam_dist:.4f}",
                                f"{pos_error:.4f}", rpe_interval_str, f"{rpe:.4f}", f"{dist_error:.4f}",
                                f"{dx_g_step:.5f}", f"{dy_g_step:.5f}",
                                f"{dx_s_step:.5f}", f"{dy_s_step:.5f}",
                                f"{latest_vel['linear']:.4f}", f"{latest_vel['angular']:.4f}",
                                f"{slam_vel_linear:.4f}", f"{slam_vel_angular:.4f}",
                                f"{latest_imu['acc_x']:.4f}", f"{latest_imu['acc_y']:.4f}", f"{latest_imu['rot_z']:.4f}",
                                f"{slam_accel_x:.4f}", f"{slam_accel_y:.4f}",
                                "16" # Num targets hardcoded
                            ] + target_distances)
                            last_csv_time = time_sec
                            
    with open(csv_path, mode='w', newline='') as file:
        writer = csv.writer(file)
        
        target_headers = []
        for name in TARGETS.keys():
            target_headers.append(f'Gazebo_{name}_Dist (m)')
            target_headers.append(f'SLAM_{name}_Dist (m)')

        writer.writerow([
            'Time (sec)',
            'Gazebo_Actual_X (m)', 'Gazebo_Actual_Y (m)', 'Gazebo_Total_Distance_Traveled (m)',
            'SLAM_Estimated_X (m)', 'SLAM_Estimated_Y (m)', 'SLAM_Total_Distance_Traveled (m)',
            'APE (m)', 'RPE_Interval', 'RPE_1s (m)', 'Distance_Estimation_Error (m)',
            'Gazebo_Delta_X_step (m)', 'Gazebo_Delta_Y_step (m)',
            'SLAM_Delta_X_step (m)', 'SLAM_Delta_Y_step (m)',
            'Gazebo_Odom_Forward_Velocity (m/s)', 'Gazebo_Odom_Angular_Velocity (rad/s)',
            'SLAM_Estimated_Forward_Velocity (m/s)', 'SLAM_Estimated_Angular_Velocity (rad/s)',
            'Gazebo_IMU_Accel_X (m/s^2)', 'Gazebo_IMU_Accel_Y (m/s^2)', 'Gazebo_IMU_Rot_Z (rad/s)',
            'SLAM_Estimated_Accel_X (m/s^2)', 'SLAM_Estimated_Accel_Y (m/s^2)',
            'Num_Targets',
        ] + target_headers)
        
        for row in all_csv_rows:
            writer.writerow(row)

    print(f"✅ Success! Generated comprehensive data report: {csv_path}")

if __name__ == '__main__':
    main()

import sys
import os
import math
import csv
import numpy as np
from scipy.spatial.transform import Rotation as R
from rosbag2_py import SequentialReader, StorageOptions, ConverterOptions
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

# ── Configuration ────────────────────────────────────────────────────────────
DATA_DIR = '/home/laveesh/pug2_ws/slam_research_data'
SUMMARY_CSV = os.path.join(DATA_DIR, 'trials_summary.csv')
# ─────────────────────────────────────────────────────────────────────────────

def euler_from_quaternion(x, y, z, w):
    r = R.from_quat([x, y, z, w])
    return r.as_euler('xyz', degrees=False)[2]

def get_matrix(tx, ty, tz, qx, qy, qz, qw):
    mat = np.eye(4)
    mat[:3, :3] = R.from_quat([qx, qy, qz, qw]).as_matrix()
    mat[0, 3] = tx
    mat[1, 3] = ty
    mat[2, 3] = tz
    return mat

def get_pose_from_matrix(mat):
    tx, ty = mat[0, 3], mat[1, 3]
    yaw = R.from_matrix(mat[:3, :3]).as_euler('xyz')[2]
    return tx, ty, yaw

def process_trial(trial_num):
    bag_path = os.path.join(DATA_DIR, f'trial_{trial_num}')
    
    if not os.path.exists(bag_path):
        print(f"❌ Bag not found: {bag_path}")
        return None

    print(f"\n🔄 Processing Trial {trial_num}: {bag_path}")

    storage_options = StorageOptions(uri=bag_path, storage_id='mcap')
    converter_options = ConverterOptions(
        input_serialization_format='cdr',
        output_serialization_format='cdr')
    reader = SequentialReader()
    reader.open(storage_options, converter_options)

    topic_types = reader.get_all_topics_and_types()
    type_map = {t.name: t.type for t in topic_types}

    T_map_odom = np.eye(4)
    T_odom_base = np.eye(4)
    prev_gt_x, prev_gt_y = None, None
    prev_slam_x, prev_slam_y = None, None
    first_timestamp = None

    errors = []          # APE values at each timestamp
    slam_poses = []      # (slam_x, slam_y) for RPE

    while reader.has_next():
        (topic, data, t) = reader.read_next()
        msg_type = get_message(type_map[topic])
        msg = deserialize_message(data, msg_type)

        if first_timestamp is None:
            first_timestamp = t

        if topic == '/odom':
            tx = msg.pose.pose.position.x
            ty = msg.pose.pose.position.y
            qx = msg.pose.pose.orientation.x
            qy = msg.pose.pose.orientation.y
            qz = msg.pose.pose.orientation.z
            qw = msg.pose.pose.orientation.w
            prev_gt_x, prev_gt_y = tx, ty
            T_odom_base = get_matrix(tx, ty, msg.pose.pose.position.z, qx, qy, qz, qw)

        elif topic == '/tf':
            for transform in msg.transforms:
                if transform.header.frame_id == 'map' and transform.child_frame_id == 'odom':
                    tr = transform.transform.translation
                    ro = transform.transform.rotation
                    T_map_odom = get_matrix(tr.x, tr.y, tr.z, ro.x, ro.y, ro.z, ro.w)

                    T_map_base = np.dot(T_map_odom, T_odom_base)
                    slam_x, slam_y, _ = get_pose_from_matrix(T_map_base)

                    if prev_gt_x is not None:
                        # APE: Euclidean distance between SLAM pose and Ground Truth pose
                        ape = math.hypot(prev_gt_x - slam_x, prev_gt_y - slam_y)
                        errors.append(ape)
                        slam_poses.append((slam_x, slam_y))

    if len(errors) < 2:
        print(f"❌ Not enough data in Trial {trial_num}")
        return None

    errors = np.array(errors)

    # ── 1. APE — Absolute Position Error (mean of all position errors) ──
    ape_mean = float(np.mean(errors))

    # ── 2. RMSE — Root Mean Square Error of position errors ──────────────
    rmse = float(np.sqrt(np.mean(errors ** 2)))

    # ── 3. RPE — Relative Pose Error ─────────────────────────────────────
    # Measures local drift: how much does the SLAM position change vs ground truth change
    # Computed as mean of |error[i+1] - error[i]| between consecutive frames
    rpe_vals = []
    for i in range(1, len(slam_poses)):
        dx_slam = slam_poses[i][0] - slam_poses[i-1][0]
        dy_slam = slam_poses[i][1] - slam_poses[i-1][1]
        rpe_vals.append(math.hypot(dx_slam, dy_slam))
    rpe = float(np.mean(rpe_vals)) if rpe_vals else 0.0

    print(f"✅ Trial {trial_num} Results:")
    print(f"   APE  (Mean Absolute Position Error): {ape_mean:.4f} m")
    print(f"   RMSE (Root Mean Square Error):       {rmse:.4f} m")
    print(f"   RPE  (Relative Pose Error):          {rpe:.6f} m/step")

    return {
        'Trial': trial_num,
        'APE (m)': round(ape_mean, 4),
        'RMSE (m)': round(rmse, 4),
        'RPE (m/step)': round(rpe, 6)
    }

def save_to_summary(result):
    file_exists = os.path.isfile(SUMMARY_CSV)
    with open(SUMMARY_CSV, 'a', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=['Trial', 'APE (m)', 'RMSE (m)', 'RPE (m/step)'])
        if not file_exists:
            writer.writeheader()
        writer.writerow(result)
    print(f"\n📊 Saved to: {SUMMARY_CSV}")

def main():
    if len(sys.argv) < 2:
        print("Usage: python3 process_trial.py <trial_number>")
        print("Example: python3 process_trial.py 1")
        print("\nMake sure your bag is named:  trial_1  (inside slam_research_data/)")
        return

    trial_num = int(sys.argv[1])
    result = process_trial(trial_num)

    if result:
        save_to_summary(result)
        print(f"\n✅ Trial {trial_num} complete! Run generate_research_graphs.py to update the graphs.")

if __name__ == '__main__':
    main()

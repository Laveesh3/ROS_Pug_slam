import pandas as pd
import numpy as np

def calculate_accuracy():
    csv_path = '/home/laveesh/pug2_ws/slam_research_data/comprehensive_report.csv'
    
    try:
        df = pd.read_csv(csv_path)
    except FileNotFoundError:
        print("Error: Could not find comprehensive_report.csv!")
        return

    # 1. Localization Accuracy
    pos_error = df['APE (m)']
    loc_mae = pos_error.mean()
    loc_max = pos_error.max()
    loc_rmse = np.sqrt((pos_error**2).mean())

    # 2. Mapping Accuracy (Proxy via all LiDAR obstacle clusters)
    # Collect error for every obstacle cluster column pair
    all_lidar_errors = pd.Series(dtype=float)
    for i in range(1, 11):
        gz_col   = f'Gazebo_Obstacle_{i}_Dist (m)'
        slam_col = f'SLAM_Obstacle_{i}_Dist (m)'
        if gz_col in df.columns and slam_col in df.columns:
            sub = df[[gz_col, slam_col]].dropna()
            if not sub.empty:
                err = abs(sub[gz_col] - sub[slam_col])
                all_lidar_errors = pd.concat([all_lidar_errors, err])
    
    map_mae = all_lidar_errors.mean()
    map_max = all_lidar_errors.max()
    map_rmse = np.sqrt((all_lidar_errors**2).mean())

    # 3. Odometry / Distance Tracking Accuracy
    dist_error = df['Distance_Estimation_Error (m)']
    dist_mae = dist_error.mean()
    dist_max = dist_error.max()
    dist_rmse = np.sqrt((dist_error**2).mean())

    report = f"""==================================================
SLAM RESEARCH: ACCURACY REPORT
==================================================

1. LOCALIZATION ACCURACY (Robot Pose Error)
--------------------------------------------------
Mean Absolute Error (MAE): {loc_mae:.6f} meters
Maximum Error:             {loc_max:.6f} meters
Root Mean Square (RMSE):   {loc_rmse:.6f} meters

2. ODOMETRY ACCURACY (Distance Tracking Error)
--------------------------------------------------
Mean Absolute Error (MAE): {dist_mae:.6f} meters
Maximum Error:             {dist_max:.6f} meters
Root Mean Square (RMSE):   {dist_rmse:.6f} meters

3. MAPPING ACCURACY (Obstacle Boundary Error)
--------------------------------------------------
Mean Absolute Error (MAE): {map_mae:.6f} meters
Maximum Error:             {map_max:.6f} meters
Root Mean Square (RMSE):   {map_rmse:.6f} meters

==================================================
"""
    print(report)
    
    with open('/home/laveesh/pug2_ws/slam_research_data/accuracy_report.txt', 'w') as f:
        f.write(report)
    
    print("✅ Saved report to accuracy_report.txt")

if __name__ == '__main__':
    calculate_accuracy()

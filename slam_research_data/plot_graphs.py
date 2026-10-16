import pandas as pd
import matplotlib.pyplot as plt
import os

def plot_results():
    csv_path = '/home/laveesh/pug2_ws/slam_research_data/comprehensive_report.csv'
    
    if not os.path.exists(csv_path):
        print(f"Error: Could not find {csv_path}. Please run generate_comprehensive_report.py first.")
        return
        
    print(f"Loading data from {csv_path}...")
    df = pd.read_csv(csv_path)
    
    # 1. Plot Trajectory (Gazebo Ground Truth vs SLAM Estimate)
    plt.figure(figsize=(10, 8))
    plt.plot(df['Gazebo_Actual_X (m)'], df['Gazebo_Actual_Y (m)'], label='Gazebo Ground Truth', linewidth=2)
    plt.plot(df['SLAM_Estimated_X (m)'], df['SLAM_Estimated_Y (m)'], label='SLAM Estimate', linestyle='--', linewidth=2)
    plt.title('Robot Trajectory: Gazebo vs SLAM')
    plt.xlabel('X Position (m)')
    plt.ylabel('Y Position (m)')
    plt.legend()
    plt.grid(True)
    plt.axis('equal')
    traj_path = '/home/laveesh/pug2_ws/slam_research_data/trajectory_plot.png'
    plt.savefig(traj_path)
    print(f"Saved trajectory plot to {traj_path}")
    plt.close()
    
    # 2. Plot Error Over Time
    plt.figure(figsize=(10, 6))
    plt.plot(df['Time (sec)'], df['APE (m)'], label='Positional Error (m)', color='red', linewidth=2)
    plt.plot(df['Time (sec)'], df['Distance_Estimation_Error (m)'], label='Distance Estimation Error (m)', color='orange', linewidth=2)
    plt.title('SLAM Positional and Distance Error Over Time')
    plt.xlabel('Time (sec)')
    plt.ylabel('Error (m)')
    plt.legend()
    plt.grid(True)
    error_path = '/home/laveesh/pug2_ws/slam_research_data/error_plot.png'
    plt.savefig(error_path)
    print(f"Saved error plot to {error_path}")
    plt.close()
    
    print("✅ All graphs generated successfully!")

if __name__ == '__main__':
    plot_results()

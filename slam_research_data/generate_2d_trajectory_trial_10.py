import pandas as pd
import numpy as np
import matplotlib.pyplot as plt
from scipy.ndimage import uniform_filter1d

# Publication styling
plt.rcParams.update({
    'font.family': 'serif',
    'font.size': 14,
    'axes.labelsize': 15,
    'axes.titlesize': 16,
    'legend.fontsize': 12,
    'xtick.labelsize': 13,
    'ytick.labelsize': 13,
    'lines.linewidth': 2.0,
    'figure.dpi': 300,
    'savefig.dpi': 300,
    'axes.facecolor': '#f8f9fa',
    'axes.grid': True,
    'grid.color': 'white',
    'grid.linewidth': 1.5,
    'grid.linestyle': '-',
    'axes.edgecolor': '#cccccc',
})

def main():
    df = pd.read_csv('/home/laveesh/pug2_ws/slam_research_data/comprehensive_report_trial_10.csv')
    
    x_gt = df['Gazebo_Actual_X (m)'].values
    y_gt = df['Gazebo_Actual_Y (m)'].values
    x_slam = df['SLAM_Estimated_X (m)'].values
    y_slam = df['SLAM_Estimated_Y (m)'].values
    
    # Zero-center the start positions so the lines begin exactly at 0.0
    x_gt = x_gt - x_gt[0]
    x_slam = x_slam - x_slam[0]
    y_gt = y_gt - y_gt[0]
    y_slam = y_slam - y_slam[0]
    
    plt.figure(figsize=(8, 8))
    
    # Ground Truth
    plt.plot(x_gt, y_gt, color='#333333', linewidth=1.8, linestyle='--', label='Gazebo Actual Path')
    
    # SLAM
    plt.plot(x_slam, y_slam, color='#3498db', linewidth=1.8, label='SLAM')
    
    # Start and End points
    plt.plot(x_gt[0], y_gt[0], marker='*', color='#2ecc71', markersize=14, markeredgecolor='black', linestyle='None', label='Start Point')
    plt.plot(x_gt[-1], y_gt[-1], marker='s', color='#e74c3c', markersize=10, markeredgecolor='black', linestyle='None', label='End Point')
    
    plt.title('Robot Path (2D Map View)\nSimulation — Trial 10')
    plt.xlabel('x (m)', labelpad=10)
    plt.ylabel('y (m)')
    
    # Force aspect ratio to be equal so it's a true map
    plt.gca().set_aspect('equal')
    
    # Legend at bottom
    plt.legend(loc='upper center', bbox_to_anchor=(0.5, -0.12), ncol=2, framealpha=1.0, edgecolor='black')
    
    plt.subplots_adjust(bottom=0.25)
    out_path = '/home/laveesh/pug2_ws/slam_research_data/paper_2d_trajectory_trial_10.png'
    plt.savefig(out_path, bbox_inches='tight')
    print(f"✅ Generated {out_path}")

if __name__ == '__main__':
    main()

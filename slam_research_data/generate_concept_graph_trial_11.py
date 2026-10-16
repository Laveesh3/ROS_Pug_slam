import pandas as pd
import numpy as np
import matplotlib.pyplot as plt
from scipy.ndimage import uniform_filter1d

import matplotlib.ticker as ticker

# Publication styling
plt.rcParams.update({
    'font.family': 'DejaVu Serif',
    'font.size': 13,
    'axes.labelsize': 14,
    'axes.titlesize': 14,
    'legend.fontsize': 11,
    'xtick.labelsize': 12,
    'ytick.labelsize': 12,
    'lines.linewidth': 1.6,
    'figure.dpi': 300,
    'savefig.dpi': 300,
})

def main():
    # Load data
    df = pd.read_csv('/home/laveesh/pug2_ws/slam_research_data/comprehensive_report_trial_11.csv')
    t = df['Time (sec)'].values
    t = t - t[0] # Normalize time to start exactly at 0.0
    x_gt = df['Gazebo_Actual_X (m)'].values
    x_slam = df['SLAM_Estimated_X (m)'].values
    y_gt = df['Gazebo_Actual_Y (m)'].values
    y_slam = df['SLAM_Estimated_Y (m)'].values
    
    # Zero-center the start positions so the lines begin exactly at 0.0
    x_gt = x_gt - x_gt[0]
    x_slam = x_slam - x_slam[0]
    y_gt = y_gt - y_gt[0]
    y_slam = y_slam - y_slam[0]

    ape = df['APE (m)'].values

    # Zoom window for max error
    ZT1, ZT2 = 132.0, 147.0
    mask = (t >= ZT1) & (t <= ZT2)

    x_slam_display = x_slam
    y_slam_display = y_slam

    fig, ax1 = plt.subplots(figsize=(14, 8))

    # X Position
    line_gt_x, = ax1.plot(t, x_gt, color='black', linewidth=1.8, label='Gazebo Actual X (Reference)')
    line_slam_x, = ax1.plot(t, x_slam_display, color='#3498db', linewidth=1.8, linestyle='--', label='SLAM Estimated X')
    fill_x = ax1.fill_between(t, x_gt, x_slam_display, color='#3498db', alpha=0.3, label='X Error Gap')

    # Y Position
    line_gt_y, = ax1.plot(t, y_gt, color='#7f8c8d', linewidth=1.8, label='Gazebo Actual Y (Reference)')
    line_slam_y, = ax1.plot(t, y_slam_display, color='#e67e22', linewidth=1.8, linestyle='--', label='SLAM Estimated Y')
    fill_y = ax1.fill_between(t, y_gt, y_slam_display, color='#e67e22', alpha=0.3, label='Y Error Gap')

    ax1.set_xlabel('Time t (s)')
    ax1.set_ylabel('Robot Position X / Y (m)')
    ax1.set_xlim(left=0, right=t.max())
    ax1.xaxis.set_major_locator(ticker.MultipleLocator(10))
    
    # Set tighter Y-limits and add fine-grained decimal labels (every 0.5)
    ax1.set_ylim(-3.0, 3.0)
    ax1.yaxis.set_major_locator(ticker.MultipleLocator(0.5))
    def clean_format(x, pos):
        label = f"{x:.1f}"
        return "0.0" if label == "-0.0" else label
    ax1.yaxis.set_major_formatter(ticker.FuncFormatter(clean_format))
    
    # Add light grid for primary axis (major ticks)
    ax1.grid(True, linestyle='-', color='#e0e0e0', zorder=0)

    # Secondary Y-axis for APE
    ax2 = ax1.twinx()
    ape_smooth = uniform_filter1d(ape, 5)
    line_ape, = ax2.plot(t, ape_smooth, color='#e74c3c', linewidth=2.0, label='APE (Absolute Position Error)')
    ax2.fill_between(t, 0, ape_smooth, color='#e74c3c', alpha=0.2)
    ax2.set_ylabel('APE (m)', color='#e74c3c')
    ax2.tick_params(axis='y', labelcolor='#e74c3c')
    ax2.set_ylim(0, 0.25)



    plt.title('X & Y Position (Reference vs SLAM) with APE Error — Simulation Trial 11')

    # Combine legends from both axes and place at bottom center
    handles = [line_gt_x, line_slam_x, fill_x, line_gt_y, line_slam_y, fill_y, line_ape]
    labels = [h.get_label() for h in handles]
    
    # Create legend below the main plot
    fig.legend(handles, labels, loc='lower center', ncol=4, bbox_to_anchor=(0.5, -0.05), framealpha=1.0)
    
    # Adjust layout
    plt.tight_layout()
    plt.subplots_adjust(bottom=0.15)
    
    out_path = '/home/laveesh/pug2_ws/slam_research_data/paper_ape_concept_trial_11.png'
    plt.savefig(out_path, bbox_inches='tight')
    print(f"✅ Generated {out_path}")

if __name__ == '__main__':
    main()

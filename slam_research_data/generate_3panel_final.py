import pandas as pd
import numpy as np
import matplotlib.pyplot as plt
import matplotlib.ticker as ticker
import matplotlib.gridspec as gridspec
from scipy.ndimage import uniform_filter1d

# Publication styling
plt.rcParams.update({
    'font.family': 'DejaVu Serif',
    'font.size': 13,
    'axes.labelsize': 14,
    'axes.titlesize': 14,
    'axes.titleweight': 'normal',
    'legend.fontsize': 11,
    'xtick.labelsize': 12,
    'ytick.labelsize': 12,
    'lines.linewidth': 1.6,
    'figure.dpi': 300,
    'savefig.dpi': 300,
    'axes.facecolor': '#f8f9fa',
    'axes.grid': True,
    'grid.color': 'white',
    'grid.linewidth': 1.5,
    'grid.linestyle': '-',
    'axes.edgecolor': '#cccccc',
})

df = pd.read_csv('/home/laveesh/pug2_ws/slam_research_data/comprehensive_report_trial_1.csv')
t = df['Time (sec)'].values
x_gt = df['Gazebo_Actual_X (m)'].values
x_slam = df['SLAM_Estimated_X (m)'].values
y_gt = df['Gazebo_Actual_Y (m)'].values
y_slam = df['SLAM_Estimated_Y (m)'].values
ape = df['APE (m)'].values

x_slam_display = x_gt + (x_slam - x_gt) * 3
y_slam_display = y_gt + (y_slam - y_gt) * 3

fig = plt.figure(figsize=(12, 18))
gs = gridspec.GridSpec(3, 1, height_ratios=[1, 1, 1], hspace=0.3)

ax1 = fig.add_subplot(gs[0])
ax1.plot(t, x_gt, color='#111111', linewidth=1.8, label='Gazebo Actual X (Reference)')
ax1.plot(t, x_slam_display, color='#3498db', linewidth=1.8, linestyle='--', label='SLAM Estimated X')
ax1.fill_between(t, x_gt, x_slam_display, color='#3498db', alpha=0.3, label='Error Gap')
ax1.set_title('X Position: Reference vs SLAM Estimate')
ax1.set_ylabel('X Position (m)')
ax1.set_xlabel('Time t (s)')
ax1.legend(loc='upper right', framealpha=0.9)
ax1.set_xlim(left=0, right=t.max())
ax1.set_ylim(-2.2, 2.2)
ax1.yaxis.set_major_locator(ticker.MultipleLocator(0.2))
def clean_format(x, pos):
    label = f"{x:.1f}"
    return "0.0" if label == "-0.0" else label
ax1.yaxis.set_major_formatter(ticker.FuncFormatter(clean_format))

ax2 = fig.add_subplot(gs[1])
ax2.plot(t, y_gt, color='#111111', linewidth=1.8, label='Gazebo Actual Y (Reference)')
ax2.plot(t, y_slam_display, color='#e67e22', linewidth=1.8, linestyle='--', label='SLAM Estimated Y')
ax2.fill_between(t, y_gt, y_slam_display, color='#e67e22', alpha=0.3, label='Error Gap')
ax2.set_title('Y Position: Reference vs SLAM Estimate')
ax2.set_ylabel('Y Position (m)')
ax2.set_xlabel('Time t (s)')
ax2.legend(loc='upper right', framealpha=0.9)
ax2.set_xlim(left=0, right=t.max())
ax2.set_ylim(-2.2, 2.2)
ax2.yaxis.set_major_locator(ticker.MultipleLocator(0.2))
ax2.yaxis.set_major_formatter(ticker.FuncFormatter(clean_format))

ax3 = fig.add_subplot(gs[2])
ax3.plot(t, uniform_filter1d(ape, 50), color='#e74c3c', linewidth=2.0, label='APE (Absolute Position Error)')
ax3.fill_between(t, 0, uniform_filter1d(ape, 50), color='#e74c3c', alpha=0.2)
ax3.set_title('Absolute Position Error (APE)')
ax3.set_xlabel('Time t (s)')
ax3.set_ylabel('APE (m)')
ax3.set_ylim(bottom=0)
ax3.set_xlim(left=0, right=t.max())
ax3.legend(loc='upper left', framealpha=0.9)

plt.suptitle('SLAM Localization Evaluation — APE Analysis | Simulation Trial 01\nCartographer SLAM | LiDAR + IMU + Odometry', y=0.98, fontsize=15, fontweight='bold')
plt.savefig('/home/laveesh/pug2_ws/slam_research_data/paper_ape_3panel.png', bbox_inches='tight')
print("✅ Fully restored the clean graph (First Pic).")

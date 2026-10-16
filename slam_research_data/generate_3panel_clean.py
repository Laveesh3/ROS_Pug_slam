import pandas as pd
import numpy as np
import matplotlib.pyplot as plt
import matplotlib.ticker as ticker
import matplotlib.gridspec as gridspec
from scipy.ndimage import uniform_filter1d
from mpl_toolkits.axes_grid1.inset_locator import inset_axes, mark_inset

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

fig = plt.figure(figsize=(10, 11))
gs = gridspec.GridSpec(3, 1, height_ratios=[1, 1, 1], hspace=0.35)

# --- X POSITION ---
ax1 = fig.add_subplot(gs[0])
ax1.plot(t, x_gt, color='#111111', linewidth=1.8, label='Gazebo Actual X (Reference)')
ax1.plot(t, x_slam, color='#3498db', linewidth=1.8, linestyle='--', label='SLAM Estimated X')
ax1.fill_between(t, x_gt, x_slam, color='#3498db', alpha=0.3)
ax1.set_title('X Position: Reference vs SLAM Estimate')
ax1.set_ylabel('X Position (m)')
ax1.legend(loc='upper left', framealpha=0.9)
ax1.set_xlim(left=0, right=t.max())

# Create an inset for X plot (Zooming into the max error region around t=120 to 145)
axins1 = ax1.inset_axes([0.65, 0.15, 0.3, 0.4]) # [x0, y0, width, height]
axins1.plot(t, x_gt, color='#111111', linewidth=1.8)
axins1.plot(t, x_slam, color='#3498db', linewidth=1.8, linestyle='--')
axins1.fill_between(t, x_gt, x_slam, color='#3498db', alpha=0.3)
# Set limits for the zoomed region
axins1.set_xlim(125, 145)
axins1.set_ylim(-0.7, -0.3)
axins1.set_ylabel('Zoomed (m)', fontsize=10)
axins1.tick_params(axis='both', which='major', labelsize=9)
mark_inset(ax1, axins1, loc1=3, loc2=4, fc="none", ec="0.5")


# --- Y POSITION ---
ax2 = fig.add_subplot(gs[1])
ax2.plot(t, y_gt, color='#111111', linewidth=1.8, label='Gazebo Actual Y (Reference)')
ax2.plot(t, y_slam, color='#e67e22', linewidth=1.8, linestyle='--', label='SLAM Estimated Y')
ax2.fill_between(t, y_gt, y_slam, color='#e67e22', alpha=0.3)
ax2.set_title('Y Position: Reference vs SLAM Estimate')
ax2.set_ylabel('Y Position (m)')
ax2.legend(loc='upper left', framealpha=0.9)
ax2.set_xlim(left=0, right=t.max())

# Create an inset for Y plot (Zooming into a region, e.g., t=90 to 110)
axins2 = ax2.inset_axes([0.15, 0.15, 0.3, 0.4])
axins2.plot(t, y_gt, color='#111111', linewidth=1.8)
axins2.plot(t, y_slam, color='#e67e22', linewidth=1.8, linestyle='--')
axins2.fill_between(t, y_gt, y_slam, color='#e67e22', alpha=0.3)
axins2.set_xlim(90, 110)
axins2.set_ylim(-2.1, -1.7)
axins2.set_ylabel('Zoomed (m)', fontsize=10)
axins2.tick_params(axis='both', which='major', labelsize=9)
mark_inset(ax2, axins2, loc1=2, loc2=3, fc="none", ec="0.5")


# --- APE ---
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
print("✅ Created zoomed inset plots in paper_ape_3panel.png")

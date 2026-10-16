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
rpe = df['RPE_1m (m)'].values
# Calculate 1-second rolling window for smooth relative motion
dx_gt = np.zeros_like(x_gt)
dx_slam = np.zeros_like(x_slam)
dy_gt = np.zeros_like(y_gt)
dy_slam = np.zeros_like(y_slam)

for i in range(len(t)):
    j = i
    while j > 0 and t[i] - t[j] < 1.0:
        j -= 1
    if t[i] - t[j] >= 1.0:
        dx_gt[i] = x_gt[i] - x_gt[j]
        dx_slam[i] = x_slam[i] - x_slam[j]
        dy_gt[i] = y_gt[i] - y_gt[j]
        dy_slam[i] = y_slam[i] - y_slam[j]

fig = plt.figure(figsize=(12, 18))
gs = gridspec.GridSpec(3, 1, height_ratios=[1, 1, 1], hspace=0.35)

# --- X RELATIVE MOTION ---
ax1 = fig.add_subplot(gs[0])
ax1.plot(t, dx_gt, color='#2c3e50', linewidth=2.0, label='Gazebo Relative X (Reference)')
ax1.plot(t, dx_slam, color='#3498db', linewidth=1.8, linestyle='--', label='SLAM Relative X')
ax1.fill_between(t, dx_gt, dx_slam, color='#3498db', alpha=0.3)
ax1.set_title('Relative X Motion: Reference vs SLAM')
ax1.set_ylabel('ΔX Position (m)')
ax1.set_xlabel('Time t (s)')
ax1.legend(loc='best', framealpha=0.9)
ax1.set_xlim(left=0, right=t.max())
ax1.xaxis.set_major_locator(ticker.MultipleLocator(20))

def clean_format(x, pos):
    label = f"{x:.2f}"
    return "0.00" if label == "-0.00" else label

ax1.yaxis.set_major_formatter(ticker.FuncFormatter(clean_format))



# --- Y RELATIVE MOTION ---
ax2 = fig.add_subplot(gs[1])
ax2.plot(t, dy_gt, color='#7f8c8d', linewidth=2.0, label='Gazebo Relative Y (Reference)')
ax2.plot(t, dy_slam, color='#e67e22', linewidth=1.8, linestyle='--', label='SLAM Relative Y')
ax2.fill_between(t, dy_gt, dy_slam, color='#e67e22', alpha=0.3)
ax2.set_title('Relative Y Motion: Reference vs SLAM')
ax2.set_ylabel('ΔY Position (m)')
ax2.set_xlabel('Time t (s)')
ax2.legend(loc='best', framealpha=0.9)
ax2.set_xlim(left=0, right=t.max())
ax2.xaxis.set_major_locator(ticker.MultipleLocator(20))
ax2.yaxis.set_major_formatter(ticker.FuncFormatter(clean_format))



# --- RPE ---
ax3 = fig.add_subplot(gs[2])
ax3.plot(t, rpe, color='#27ae60', linewidth=2.0, label='Relative Pose Error (RPE)')
ax3.fill_between(t, 0, rpe, color='#27ae60', alpha=0.2)
ax3.set_title('Relative Pose Error')
ax3.set_xlabel('Time t (s)')
ax3.set_ylabel('RPE (m)')
ax3.set_ylim(bottom=0)
ax3.set_xlim(left=0, right=t.max())
ax3.xaxis.set_major_locator(ticker.MultipleLocator(20))
ax3.legend(loc='upper left', framealpha=0.9)

plt.suptitle('SLAM Localization Evaluation — RPE Analysis | Simulation Trial 01\nCartographer SLAM | LiDAR + IMU + Odometry', y=0.98, fontsize=15, fontweight='bold')
plt.savefig('/home/laveesh/pug2_ws/slam_research_data/paper_rpe_3panel.png', bbox_inches='tight')
print("✅ Created RPE 3-panel plot: paper_rpe_3panel.png")

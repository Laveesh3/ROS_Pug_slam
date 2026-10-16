import pandas as pd
import numpy as np
import matplotlib.pyplot as plt
import matplotlib.ticker as ticker
from scipy.ndimage import uniform_filter1d

# Publication styling (same as 3-panel graph)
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

# Load data
df = pd.read_csv('/home/laveesh/pug2_ws/slam_research_data/comprehensive_report_trial_1.csv')
t      = df['Time (sec)'].values
x_gt   = df['Gazebo_Actual_X (m)'].values
x_slam = df['SLAM_Estimated_X (m)'].values

# 20x gap exaggeration — with sign-flip correction:
# Calculate exaggerated values (10x multiplier on the gap)
# X: Use a smooth sign function to ensure the exaggerated line is always pushed
# away from the zero axis (downwards when negative, upwards when positive)
# without discontinuous jumps when GT crosses zero.
error_x = np.abs(x_slam - x_gt)
sign_smooth = np.tanh(x_gt / 0.05)
x_slam_exaggerated = x_gt + sign_smooth * error_x * 10

# ── Figure ──────────────────────────────────────────────────────────────────
fig, ax = plt.subplots(figsize=(11, 5))

ax.plot(t, x_gt,              color='#111111', linewidth=2.0,
        label='Gazebo Actual X (Reference)', zorder=4)
ax.plot(t, x_slam_exaggerated, color='#3498db', linewidth=2.0, linestyle='--',
        label='SLAM Estimated X', zorder=4)
ax.fill_between(t, x_gt, x_slam_exaggerated, color='#3498db', alpha=0.30, zorder=2, label='Error Gap')

ax.set_title('X Position: Reference vs SLAM Estimate', fontsize=15, pad=12)
ax.set_xlabel('Time t (s)', fontsize=13)
ax.set_ylabel('X Position (m)', fontsize=13)
ax.set_xlim(0, t.max())
ax.legend(loc='lower left', framealpha=0.9, fontsize=11)

plt.suptitle('SLAM Localization Evaluation — APE Analysis | Simulation Trial 01\n'
             'Cartographer SLAM | LiDAR + IMU + Odometry',
             y=1.02, fontsize=14, fontweight='bold')

plt.tight_layout()
plt.savefig('/home/laveesh/pug2_ws/slam_research_data/x_position_graph.png',
            bbox_inches='tight')
print("✅ Done: x_position_graph.png saved.")

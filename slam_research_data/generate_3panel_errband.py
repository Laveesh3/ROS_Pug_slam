import pandas as pd
import numpy as np
import matplotlib.pyplot as plt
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
x_gt   = df['Gazebo_Actual_X (m)'].values
x_slam = df['SLAM_Estimated_X (m)'].values
y_gt   = df['Gazebo_Actual_Y (m)'].values
y_slam = df['SLAM_Estimated_Y (m)'].values
ape    = df['APE (m)'].values

# Actual per-axis errors
x_err = x_slam - x_gt          # signed X error
y_err = y_slam - y_gt          # signed Y error

# Scale factor: to make the gap VISIBLE in the ±2m axis, expand the
# shaded band by a factor while keeping BOTH LINES at true positions.
# The shaded region represents: Gazebo ± (real_error * SCALE_VIS)
# We annotate the scale so the reader knows it's magnified.
SCALE_VIS = 20

fig = plt.figure(figsize=(11, 11))
gs = gridspec.GridSpec(3, 1, height_ratios=[1, 1, 1], hspace=0.38)

# ── X POSITION ────────────────────────────────────────────────────────────────
ax1 = fig.add_subplot(gs[0])

# Real lines — both at their true positions (both will be negative at t=141)
ax1.plot(t, x_gt,   color='#111111', linewidth=2.0, label='Gazebo Actual X (Reference)', zorder=4)
ax1.plot(t, x_slam, color='#3498db', linewidth=2.0, linestyle='--', label='SLAM Estimated X', zorder=4)

# Shaded error band: centered on Gazebo, half-width = |x_err| * SCALE_VIS
# This is VISUAL ONLY — it shows where the error is growing / shrinking
band_upper = x_gt + x_err * SCALE_VIS
band_lower = x_gt
ax1.fill_between(t, band_lower, band_upper,
                 where=(x_err > 0), color='#3498db', alpha=0.35,
                 label=f'Error band (×{SCALE_VIS} magnified)')
ax1.fill_between(t, band_upper, band_lower,
                 where=(x_err < 0), color='#e74c3c', alpha=0.35)

ax1.set_title('X Position: Reference vs SLAM Estimate')
ax1.set_ylabel('X Position (m)')
ax1.legend(loc='upper right', framealpha=0.9, fontsize=10)
ax1.set_xlim(0, t.max())

# ── Y POSITION ────────────────────────────────────────────────────────────────
ax2 = fig.add_subplot(gs[1])

ax2.plot(t, y_gt,   color='#111111', linewidth=2.0, label='Gazebo Actual Y (Reference)', zorder=4)
ax2.plot(t, y_slam, color='#e67e22', linewidth=2.0, linestyle='--', label='SLAM Estimated Y', zorder=4)

band_upper_y = y_gt + y_err * SCALE_VIS
band_lower_y = y_gt
ax2.fill_between(t, band_lower_y, band_upper_y,
                 where=(y_err > 0), color='#e67e22', alpha=0.35,
                 label=f'Error band (×{SCALE_VIS} magnified)')
ax2.fill_between(t, band_upper_y, band_lower_y,
                 where=(y_err < 0), color='#e74c3c', alpha=0.35)

ax2.set_title('Y Position: Reference vs SLAM Estimate')
ax2.set_ylabel('Y Position (m)')
ax2.legend(loc='upper right', framealpha=0.9, fontsize=10)
ax2.set_xlim(0, t.max())

# ── APE ───────────────────────────────────────────────────────────────────────
ax3 = fig.add_subplot(gs[2])
ape_s = uniform_filter1d(ape, 50)
ax3.plot(t, ape_s, color='#e74c3c', linewidth=2.0, label='APE (Absolute Position Error)')
ax3.fill_between(t, 0, ape_s, color='#e74c3c', alpha=0.2)
ax3.set_title('Absolute Position Error (APE)')
ax3.set_xlabel('Time t (s)')
ax3.set_ylabel('APE (m)')
ax3.set_ylim(bottom=0)
ax3.set_xlim(0, t.max())
ax3.legend(loc='upper right', framealpha=0.9)

plt.suptitle('SLAM Localization Evaluation — APE Analysis | Simulation Trial 01\n'
             'Cartographer SLAM | LiDAR + IMU + Odometry',
             y=0.99, fontsize=15, fontweight='bold')

plt.savefig('/home/laveesh/pug2_ws/slam_research_data/paper_ape_3panel.png',
            bbox_inches='tight')
print("✅ Generated: real line positions + magnified error band.")

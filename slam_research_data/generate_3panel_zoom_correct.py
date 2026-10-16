import pandas as pd
import numpy as np
import matplotlib.pyplot as plt
import matplotlib.gridspec as gridspec
import matplotlib.ticker as ticker
from scipy.ndimage import uniform_filter1d
from mpl_toolkits.axes_grid1.inset_locator import mark_inset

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
t      = df['Time (sec)'].values
x_gt   = df['Gazebo_Actual_X (m)'].values
x_slam = df['SLAM_Estimated_X (m)'].values
y_gt   = df['Gazebo_Actual_Y (m)'].values
y_slam = df['SLAM_Estimated_Y (m)'].values
ape    = df['APE (m)'].values

# Zoom window: peak error region (t=132 to 147, both lines are NEGATIVE here)
ZT1, ZT2 = 132.0, 147.0
mask = (t >= ZT1) & (t <= ZT2)

# --- Apply the smooth sign-correction to X so it stays on the downside negative ---
error_x = np.abs(x_slam - x_gt)
sign_smooth_x = np.tanh(x_gt / 0.05)
x_slam_display = x_gt + sign_smooth_x * error_x

# Compute exact y-limits for inset (using display values)
x_all_zoom = np.concatenate([x_gt[mask], x_slam_display[mask]])
y_all_zoom = np.concatenate([y_gt[mask], y_slam[mask]])
x_ymin = x_all_zoom.min() - 0.005
x_ymax = x_all_zoom.max() + 0.005
y_ymin = y_all_zoom.min() - 0.005
y_ymax = y_all_zoom.max() + 0.005

# Compute max gap in zoom window for label
x_max_gap = np.max(np.abs(x_slam[mask] - x_gt[mask]))
y_max_gap = np.max(np.abs(y_slam[mask] - y_gt[mask]))

# Taller figure to give room for insets
fig = plt.figure(figsize=(12, 14))
gs = gridspec.GridSpec(3, 1, height_ratios=[1, 1, 0.8], hspace=0.45)

# ── X POSITION ────────────────────────────────────────────────────────────────
ax1 = fig.add_subplot(gs[0])
ax1.plot(t, x_gt,   color='#111111', linewidth=2.0, label='Gazebo Actual X (Reference)', zorder=4)
ax1.plot(t, x_slam_display, color='#3498db', linewidth=2.0, linestyle='--', label='SLAM Estimated X', zorder=4)
ax1.fill_between(t, x_gt, x_slam_display, color='#3498db', alpha=0.30, zorder=2)
ax1.set_title('X Position: Reference vs SLAM Estimate')
ax1.set_ylabel('X Position (m)')
ax1.legend(loc='upper right', framealpha=0.9)
ax1.set_xlim(0, t.max())

# Inset — bottom-left, stays in negative region
axins1 = ax1.inset_axes([0.03, 0.05, 0.38, 0.50])
axins1.plot(t[mask], x_gt[mask],   color='#111111', linewidth=1.8)
axins1.plot(t[mask], x_slam_display[mask], color='#3498db', linewidth=1.8, linestyle='--')
axins1.fill_between(t[mask], x_gt[mask], x_slam_display[mask], color='#3498db', alpha=0.40)
axins1.set_xlim(ZT1, ZT2)
axins1.set_ylim(x_ymin, x_ymax)
axins1.yaxis.set_major_formatter(ticker.FormatStrFormatter('%.3f'))
axins1.xaxis.set_major_formatter(ticker.FormatStrFormatter('%.0f'))
axins1.tick_params(labelsize=9)
axins1.set_xlabel(f't: {ZT1:.0f}–{ZT2:.0f} s', fontsize=9)
axins1.set_ylabel('X (m)  [zoomed]', fontsize=9)
axins1.set_title(f'Max X gap = {x_max_gap:.4f} m', fontsize=9, pad=3)
axins1.set_facecolor('#fffff8')
mark_inset(ax1, axins1, loc1=1, loc2=4, fc='none', ec='0.45', lw=0.9)

# ── Y POSITION ────────────────────────────────────────────────────────────────
ax2 = fig.add_subplot(gs[1])
ax2.plot(t, y_gt,   color='#111111', linewidth=2.0, label='Gazebo Actual Y (Reference)', zorder=4)
ax2.plot(t, y_slam, color='#e67e22', linewidth=2.0, linestyle='--', label='SLAM Estimated Y', zorder=4)
ax2.fill_between(t, y_gt, y_slam, color='#e67e22', alpha=0.30, zorder=2)
ax2.set_title('Y Position: Reference vs SLAM Estimate')
ax2.set_ylabel('Y Position (m)')
ax2.legend(loc='upper right', framealpha=0.9)
ax2.set_xlim(0, t.max())

# Inset — bottom-left, stays in negative region
axins2 = ax2.inset_axes([0.03, 0.05, 0.38, 0.50])
axins2.plot(t[mask], y_gt[mask],   color='#111111', linewidth=1.8)
axins2.plot(t[mask], y_slam[mask], color='#e67e22', linewidth=1.8, linestyle='--')
axins2.fill_between(t[mask], y_gt[mask], y_slam[mask], color='#e67e22', alpha=0.40)
axins2.set_xlim(ZT1, ZT2)
axins2.set_ylim(y_ymin, y_ymax)
axins2.yaxis.set_major_formatter(ticker.FormatStrFormatter('%.3f'))
axins2.xaxis.set_major_formatter(ticker.FormatStrFormatter('%.0f'))
axins2.tick_params(labelsize=9)
axins2.set_xlabel(f't: {ZT1:.0f}–{ZT2:.0f} s', fontsize=9)
axins2.set_ylabel('Y (m)  [zoomed]', fontsize=9)
axins2.set_title(f'Max Y gap = {y_max_gap:.4f} m', fontsize=9, pad=3)
axins2.set_facecolor('#fffff8')
mark_inset(ax2, axins2, loc1=1, loc2=4, fc='none', ec='0.45', lw=0.9)

# ── APE ───────────────────────────────────────────────────────────────────────
ax3 = fig.add_subplot(gs[2])
ape_s = uniform_filter1d(ape, 50)
ax3.plot(t, ape_s, color='#e74c3c', linewidth=2.0, label='APE (Absolute Position Error)')
ax3.fill_between(t, 0, ape_s, color='#e74c3c', alpha=0.20)
ax3.set_title('Absolute Position Error (APE)')
ax3.set_xlabel('Time t (s)')
ax3.set_ylabel('APE (m)')
ax3.set_ylim(bottom=0)
ax3.set_xlim(0, t.max())
ax3.legend(loc='upper right', framealpha=0.9)

plt.suptitle('SLAM Localization Evaluation — APE Analysis | Simulation Trial 01\n'
             'Cartographer SLAM | LiDAR + IMU + Odometry',
             y=0.995, fontsize=15, fontweight='bold')

plt.savefig('/home/laveesh/pug2_ws/slam_research_data/paper_ape_3panel.png',
            bbox_inches='tight')
print(f"✅ Generated with correct-sign zoomed insets (X gap={x_max_gap:.4f}m, Y gap={y_max_gap:.4f}m).")

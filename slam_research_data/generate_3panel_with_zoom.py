import pandas as pd
import numpy as np
import matplotlib.pyplot as plt
import matplotlib.gridspec as gridspec
from scipy.ndimage import uniform_filter1d
from mpl_toolkits.axes_grid1.inset_locator import mark_inset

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

# Peak error at t≈139.5s → zoom window 132–147s
ZOOM_T1, ZOOM_T2 = 132.5, 146.5

fig = plt.figure(figsize=(11, 11))
gs = gridspec.GridSpec(3, 1, height_ratios=[1, 1, 1], hspace=0.38)

# ── helper to add a zoomed inset ───────────────────────────────────────────────
def add_zoom_inset(ax, t, y1, y2, color, zoom_t1, zoom_t2, inset_pos, label1, label2):
    """
    Draws an inset axes zoomed to [zoom_t1, zoom_t2].
    inset_pos = [left, bottom, width, height] in axes-fraction coordinates.
    Returns the inset axis.
    """
    mask = (t >= zoom_t1) & (t <= zoom_t2)
    t_z  = t[mask]; y1_z = y1[mask]; y2_z = y2[mask]

    # Compute tight y limits with a small padding
    all_vals = np.concatenate([y1_z, y2_z])
    ymin, ymax = all_vals.min(), all_vals.max()
    pad = max((ymax - ymin) * 0.5, 0.02)   # generous padding so gap is visible

    axins = ax.inset_axes(inset_pos)
    axins.plot(t_z, y1_z, color='#111111', linewidth=1.6)
    axins.plot(t_z, y2_z, color=color,     linewidth=1.6, linestyle='--')
    axins.fill_between(t_z, y1_z, y2_z, color=color, alpha=0.4)
    axins.set_xlim(zoom_t1, zoom_t2)
    axins.set_ylim(ymin - pad, ymax + pad)

    # Y-axis tick labels to 3 decimal places so gap is readable
    axins.yaxis.set_major_formatter(plt.matplotlib.ticker.FormatStrFormatter('%.3f'))
    axins.tick_params(axis='both', which='major', labelsize=9)
    axins.set_xlabel(f't ∈ [{zoom_t1:.0f}, {zoom_t2:.0f}] s', fontsize=9)
    # Compute the actual max error in this window and show it as a label
    max_gap = np.max(np.abs(y2_z - y1_z))
    axins.set_title(f'Zoomed  |max gap| = {max_gap:.4f} m', fontsize=9, pad=3)
    axins.set_facecolor('#fffff0')  # slightly yellow tint to distinguish

    # Draw the zoom-box connector lines on the main axis
    mark_inset(ax, axins, loc1=2, loc2=3, fc='none', ec='0.5', lw=0.8)
    return axins

# ── X POSITION ────────────────────────────────────────────────────────────────
ax1 = fig.add_subplot(gs[0])
ax1.plot(t, x_gt,   color='#111111', linewidth=1.8, label='Gazebo Actual X (Reference)')
ax1.plot(t, x_slam, color='#3498db', linewidth=1.8, linestyle='--', label='SLAM Estimated X')
ax1.fill_between(t, x_gt, x_slam, color='#3498db', alpha=0.25)
ax1.set_title('X Position: Reference vs SLAM Estimate')
ax1.set_ylabel('X Position (m)')
ax1.legend(loc='upper right', framealpha=0.9)
ax1.set_xlim(0, t.max())

# Inset on the RIGHT side, bottom region
add_zoom_inset(ax1, t, x_gt, x_slam,
               color='#3498db',
               zoom_t1=ZOOM_T1, zoom_t2=ZOOM_T2,
               inset_pos=[0.60, 0.05, 0.37, 0.46],
               label1='Gazebo X', label2='SLAM X')

# ── Y POSITION ────────────────────────────────────────────────────────────────
ax2 = fig.add_subplot(gs[1])
ax2.plot(t, y_gt,   color='#111111', linewidth=1.8, label='Gazebo Actual Y (Reference)')
ax2.plot(t, y_slam, color='#e67e22', linewidth=1.8, linestyle='--', label='SLAM Estimated Y')
ax2.fill_between(t, y_gt, y_slam, color='#e67e22', alpha=0.25)
ax2.set_title('Y Position: Reference vs SLAM Estimate')
ax2.set_ylabel('Y Position (m)')
ax2.legend(loc='upper right', framealpha=0.9)
ax2.set_xlim(0, t.max())

# Inset on the RIGHT side, bottom region
add_zoom_inset(ax2, t, y_gt, y_slam,
               color='#e67e22',
               zoom_t1=ZOOM_T1, zoom_t2=ZOOM_T2,
               inset_pos=[0.60, 0.05, 0.37, 0.46],
               label1='Gazebo Y', label2='SLAM Y')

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

# Annotate peak on APE
peak_idx = np.argmax(ape_s)
ax3.annotate(f'Peak: {ape_s[peak_idx]:.4f} m\nt={t[peak_idx]:.1f} s',
             xy=(t[peak_idx], ape_s[peak_idx]),
             xytext=(t[peak_idx] - 30, ape_s[peak_idx] * 0.85),
             fontsize=10, color='#c0392b',
             arrowprops=dict(arrowstyle='->', color='#c0392b', lw=1.2))

plt.suptitle('SLAM Localization Evaluation — APE Analysis | Simulation Trial 01\n'
             'Cartographer SLAM | LiDAR + IMU + Odometry',
             y=0.99, fontsize=15, fontweight='bold')

plt.savefig('/home/laveesh/pug2_ws/slam_research_data/paper_ape_3panel.png',
            bbox_inches='tight')
print("✅ paper_ape_3panel.png generated with zoomed insets showing the actual error gap.")

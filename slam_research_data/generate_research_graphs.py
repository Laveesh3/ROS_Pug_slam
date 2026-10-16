import os
import glob
import pandas as pd
import numpy as np
import matplotlib.pyplot as plt
import matplotlib.ticker as ticker
from scipy.ndimage import uniform_filter1d

DATA_DIR = '/home/laveesh/pug2_ws/slam_research_data'

# ── Color palette matching research paper style ───────────────────────────────
TRIAL_COLORS = ['#1f77b4', '#2ca02c', '#d62728', '#9467bd', '#8c564b',
                '#e377c2', '#7f7f7f', '#bcbd22']

def set_publication_style():
    plt.rcParams.update({
        'font.family': 'DejaVu Serif',
        'font.size': 13,
        'axes.labelsize': 14,
        'axes.titlesize': 14,
        'axes.titleweight': 'normal',
        'legend.fontsize': 11,
        'xtick.labelsize': 12,
        'ytick.labelsize': 12,
        'lines.linewidth': 1.2,
        'figure.dpi': 300,
        'savefig.dpi': 300,
        'axes.facecolor': '#e8ecf5',
        'axes.grid': True,
        'grid.color': 'white',
        'grid.linewidth': 1.0,
        'grid.linestyle': '-',
        'axes.edgecolor': '#cccccc',
    })

def smooth(data, window=50):
    """Light smoothing to remove high-freq noise while preserving trends."""
    if len(data) < window:
        return data
    return uniform_filter1d(data, size=window)

def load_all_trials():
    """Load all comprehensive_report_trial_N.csv files found in DATA_DIR."""
    files = sorted(glob.glob(os.path.join(DATA_DIR, 'comprehensive_report_trial_*.csv')))
    trials = {}
    for f in files:
        basename = os.path.basename(f)
        # Extract trial number from filename
        num = basename.replace('comprehensive_report_trial_', '').replace('.csv', '')
        try:
            n = int(num)
            df = pd.read_csv(f)
            # Downsample to ~3000 points max for clean plotting
            if len(df) > 3000:
                step = len(df) // 3000
                df = df.iloc[::step].reset_index(drop=True)
            trials[n] = df
            print(f"  ✅ Loaded Trial {n}: {len(df)} samples from {basename}")
        except ValueError:
            continue
    return trials

def main():
    set_publication_style()

    trials = load_all_trials()
    if not trials:
        print("❌ No trial CSV files found. Run generate_comprehensive_report.py first.")
        return

    print(f"\n📊 Generating research-level graphs for {len(trials)} trial(s)...")

    # ── 1. APE Over Time (main localization accuracy graph) ─────────────────
    fig, ax = plt.subplots(figsize=(9, 5))

    for i, (trial_num, df) in enumerate(sorted(trials.items())):
        color = TRIAL_COLORS[i % len(TRIAL_COLORS)]
        t = df['Time (sec)'].values
        ape = df['APE (m)'].values
        ape_smooth = smooth(ape, window=80)

        ax.plot(t, ape_smooth, color=color, linewidth=1.4,
                label=f'Cartographer_SLAM_{trial_num:02d}')

    ax.set_title('APE w.r.t. translation part (m)\n(Cartographer LiDAR + IMU + Odometry)', pad=10)
    ax.set_xlabel('t (s)')
    ax.set_ylabel('APE (m)')
    ax.set_xlim(left=0)
    ax.set_ylim(bottom=0)
    ax.legend(loc='upper right', framealpha=0.95, edgecolor='gray')
    ax.yaxis.set_major_formatter(ticker.FormatStrFormatter('%.2f'))

    plt.tight_layout()
    out = os.path.join(DATA_DIR, 'paper_ape_trend.png')
    plt.savefig(out, bbox_inches='tight')
    plt.close()
    print("✅ Created: paper_ape_trend.png")

    # ── 2. Robot 2D Path + X/Y/Error Subplots (side by side like reference) ─
    fig = plt.figure(figsize=(14, 6))
    gs = fig.add_gridspec(3, 2, width_ratios=[1.1, 1.4], hspace=0.08, wspace=0.35)

    ax_map = fig.add_subplot(gs[:, 0])   # Left: 2D map view (all rows)
    ax_x   = fig.add_subplot(gs[0, 1])   # Right top: X over time
    ax_y   = fig.add_subplot(gs[1, 1], sharex=ax_x)   # Right mid: Y over time
    ax_err = fig.add_subplot(gs[2, 1], sharex=ax_x)   # Right bot: Error over time

    for i, (trial_num, df) in enumerate(sorted(trials.items())):
        color = TRIAL_COLORS[i % len(TRIAL_COLORS)]
        label = f'Trial {trial_num:02d}'
        t = df['Time (sec)'].values

        # 2D Map (Ground Truth in dark dashed, SLAM in color)
        if i == 0:
            ax_map.plot(df['Gazebo_Actual_X (m)'], df['Gazebo_Actual_Y (m)'],
                        color='#333333', linewidth=1.6, linestyle='--', label='Gazebo Actual', zorder=3)
        ax_map.plot(df['SLAM_Estimated_X (m)'], df['SLAM_Estimated_Y (m)'],
                    color=color, linewidth=1.2, alpha=0.85, label=label)

        # X trajectory
        if i == 0:
            ax_x.plot(t, smooth(df['Gazebo_Actual_X (m)'].values, 40), color='#333333', linewidth=1.6, linestyle='--', label='Gazebo Actual', zorder=3)
        ax_x.plot(t, smooth(df['SLAM_Estimated_X (m)'].values, 40), color=color, linewidth=1.2, label=label)

        # Y trajectory
        if i == 0:
            ax_y.plot(t, smooth(df['Gazebo_Actual_Y (m)'].values, 40), color='#333333', linewidth=1.6, linestyle='--', zorder=3)
        ax_y.plot(t, smooth(df['SLAM_Estimated_Y (m)'].values, 40), color=color, linewidth=1.2)

        # APE error
        ax_err.plot(t, smooth(df['APE (m)'].values, 80), color=color, linewidth=1.2)

    # Map formatting
    ax_map.set_title('Robot Path (2D Map View)')
    ax_map.set_xlabel('x (m)')
    ax_map.set_ylabel('y (m)')
    ax_map.set_aspect('equal')
    ax_map.legend(loc='best', fontsize=9, framealpha=0.9)

    # X subplot
    ax_x.set_ylabel('x (m)')
    ax_x.tick_params(labelbottom=False)

    # Y subplot
    ax_y.set_ylabel('y (m)')
    ax_y.tick_params(labelbottom=False)

    # Error subplot
    ax_err.set_ylabel('APE (m)')
    ax_err.set_xlabel('t (s)')
    ax_err.set_ylim(bottom=0)

    # Add shared legend for right column
    handles, labels = ax_x.get_legend_handles_labels()
    ax_x.legend(handles, labels, loc='upper right', fontsize=9, framealpha=0.9)

    plt.suptitle('SLAM Localization Analysis — Simulation (Cartographer)', y=1.01, fontsize=14, fontweight='bold')
    out = os.path.join(DATA_DIR, 'paper_slam_overview.png')
    plt.savefig(out, bbox_inches='tight')
    plt.close()
    print("✅ Created: paper_slam_overview.png")

    # ── 3. Metrics Summary Table Image ────────────────────────────────────────
    summary_csv = os.path.join(DATA_DIR, 'trials_summary.csv')
    if os.path.exists(summary_csv):
        df_sum = pd.read_csv(summary_csv)

        fig, ax = plt.subplots(figsize=(9, 1.5 + len(df_sum) * 0.65))
        ax.axis('off')

        col_labels = ['Trial', 'APE — Mean (m)', 'RMSE (m)', 'RPE (m/step)']
        table_data = [
            [f"Cartographer_SLAM_{int(r['Trial']):02d}",
             f"{r['APE (m)']:.4f}",
             f"{r['RMSE (m)']:.4f}",
             f"{r['RPE (m/step)']:.6f}"]
            for _, r in df_sum.iterrows()
        ]
        if len(df_sum) > 1:
            table_data.append([
                'Mean (all trials)',
                f"{df_sum['APE (m)'].mean():.4f}",
                f"{df_sum['RMSE (m)'].mean():.4f}",
                f"{df_sum['RPE (m/step)'].mean():.6f}",
            ])

        tbl = ax.table(cellText=table_data, colLabels=col_labels,
                       loc='center', cellLoc='center')
        tbl.auto_set_font_size(False)
        tbl.set_fontsize(12)
        tbl.scale(1.2, 2.0)

        for j in range(len(col_labels)):
            tbl[(0, j)].set_facecolor('#2c3e50')
            tbl[(0, j)].set_text_props(color='white', fontweight='bold')
        for i in range(1, len(table_data) + 1):
            bg = '#f0f4f8' if i % 2 == 0 else 'white'
            if i == len(table_data) and len(df_sum) > 1:
                bg = '#dff0d8'
            for j in range(len(col_labels)):
                tbl[(i, j)].set_facecolor(bg)

        ax.set_title('Table: SLAM Localization Error Metrics — Simulation',
                     fontsize=13, fontweight='bold', pad=20)
        plt.tight_layout()
        out = os.path.join(DATA_DIR, 'paper_metrics_table.png')
        plt.savefig(out, bbox_inches='tight')
        plt.close()
        print("✅ Created: paper_metrics_table.png")

    print("\nAll graphs generated successfully!")

if __name__ == '__main__':
    main()

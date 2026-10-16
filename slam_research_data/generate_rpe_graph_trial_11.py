import pandas as pd
import numpy as np
import matplotlib.pyplot as plt
import matplotlib.ticker as ticker
from scipy.ndimage import uniform_filter1d

# Publication styling
plt.rcParams.update({
    'font.family': 'DejaVu Serif',
    'font.size': 13,
    'axes.labelsize': 14,
    'axes.titlesize': 14,
    'legend.fontsize': 12,
    'xtick.labelsize': 12,
    'ytick.labelsize': 12,
    'lines.linewidth': 2.0,
    'figure.dpi': 300,
    'savefig.dpi': 300,
})

def main():
    # Load data
    df = pd.read_csv('/home/laveesh/pug2_ws/slam_research_data/comprehensive_report_trial_11.csv')
    t = df['Time (sec)'].values
    
    # We now look for RPE_1s (m) which we just added
    rpe = df['RPE_1s (m)'].values

    # Make the figure slightly wider (15 inches) so we can fit more labels comfortably
    fig, ax1 = plt.subplots(figsize=(15, 5))

    # Plot the point at t - 0.5 so it sits perfectly between the grid lines (like a bar between 7 and 8)
    markerline, stemlines, baseline = ax1.stem(
        t - 0.5, rpe, 
        linefmt='-', markerfmt='o', basefmt=' ', 
        label='RPE (1-Second Interval)'
    )
    plt.setp(markerline, color='#8e44ad', markersize=5)
    plt.setp(stemlines, color='#8e44ad', linewidth=1.5, alpha=0.5)

    ax1.set_xlabel('Time t (s)')
    ax1.set_ylabel('RPE (m)')
    
    # Start axis at 0
    ax1.set_xlim(left=0, right=t.max())
    
    # Set major ticks every 5 seconds (0, 5, 10, 15...)
    ax1.set_xticks(np.arange(0, t.max() + 1, 5))
    ax1.xaxis.set_minor_locator(ticker.MultipleLocator(1)) # Minor tick for EVERY single second
    
    # Just use normal numbers for the axis (0, 5, 10) so it perfectly matches the 'Time (sec)' column in the CSV!
    plt.xticks(rotation=0, fontsize=11)
    
    # Enable minor gridlines so it's easy to see every single 1-second column
    ax1.grid(which='major', linestyle='-', alpha=0.6)
    ax1.grid(which='minor', linestyle=':', alpha=0.4)
    
    # Set y limit slightly above the maximum value
    max_val = max(0.05, rpe.max() * 1.2)
    ax1.set_ylim(0, max_val)

    plt.title('Relative Pose Error (1-Second Interval) over Time — Simulation Trial 11')
    plt.legend(loc='upper right')
    plt.tight_layout()

    out_path = '/home/laveesh/pug2_ws/slam_research_data/paper_rpe_1s_interval_trial_11.png'
    plt.savefig(out_path, bbox_inches='tight')
    print(f"✅ Generated {out_path}")

if __name__ == '__main__':
    main()

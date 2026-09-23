#!/usr/bin/env python3
"""
Interactive LiDAR Obstacle Distance Viewer — SLAM Map Edition
=============================================================
- Background shows the LIVE SLAM map (exactly like RViz/Cartographer).
- Obstacle clusters are detected from the current LiDAR scan.
- Robot position is shown at the correct map location.
- CLICK any cluster to highlight it and print its exact distance.
- All distances are printed to terminal every second.
- ROTATE the entire map view using the slider or arrow keys.

Run Command:
    python3 lidar_obstacle_map.py

Controls:
    Slider       — Rotate the map view to match your room orientation
    Left/Right   — Fine-rotate by 1° with keyboard arrow keys
    R            — Reset rotation to 0°
    Click        — Select an obstacle and measure its distance
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
import math
import threading
import time
import numpy as np
import matplotlib
matplotlib.use('TkAgg')
import matplotlib.pyplot as plt
from matplotlib.widgets import Slider
try:
    from scipy.ndimage import rotate as scipy_rotate
    HAS_SCIPY = True
except ImportError:
    HAS_SCIPY = False

# ── Tuning Parameters ────────────────────────────────────────────────────────
CLUSTER_GAP_M    = 0.3   # Points closer than this belong to the same obstacle
MIN_CLUSTER_SIZE = 3     # Ignore tiny clusters (noise filter)
MAX_RANGE_M      = 10.0  # Ignore readings beyond this distance (m)
TERMINAL_HZ      = 1.0   # How often to print all data to terminal (times/sec)
# ─────────────────────────────────────────────────────────────────────────────


def rotate_points(pts_xy, angle_deg):
    """Rotate a list of (x,y) tuples by angle_deg around the origin."""
    a = math.radians(angle_deg)
    ca, sa = math.cos(a), math.sin(a)
    return [(x*ca - y*sa, x*sa + y*ca) for x, y in pts_xy]


def rotate_image(img, angle_deg):
    """Rotate a numpy RGBA image by angle_deg (counter-clockwise)."""
    if HAS_SCIPY:
        # scipy gives best quality and handles RGBA
        rotated = scipy_rotate(img, angle_deg, reshape=True,
                               cval=0, axes=(0, 1))
        return rotated
    else:
        # Fallback: only support 90° increments via numpy
        k = int(round(angle_deg / 90.0)) % 4
        return np.rot90(img, k)


class LidarSlamNode(Node):
    def __init__(self):
        super().__init__('lidar_slam_obstacle_map')

        self.map_img      = None
        self.map_info     = None
        self.map_extent   = None

        self.clusters     = []
        self.scan_pts_map = []

        self.robot_x      = 0.0
        self.robot_y      = 0.0
        self.robot_yaw    = 0.0
        self.robot_ready  = False

        self.lock = threading.Lock()

        self.tf_buffer   = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_subscription(OccupancyGrid, '/map',     self.map_cb,  10)
        self.create_subscription(LaserScan,     '/scan',     self.scan_cb, 10)
        self.create_subscription(LaserScan,     '/scan_raw', self.scan_cb, 10)
        self.create_timer(0.05, self.tf_cb)
        self.get_logger().info("Waiting for /map, /scan, and TF data...")

    def tf_cb(self):
        for frame in ('base_footprint', 'base_link'):
            try:
                t  = self.tf_buffer.lookup_transform('map', frame, rclpy.time.Time())
                q  = t.transform.rotation
                tx = t.transform.translation.x
                ty = t.transform.translation.y
                sy = 2*(q.w*q.z + q.x*q.y)
                cy = 1 - 2*(q.y*q.y + q.z*q.z)
                with self.lock:
                    self.robot_x    = tx
                    self.robot_y    = ty
                    self.robot_yaw  = math.atan2(sy, cy)
                    self.robot_ready = True
                break
            except Exception:
                continue

    def map_cb(self, msg: OccupancyGrid):
        w   = msg.info.width
        h   = msg.info.height
        res = msg.info.resolution
        ox  = msg.info.origin.position.x
        oy  = msg.info.origin.position.y

        raw = np.array(msg.data, dtype=np.int16).reshape(h, w)
        img = np.zeros((h, w, 4), dtype=np.uint8)
        img[raw == -1] = [48, 48, 48, 255]     # unknown  → dark grey
        img[raw == 0]  = [200, 210, 220, 255]  # free     → light grey
        img[raw >= 50] = [20,  20,  35,  255]  # occupied → near-black

        with self.lock:
            self.map_img    = img
            self.map_info   = msg.info
            self.map_extent = [ox, ox + w*res, oy, oy + h*res]

    def scan_cb(self, msg: LaserScan):
        with self.lock:
            if not self.robot_ready:
                return
            rx, ry, ryaw = self.robot_x, self.robot_y, self.robot_yaw

        pts = []
        for i, r in enumerate(msg.ranges):
            if math.isnan(r) or math.isinf(r):
                continue
            if r < msg.range_min or r > min(msg.range_max, MAX_RANGE_M):
                continue
            angle = msg.angle_min + i * msg.angle_increment + ryaw
            mx = rx + r * math.cos(angle)
            my = ry + r * math.sin(angle)
            pts.append((mx, my, r))

        clusters = self._cluster(pts)
        with self.lock:
            self.scan_pts_map = pts
            self.clusters     = clusters

    def _cluster(self, pts):
        if not pts:
            return []
        groups, cur = [], [pts[0]]
        for p in pts[1:]:
            if math.hypot(p[0]-cur[-1][0], p[1]-cur[-1][1]) < CLUSTER_GAP_M:
                cur.append(p)
            else:
                groups.append(cur)
                cur = [p]
        groups.append(cur)
        out = []
        for g in groups:
            if len(g) < MIN_CLUSTER_SIZE:
                continue
            cx   = sum(p[0] for p in g) / len(g)
            cy   = sum(p[1] for p in g) / len(g)
            dist = min(p[2] for p in g)
            out.append({"points": g, "centroid": (cx, cy), "dist": dist})
        return out


# ─────────────────────────────────────────────────────────────────────────────
class ObstacleViewer:
    COLORS = [
        '#FF6B6B', '#4ECDC4', '#FFE66D', '#A8E6CF',
        '#FF8B94', '#B5EAD7', '#C7CEEA', '#FFDAC1',
        '#E2F0CB', '#F8B500',
    ]

    def __init__(self, node: LidarSlamNode):
        self.node             = node
        self.selected_idx     = None
        self._last_terminal_t = 0.0
        self.rotation_deg     = 0.0   # current view rotation

        # ── Figure layout: main axes + slider row ─────────────────────────────
        self.fig = plt.figure(figsize=(9, 10), facecolor='#1A1A2E')
        self.fig.canvas.manager.set_window_title(
            'LiDAR Obstacle Distance Map — SLAM View')

        # Main map axes
        self.ax = self.fig.add_axes([0.08, 0.15, 0.88, 0.80])
        self.ax.set_facecolor('#303040')
        self.ax.set_aspect('equal')
        self.ax.tick_params(colors='#E0E0E0')
        for sp in self.ax.spines.values():
            sp.set_edgecolor('#0F3460')
        self.ax.set_xlabel('X (m) — World Frame', color='#E0E0E0', fontsize=10)
        self.ax.set_ylabel('Y (m) — World Frame', color='#E0E0E0', fontsize=10)
        self.ax.set_title(
            'LiDAR Obstacle Map  |  Click obstacle to measure  |  ← → keys or slider to rotate',
            color='#E0E0E0', fontsize=11, fontweight='bold', pad=8)

        # ── Rotation slider ────────────────────────────────────────────────────
        ax_slider = self.fig.add_axes(
            [0.12, 0.05, 0.76, 0.03], facecolor='#0F3460')
        self.slider = Slider(
            ax_slider, 'Rotation°', 0, 360,
            valinit=0, valstep=1,
            color='#4ECDC4')
        self.slider.label.set_color('#E0E0E0')
        self.slider.valtext.set_color('#FFE66D')
        self.slider.on_changed(self._on_slider)

        # ── Info bar ──────────────────────────────────────────────────────────
        self.info_text = self.fig.text(
            0.5, 0.005,
            'Waiting for SLAM map...  (make sure Cartographer is running)',
            ha='center', va='bottom', color='#FFE66D',
            fontsize=10, fontweight='bold',
            bbox=dict(boxstyle='round,pad=0.3', fc='#0F3460', ec='#FFE66D', lw=1.5))

        # Static artists
        self._map_imshow = None
        self._robot_marker, = self.ax.plot(
            [], [], marker='D', color='#00D4FF', markersize=13, zorder=10)
        self._robot_label = self.ax.annotate(
            'ROBOT', (0, 0),
            textcoords='offset points', xytext=(10, 10),
            color='#00D4FF', fontsize=9, fontweight='bold', zorder=11)

        # Dynamic artist containers
        self._scan_scatter = None
        self._cl_scatters  = []
        self._cl_annots    = []
        self._cl_lines     = []

        # ── Keyboard handler ──────────────────────────────────────────────────
        self.fig.canvas.mpl_connect('key_press_event', self._on_key)
        self.fig.canvas.mpl_connect('button_press_event', self.on_click)

        # Animation timer
        self._timer = self.fig.canvas.new_timer(interval=200)
        self._timer.add_callback(self.update_plot)
        self._timer.start()

        # Cache last raw map for rotation
        self._last_raw_map = None
        self._last_map_extent = None

    # ── Slider/key handlers ───────────────────────────────────────────────────
    def _on_slider(self, val):
        self.rotation_deg = float(val)

    def _on_key(self, event):
        if event.key == 'right':
            self.rotation_deg = (self.rotation_deg + 1) % 360
            self.slider.set_val(self.rotation_deg)
        elif event.key == 'left':
            self.rotation_deg = (self.rotation_deg - 1) % 360
            self.slider.set_val(self.rotation_deg)
        elif event.key == 'r':
            self.rotation_deg = 0
            self.slider.set_val(0)

    # ── Coordinate rotation helper ────────────────────────────────────────────
    def _rot(self, x, y):
        """Rotate a single point by self.rotation_deg."""
        a  = math.radians(self.rotation_deg)
        ca = math.cos(a)
        sa = math.sin(a)
        return x*ca - y*sa, x*sa + y*ca

    # ── Main redraw ───────────────────────────────────────────────────────────
    def update_plot(self):
        with self.node.lock:
            raw_img    = self.node.map_img
            map_extent = self.node.map_extent
            pts        = list(self.node.scan_pts_map)
            clusters   = list(self.node.clusters)
            rx, ry     = self.node.robot_x, self.node.robot_y
            rdy        = self.node.robot_ready

        ang = self.rotation_deg

        # ── SLAM map background ───────────────────────────────────────────────
        if raw_img is not None and map_extent is not None:
            if ang == 0:
                disp_img    = raw_img
                disp_extent = map_extent
            else:
                disp_img = rotate_image(raw_img, ang)
                # Compute rotated extent from rotated image size
                h, w  = disp_img.shape[:2]
                res   = self.node.map_info.resolution
                ox    = map_extent[0]
                oy    = map_extent[2]
                cx_m  = ox + (raw_img.shape[1] * res) / 2
                cy_m  = oy + (raw_img.shape[0] * res) / 2
                disp_extent = [
                    cx_m - w*res/2, cx_m + w*res/2,
                    cy_m - h*res/2, cy_m + h*res/2,
                ]

            if self._map_imshow is None:
                self._map_imshow = self.ax.imshow(
                    disp_img, origin='lower',
                    extent=disp_extent, zorder=1,
                    interpolation='nearest')
            else:
                self._map_imshow.set_data(disp_img)
                self._map_imshow.set_extent(disp_extent)

            self.ax.set_xlim(disp_extent[0], disp_extent[1])
            self.ax.set_ylim(disp_extent[2], disp_extent[3])

        # ── Robot marker ──────────────────────────────────────────────────────
        if rdy:
            rrx, rry = self._rot(rx, ry)
            self._robot_marker.set_data([rrx], [rry])
            self._robot_label.set_position((rrx, rry))
        else:
            rrx, rry = 0.0, 0.0

        # ── Remove old dynamic artists ────────────────────────────────────────
        if self._scan_scatter is not None:
            self._scan_scatter.remove()
            self._scan_scatter = None
        for sc in self._cl_scatters:
            sc.remove()
        self._cl_scatters.clear()
        for a in self._cl_annots:
            a.remove()
        self._cl_annots.clear()
        for ln in self._cl_lines:
            ln.remove()
        self._cl_lines.clear()

        # ── Full scan overlay (rotated) ───────────────────────────────────────
        if pts:
            rpts = [self._rot(p[0], p[1]) for p in pts]
            xs = [p[0] for p in rpts]
            ys = [p[1] for p in rpts]
            self._scan_scatter = self.ax.scatter(
                xs, ys, s=5, color='#FF3333', alpha=0.6, zorder=3)

        # ── Obstacle clusters (rotated) ───────────────────────────────────────
        for idx, cl in enumerate(clusters):
            color    = self.COLORS[idx % len(self.COLORS)]
            cpts     = cl['points']
            rcpts    = [self._rot(p[0], p[1]) for p in cpts]
            xs       = [p[0] for p in rcpts]
            ys       = [p[1] for p in rcpts]
            cx, cy   = cl['centroid']
            rcx, rcy = self._rot(cx, cy)
            dist     = cl['dist']
            is_sel   = (idx == self.selected_idx)

            sc = self.ax.scatter(
                xs, ys,
                s=55 if is_sel else 25,
                color=color,
                alpha=1.0 if is_sel else 0.9,
                edgecolors='white' if is_sel else 'none',
                linewidths=1.5, zorder=5)
            self._cl_scatters.append(sc)

            ann = self.ax.annotate(
                f'OBS-{idx+1}\n{dist:.2f} m', (rcx, rcy),
                textcoords='offset points', xytext=(6, 6),
                color=color, fontsize=8.5, fontweight='bold', zorder=7,
                bbox=dict(boxstyle='round,pad=0.3', fc='#1A1A2E',
                          ec=color, lw=1.2, alpha=0.92))
            self._cl_annots.append(ann)

            lc = '#FFFFFF' if is_sel else color
            lw = 1.8      if is_sel else 0.8
            ln, = self.ax.plot([rrx, rcx], [rry, rcy],
                                color=lc, lw=lw, ls='--', alpha=0.7, zorder=4)
            self._cl_lines.append(ln)

        # ── Info bar ──────────────────────────────────────────────────────────
        if self.selected_idx is not None and self.selected_idx < len(clusters):
            cl   = clusters[self.selected_idx]
            cx, cy = cl['centroid']
            self.info_text.set_text(
                f'▶  OBS-{self.selected_idx+1}  |  Distance: {cl["dist"]:.3f} m  |  '
                f'Centroid: ({cx:.2f}, {cy:.2f}) m  |  View rotated: {ang:.0f}°')
            self.info_text.get_bbox_patch().set_edgecolor('#00FF88')
        elif clusters:
            self.info_text.set_text(
                f'Click an obstacle to measure its distance  |  '
                f'View rotated: {ang:.0f}°  |  ← → keys to rotate  |  R to reset')
            self.info_text.get_bbox_patch().set_edgecolor('#FFE66D')
        else:
            self.info_text.set_text(
                'Waiting for SLAM map...  (make sure Cartographer is running)')
            self.info_text.get_bbox_patch().set_edgecolor('#FF6B6B')

        # ── Terminal print ─────────────────────────────────────────────────────
        now = time.time()
        if clusters and (now - self._last_terminal_t) >= (1.0 / TERMINAL_HZ):
            self._last_terminal_t = now
            print(f"\n{'─'*58}")
            print(f"  LiDAR Obstacle Report  |  {len(clusters)} obstacle(s)  "
                  f"|  View rotation: {ang:.0f}°")
            if rdy:
                print(f"  Robot Position: ({rx:+.3f}, {ry:+.3f}) m")
            print(f"{'─'*58}")
            for idx, cl in enumerate(clusters):
                cx, cy = cl['centroid']
                sel = ' ◀ SELECTED' if idx == self.selected_idx else ''
                print(f"  OBS-{idx+1:02d}  |  Distance: {cl['dist']:.3f} m  "
                      f"|  Centroid: ({cx:+.2f}, {cy:+.2f}) m{sel}")
            print(f"{'─'*58}")

        self.fig.canvas.draw_idle()

    # ── Click handler ─────────────────────────────────────────────────────────
    def on_click(self, event):
        if event.inaxes != self.ax:
            return
        mx, my = event.xdata, event.ydata
        if mx is None or my is None:
            return

        with self.node.lock:
            clusters = list(self.node.clusters)

        if not clusters:
            return

        best_idx, best_d = None, float('inf')
        for idx, cl in enumerate(clusters):
            # Compare click position against rotated centroid
            cx, cy   = cl['centroid']
            rcx, rcy = self._rot(cx, cy)
            d = math.hypot(mx-rcx, my-rcy)
            if d < best_d:
                best_d, best_idx = d, idx

        if best_d < 0.6:
            self.selected_idx = best_idx
            cl = clusters[best_idx]
            print(f"\n✅  CLICKED  OBS-{best_idx+1}  |  "
                  f"Closest distance: {cl['dist']:.3f} m  |  "
                  f"Centroid: ({cl['centroid'][0]:+.2f}, {cl['centroid'][1]:+.2f}) m")
        else:
            self.selected_idx = None


# ─────────────────────────────────────────────────────────────────────────────
def main():
    rclpy.init()
    node   = LidarSlamNode()
    viewer = ObstacleViewer(node)

    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    print("=" * 58)
    print("  LiDAR Obstacle Distance Map — SLAM View")
    print("=" * 58)
    print("  • Background = live SLAM map from Cartographer.")
    print("  • Red dots   = current LiDAR scan (map frame).")
    print("  • Coloured clusters = detected obstacles + distance.")
    print("  • SLIDER below map  → rotate the entire view.")
    print("  • LEFT / RIGHT keys → fine-rotate by 1° steps.")
    print("  • R key             → reset rotation to 0°.")
    print("  • Click any cluster → print exact distance.")
    print("  • All distances printed to terminal every second.")
    print("=" * 58)
    if not HAS_SCIPY:
        print("  ⚠  scipy not found — image rotation limited to 90° steps.")
        print("     Install with: pip3 install scipy")
    print("=" * 58)

    plt.tight_layout(rect=[0, 0.10, 1, 1])
    plt.show()

    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

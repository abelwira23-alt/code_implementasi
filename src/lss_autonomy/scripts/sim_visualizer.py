#!/usr/bin/env python3
"""
sim_visualizer.py — Real-time visualizer mirip MATLAB figure.
"""
import rospy
import numpy as np
import json
import matplotlib
matplotlib.use('TkAgg')
import matplotlib.pyplot as plt
import matplotlib.patches as mpatches
from matplotlib.animation import FuncAnimation
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Float64, String, Bool

# ---- State ----
boat_x, boat_y, boat_yaw = None, None, 0.0
path_x, path_y           = [], []
wp_x,   wp_y             = [], []   # waypoints mentah dari /waypoints/raw
astar_x, astar_y         = [], []
traj_x, traj_y           = [], []
dyn1_x, dyn1_y           = None, None
dyn2_x, dyn2_y           = None, None
static_obstacles         = []
mode_str   = 'waiting'
w_avo      = 0.0
obs_status = False
t_start    = None

WP_RADIUS  = 2.0   # radius threshold waypoint (meter)
SAFE_AUG   = 1.5   # safety augmentation IFDS (meter) — harus sama dengan safeAug di global_planner

def cb_path(msg):
    global path_x, path_y
    path_x = [p.pose.position.x for p in msg.poses]
    path_y = [p.pose.position.y for p in msg.poses]

def cb_wp_raw(msg):
    global wp_x, wp_y
    wp_x = [p.pose.position.x for p in msg.poses]
    wp_y = [p.pose.position.y for p in msg.poses]

def cb_astar(msg):
    global astar_x, astar_y
    astar_x = [p.pose.position.x for p in msg.poses]
    astar_y = [p.pose.position.y for p in msg.poses]

def cb_pose(msg):
    global boat_x, boat_y, traj_x, traj_y, t_start
    boat_x = msg.pose.position.x
    boat_y = msg.pose.position.y
    traj_x.append(boat_x)
    traj_y.append(boat_y)
    if t_start is None:
        t_start = rospy.Time.now().to_sec()

def cb_yaw(msg):   global boat_yaw;  boat_yaw  = msg.data
def cb_dyn1(msg):  global dyn1_x, dyn1_y; dyn1_x = msg.pose.position.x; dyn1_y = msg.pose.position.y
def cb_dyn2(msg):  global dyn2_x, dyn2_y; dyn2_x = msg.pose.position.x; dyn2_y = msg.pose.position.y
def cb_mode(msg):  global mode_str;  mode_str  = msg.data
def cb_w(msg):     global w_avo;     w_avo     = msg.data
def cb_obs(msg):   global obs_status; obs_status = msg.data

def cb_static_obs(msg):
    global static_obstacles
    try:
        static_obstacles = json.loads(msg.data)
    except Exception:
        pass

rospy.init_node('sim_visualizer', anonymous=True)
rospy.Subscriber('/waypoints/mission_1/in',          Path,        cb_path)
rospy.Subscriber('/waypoints/raw',                   Path,        cb_wp_raw)
rospy.Subscriber('/waypoints/mission_1/astar_raw',   Path,        cb_astar)
rospy.Subscriber('/fake_boat/pose',                  PoseStamped, cb_pose)
rospy.Subscriber('/tf_simple/yaw',                   Float64,     cb_yaw)
rospy.Subscriber('/fake_boat/dyn_obs1',              PoseStamped, cb_dyn1)
rospy.Subscriber('/fake_boat/dyn_obs2',              PoseStamped, cb_dyn2)
rospy.Subscriber('/autonomy/mission_manager/mode',   String,      cb_mode)
rospy.Subscriber('/autonomy/mission_manager/w_avo',  Float64,     cb_w)
rospy.Subscriber('/autonomy/obstacle_status',        Bool,        cb_obs)
rospy.Subscriber('/static_obstacles/current',        String,      cb_static_obs)

fig, ax = plt.subplots(figsize=(11, 7))
fig.patch.set_facecolor('#0d1117')
plt.subplots_adjust(top=0.88, bottom=0.09, left=0.08, right=0.97)

def update(_):
    if rospy.is_shutdown():
        plt.close()
        return

    ax.clear()
    ax.set_facecolor('#0d1117')
    ax.tick_params(colors='#8b949e')
    ax.xaxis.label.set_color('#8b949e')
    ax.yaxis.label.set_color('#8b949e')
    for spine in ax.spines.values():
        spine.set_edgecolor('#30363d')
    ax.grid(True, color='#21262d', linewidth=0.8, linestyle='--')

    # ---- Raw A* path ----
    if astar_x:
        ax.plot(astar_x, astar_y, '--', color='#7c8cff', linewidth=1.2,
                alpha=0.6, label='A* raw', zorder=2)

    # ---- Path ----
    if path_x:
        ax.plot(path_x, path_y, '-', color='#3fb950', linewidth=2.0,
                label='Path', zorder=2)
        ax.plot(path_x[0],  path_y[0],  'o', color='#f0e68c',
                ms=10, zorder=5, label='Start')
        ax.plot(path_x[-1], path_y[-1], 'o', color='#ff6b6b',
                ms=10, zorder=5, label='Goal')

    # ---- Waypoints + radius 2m ----
    for i, (px, py) in enumerate(zip(wp_x, wp_y)):
        # Lingkaran radius threshold
        ax.add_patch(mpatches.Circle((px, py), WP_RADIUS,
                     color='#e3b341', alpha=0.12, zorder=3))
        ax.add_patch(mpatches.Circle((px, py), WP_RADIUS, fill=False,
                     edgecolor='#e3b341', linewidth=1.2,
                     linestyle='--', alpha=0.7, zorder=3))
        # Titik waypoint
        ax.plot(px, py, 'D', color='#e3b341', ms=7, zorder=6,
                label='Waypoints' if i == 0 else '_nolegend_')
        ax.annotate(f'WP{i+1}', (px, py), color='#e3b341', fontsize=8,
                    fontweight='bold', ha='center', va='bottom',
                    xytext=(0, 8), textcoords='offset points', zorder=7)

    # ---- Trajectory ----
    tx, ty = list(traj_x), list(traj_y)
    n = min(len(tx), len(ty))
    if n > 1:
        ax.plot(tx[:n], ty[:n], '-', color='#f0a500',
                linewidth=2.5, alpha=0.9, label='Trajectory', zorder=3)
        # Titik awal trajectory
        ax.plot(tx[0], ty[0], 'o', color='#f0a500', ms=6,
                zorder=4, label='_nolegend_')

    # ---- Static obstacles ----
    for i, obs in enumerate(static_obstacles):
        ox, oy, r = obs.get('x', 0), obs.get('y', 0), obs.get('r', 1.0)
        safe_r = r + SAFE_AUG

        # Zona aman IFDS (r + safeAug) — garis putus cyan
        ax.add_patch(mpatches.Circle((ox, oy), safe_r, fill=False,
                     edgecolor='#00bfff', linewidth=1.2,
                     linestyle='--', alpha=0.6, zorder=4,
                     label='Safe zone' if i == 0 else '_nolegend_'))

        # Obstacle itu sendiri (radius r)
        ax.add_patch(mpatches.Circle((ox, oy), r,
                     color='#da3633', alpha=0.35, zorder=4))
        ax.add_patch(mpatches.Circle((ox, oy), r, fill=False,
                     edgecolor='#da3633', linewidth=1.5, alpha=0.9, zorder=4))
        ax.plot(ox, oy, 's', color='#da3633', ms=6, zorder=5,
                label='Static obs' if i == 0 else '_nolegend_')
        ax.annotate(f'S{i+1}', (ox, oy), color='#ffa198', fontsize=7,
                    ha='center', va='bottom', xytext=(0, safe_r + 0.3),
                    textcoords='offset points', zorder=6)

    # ---- Dynamic obstacles ----
    for (ox, oy), label in [((dyn1_x, dyn1_y), 'Dyn obs 1'),
                              ((dyn2_x, dyn2_y), 'Dyn obs 2')]:
        if ox is not None:
            for r, a in [(2.5, 0.12), (1.5, 0.2), (0.5, 0.9)]:
                ax.add_patch(mpatches.Circle((ox, oy), r,
                             color='#ff6b35', alpha=a, zorder=4,
                             fill=(r == 0.5)))
                if r != 0.5:
                    ax.add_patch(mpatches.Circle((ox, oy), r, fill=False,
                                 edgecolor='#ff6b35', linewidth=1.2,
                                 alpha=a+0.1, zorder=4))
            ax.plot(ox, oy, 'o', color='#ff6b35', ms=5,
                    label=label, zorder=6)

    # ---- Kapal ----
    if boat_x is not None:
        arrow_len = 2.0
        dx = np.cos(boat_yaw) * arrow_len
        dy = np.sin(boat_yaw) * arrow_len
        boat_color = '#ff4444' if obs_status else '#58a6ff'
        ax.annotate('', xy=(boat_x + dx, boat_y + dy),
                    xytext=(boat_x - dx*0.3, boat_y - dy*0.3),
                    arrowprops=dict(arrowstyle='->', color=boat_color,
                                   lw=3.0), zorder=7)
        ax.plot(boat_x, boat_y, 's', color=boat_color, ms=8, zorder=8)

    # ---- Auto-zoom ----
    all_x = list(path_x) + ([boat_x] if boat_x else [])
    all_y = list(path_y) + ([boat_y] if boat_y else [])
    if all_x and all_y:
        pad = 6
        ax.set_xlim(min(all_x) - pad, max(all_x) + pad)
        ax.set_ylim(min(all_y) - pad, max(all_y) + pad)

    ax.set_xlabel('X [m]', fontsize=10)
    ax.set_ylabel('Y [m]', fontsize=10)
    ax.set_aspect('equal')

    leg = ax.legend(loc='upper right', fontsize=8.5,
                    facecolor='#161b22', edgecolor='#30363d', framealpha=0.9)
    plt.setp(leg.get_texts(), color='#c9d1d9')

    # ---- Status bar ----
    t_now = (rospy.Time.now().to_sec() - t_start) if t_start else 0.0
    mode_colors = {'gps': '#3fb950', 'blend': '#e3b341', 'vision': '#ff6b6b'}
    mc = mode_colors.get(mode_str, '#8b949e')
    title = (f"t = {t_now:.1f}s   |   mode = {mode_str.upper()}"
             f"   |   w_avo = {w_avo:.2f}"
             f"   |   obstacle = {'DETECTED' if obs_status else 'clear'}")
    fig.suptitle(title, color=mc, fontsize=12, fontweight='bold', y=0.96,
                 fontfamily='monospace')

from matplotlib.widgets import Button

# ---- Auto-zoom toggle ----
auto_zoom = True

def toggle_zoom(event):
    global auto_zoom
    auto_zoom = not auto_zoom
    btn_zoom.label.set_text('Auto-zoom: ON' if auto_zoom else 'Auto-zoom: OFF')

ax_btn = fig.add_axes([0.01, 0.01, 0.13, 0.04])
btn_zoom = Button(ax_btn, 'Auto-zoom: ON',
                  color='#21262d', hovercolor='#30363d')
btn_zoom.label.set_color('#c9d1d9')
btn_zoom.on_clicked(toggle_zoom)

# Patch update() agar auto-zoom bisa dimatikan
_orig_update = update
def update_with_zoom(_):
    _orig_update(_)
    if not auto_zoom:
        return  # biarkan user pan/zoom bebas

ani = FuncAnimation(fig, update_with_zoom, interval=100, cache_frame_data=False)

# Aktifkan navigation toolbar (zoom & pan via mouse)
fig.canvas.toolbar_visible = True
plt.rcParams['toolbar'] = 'toolbar2'

plt.show()

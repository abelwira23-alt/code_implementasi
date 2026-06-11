#!/usr/bin/env python3
"""
fake_pose.py — Simulator kapal 4-DOF untuk testing tanpa hardware.
Port dari MATLAB usv4dof() + PID surge/yaw/roll.

Interface (sama seperti versi lama):
  Subscribe: /autonomy/pathfollowing (Twist)
    linear.x  = desired speed (m/s)
    angular.z = heading error (rad)

  Publish:
    /tf_simple/pose  (Point)       — posisi XY lokal
    /tf_simple/yaw   (Float64)     — heading (rad)
    /fake_boat/pose  (PoseStamped) — untuk RViz
"""
import rospy
import numpy as np
import yaml
from geometry_msgs.msg import PoseStamped, Point
from std_msgs.msg import Float64, Bool
from geometry_msgs.msg import Twist
from sensor_msgs.msg import NavSatFix

# Koordinat referensi D8 ITS (sama dengan waypoint_loader.py)
_LAT_CENTER = ((-7.286040) + (-7.287745)) / 2
_LON_CENTER = ((112.794951) + (112.797922)) / 2
_LON_TO_M   = 113321
_LAT_TO_M   = 111000

def _gps_to_xy(lat, lon):
    return float(-_LON_TO_M * (_LON_CENTER - lon)), float(-_LAT_TO_M * (_LAT_CENTER - lat))

def _load_start_from_waypoints(filepath):
    """Baca waypoints.yaml, return (x0, y0, psi0) dari WP1 dan arah ke WP2."""
    try:
        with open(filepath, 'r') as f:
            data = yaml.safe_load(f)
        wps = data.get('waypoints', [])
        if len(wps) < 2:
            return None, None, None
        x0, y0 = _gps_to_xy(wps[0]['lat'], wps[0]['lon'])
        x1, y1 = _gps_to_xy(wps[1]['lat'], wps[1]['lon'])
        psi0 = float(np.arctan2(y1 - y0, x1 - x0))
        return x0, y0, psi0
    except Exception as e:
        rospy.logwarn(f'[FakeBoat] Gagal baca waypoints: {e}')
        return None, None, None


def wrap_to_pi(a):
    return np.arctan2(np.sin(a), np.cos(a))


def usv4dof(V, TX, TN, TK, psi, phi, P):
    """
    4-DOF USV dynamics.
    State V = [u, v, p, r] (surge, sway, roll-rate, yaw-rate)
    Returns (Vdot, eta_dot) di mana eta = [x, y, psi, phi].
    Port langsung dari MATLAB usv4dof().
    """
    u, v, p, r = V
    Fy    = 0.0
    delta = 0.02 * TN  # rudder angle proxy

    u_dot = (P['A1']*v*r + P['A2']*u + P['A3']*abs(u)*u +
             P['A4']*(abs(u)**2)*u + P['A18']*TX)

    v_dot = (-(1.0 / P['A1'])*u*r + P['A5']*v + P['A6']*abs(v)*v +
             P['A7']*(abs(v)**2)*v + P['A8']*abs(r)*v + P['A9']*abs(v)*r)

    r_dot = (-P['A10']*v*u + P['A11']*u*v + P['A12']*r + P['A13']*abs(r)*r +
             P['A14']*(abs(r)**2)*r + P['A15']*abs(r)*u + P['A16']*abs(u)*r +
             P['A17']*abs(u)*u + P['A20']*abs(r)*u + P['A21']*abs(u)*r +
             P['A22']*abs(u)*u + P['A19']*Fy + TN)

    p_dot = (-P['KpLin']*p - P['KpAbs']*abs(p)*p - P['KpCub']*(abs(p)**2)*p -
             P['Kphi']*np.sin(phi) + P['Kfy']*Fy + P['Kv']*v + P['Kr']*r +
             P['Kdelta']*delta + P['Kbias'] + TK)

    Vdot = np.array([u_dot, v_dot, p_dot, r_dot])

    # Rotation matrix body → world  (R dari MATLAB, eta = [x, y, psi, phi])
    cp = np.cos(phi)
    R = np.array([
        [np.cos(psi), -np.sin(psi)*cp, 0.0, 0.0],
        [np.sin(psi),  np.cos(psi)*cp, 0.0, 0.0],
        [0.0,          0.0,            0.0, cp  ],   # psi_dot = cos(phi)*r
        [0.0,          0.0,            1.0, 0.0 ],   # phi_dot = p
    ])
    eta_dot = R @ V  # [x_dot, y_dot, psi_dot, phi_dot]

    return Vdot, eta_dot


class FakeBoat:

    DT = 0.05  # 20 Hz — sama dengan dt MATLAB

    # Parameters dinamika USV LSS (dari MATLAB params)
    PARAMS = {
        # Surge
        'A1': 1.5066, 'A2': -0.7405, 'A3': 0.4219, 'A4': -0.1397, 'A18': 0.0178,
        # Sway
        'A5': -0.1464, 'A6': -3.1952, 'A7': 4.1189, 'A8': 0.0, 'A9': 0.0,
        # Yaw
        'A10': 0.0845, 'A11': 0.0561, 'A12': -1.0495, 'A13': 1.4038,
        'A14': -2.0764, 'A15': 0.0010, 'A16': 0.9671, 'A17': 0.0021,
        'A19': 0.0010,  'A20': 0.0,    'A21': 0.0,    'A22': 0.0,
        # Roll
        'KpLin': 0.0, 'KpAbs': 0.0, 'KpCub': 0.0, 'Kphi': 13.5523,
        'Kfy': -0.0175, 'Kv': -3.3096, 'Kr': -2.7576,
        'Kdelta': 0.1738, 'Kbias': -0.3631,
    }

    # PID gains (dari MATLAB gains)
    GAINS = {
        'Ku_p': 50.0,   'Ku_i': 2.0,  'Ku_d': 4.0,
        'Kpsi_p': 28.0, 'Kpsi_i': 2.5, 'Kpsi_d': 10.0,
        'Kphi_p': 6.0,  'Kphi_i': 0.5, 'Kphi_d': 3.0,
    }

    LIMS = {'TX': 200.0, 'TN': 80.0, 'TK': 60.0}

    # Detection radius untuk dynamic obstacles (m), identik MATLAB avo.detect_R
    DETECT_R = 2.5

    def __init__(self):
        rospy.init_node('fake_pose')

        self.pose_pub      = rospy.Publisher('/tf_simple/pose',  Point,       queue_size=1)
        self.yaw_pub       = rospy.Publisher('/tf_simple/yaw',   Float64,     queue_size=1)
        self.rviz_pose_pub = rospy.Publisher('/fake_boat/pose',  PoseStamped, queue_size=1)

        # Simulasi deteksi obstacle dinamis -> publish jarak+bearing (Point)
        # untuk Fuzzy DOA, identik dengan kontrak vision.py.
        self.obs_state_pub = rospy.Publisher('/detect/obstacle_state', Point, queue_size=1)

        # Publishers RViz untuk visualisasi obstacle dinamis
        self.dyn1_pub = rospy.Publisher('/fake_boat/dyn_obs1', PoseStamped, queue_size=1)
        self.dyn2_pub = rospy.Publisher('/fake_boat/dyn_obs2', PoseStamped, queue_size=1)

        rospy.Subscriber('/autonomy/pathfollowing', Twist, self._cmd_cb)

        # Otomatis nonaktif saat GPS fix tersedia (outdoor mode via MAVROS)
        self.gps_active = False
        rospy.Subscriber('/mavros/global_position/global', NavSatFix, self._gps_status_cb)

        # Posisi awal: otomatis dari waypoints.yaml, bisa di-override via ROS param
        wp_file = rospy.get_param('~waypoints_file', '')
        ax, ay, apsi = _load_start_from_waypoints(wp_file) if wp_file else (None, None, None)
        self.x   = rospy.get_param('~x0',   ax   if ax   is not None else -30.01)
        self.y   = rospy.get_param('~y0',   ay   if ay   is not None else -6.87)
        self.psi = rospy.get_param('~psi0', apsi if apsi is not None else -2.0793)
        self.phi = 0.0   # roll (rad)

        # ===== Dynamic obstacles (port MATLAB dyn1/dyn2) =====
        # Posisi default di sekitar jalur D8 ITS (local XY).
        # x statis, y bergerak seperti di MATLAB (dyn1 ke atas, dyn2 ke bawah).
        self.dyn_obs = [
            {
                'x':  rospy.get_param('~dyn1_x',  -42.0),
                'y0': rospy.get_param('~dyn1_y0', -23.0),
                'v':  rospy.get_param('~dyn1_v',   0.45),   # +y (atas)
                'R':  0.25,
            },
            {
                'x':  rospy.get_param('~dyn2_x',  -50.0),
                'y0': rospy.get_param('~dyn2_y0', -28.0),
                'v':  rospy.get_param('~dyn2_v',  -0.10),   # -y (bawah)
                'R':  0.25,
            },
        ]
        self.t_sim = 0.0   # waktu simulasi untuk posisi obstacle dinamis
        self.enable_dyn_obs = rospy.get_param('~enable_dyn_obs', True)

        # Body velocities [u, v, p, r]
        self.V = np.zeros(4)

        # Commands
        self.speed_cmd   = 0.0   # desired surge speed (m/s)
        self.heading_err = 0.0   # heading error (rad), dari mission_control

        # PID integrators
        self.eInt_u   = 0.0
        self.eInt_psi = 0.0
        self.eInt_phi = 0.0

        # Banking low-pass state
        self.phi_des_prev = 0.0

        # Feed-forward bias roll (dari MATLAB TK_ff_bias)
        self.TK_ff = -self.PARAMS['Kbias']

    def _gps_status_cb(self, msg):
        was_active = self.gps_active
        self.gps_active = (msg.status.status >= 0)
        if self.gps_active and not was_active:
            rospy.loginfo('[FakeBoat] GPS fix tersedia — fake_pose nonaktif, beralih ke boat_tf.')
        elif not self.gps_active and was_active:
            rospy.logwarn('[FakeBoat] GPS fix hilang — fake_pose aktif kembali.')

    def _cmd_cb(self, msg):
        self.speed_cmd   = msg.linear.x
        self.heading_err = msg.angular.z
        if self.speed_cmd == 0.0:
            self.eInt_u   = 0.0
            self.eInt_psi = 0.0

    def _compute_forces(self):
        """PID surge + yaw + roll → TX, TN, TK (port dari MATLAB main loop)."""
        u, v, p, r = self.V
        G = self.GAINS; L = self.LIMS

        # ---- Surge PID ----
        e_u = self.speed_cmd - u
        self.eInt_u = np.clip(self.eInt_u + e_u * self.DT, -40.0, 40.0)
        TX = G['Ku_p'] * e_u + G['Ku_i'] * self.eInt_u - G['Ku_d'] * u
        TX = float(np.clip(TX, -L['TX'], L['TX']))

        # ---- Yaw PID ----
        e_psi = self.heading_err
        self.eInt_psi = np.clip(self.eInt_psi + e_psi * self.DT, -10.0, 10.0)
        TN = G['Kpsi_p'] * e_psi + G['Kpsi_i'] * self.eInt_psi - G['Kpsi_d'] * r
        TN = float(np.clip(TN, -L['TN'], L['TN']))

        # ---- Banking: phi_des dari lateral acceleration (Fossen) ----
        U_eff  = max(0.3, float(np.hypot(u, v)))
        kappa  = 2.0 * np.sin(e_psi) / max(0.5, 1.5)   # 1.5 = Delta_base
        a_y    = (U_eff**2) * kappa
        phi_cmd = 0.9 * np.arctan(a_y / 9.81)
        phi_cmd = float(np.clip(phi_cmd, -np.radians(5.0), np.radians(5.0)))

        alpha_phi     = self.DT / (0.8 + self.DT)
        phi_des       = self.phi_des_prev + alpha_phi * (phi_cmd - self.phi_des_prev)
        self.phi_des_prev = phi_des

        e_phi = phi_des - self.phi
        self.eInt_phi = np.clip(self.eInt_phi + e_phi * self.DT, -5.0, 5.0)
        TK = (G['Kphi_p'] * e_phi + G['Kphi_i'] * self.eInt_phi -
              G['Kphi_d'] * p + self.TK_ff)
        TK = float(np.clip(TK, -L['TK'], L['TK']))

        return TX, TN, TK

    def _update_dyn_obstacles(self):
        """
        Update posisi obstacle dinamis + publish jarak (m) & bearing (rad)
        ke /detect/obstacle_state (Point). Konvensi bearing identik dengan
        kontrak vision.py: positif = obstacle di sisi kanan kamera.
        Saat tidak ada yang dekat, publish jarak besar (999.0) supaya
        Fuzzy DOA menganggap aman.
        """
        if not self.enable_dyn_obs:
            safe = Point(); safe.x = 999.0; safe.y = 0.0; safe.z = 0.0
            self.obs_state_pub.publish(safe)
            return

        min_dist     = np.inf
        target_beta  = 0.0

        for obs in self.dyn_obs:
            obs_y = obs['y0'] + obs['v'] * self.t_sim
            obs_x = obs['x']
            d     = np.hypot(self.x - obs_x, self.y - obs_y)

            # Publish posisi RViz
            ps = PoseStamped()
            ps.header.stamp    = rospy.Time.now()
            ps.header.frame_id = 'map'
            ps.pose.position.x = obs_x
            ps.pose.position.y = obs_y
            if obs is self.dyn_obs[0]:
                self.dyn1_pub.publish(ps)
            else:
                self.dyn2_pub.publish(ps)

            # Hanya laporkan obstacle yang masuk radius deteksi sim
            if d < self.DETECT_R + obs['R'] and d < min_dist:
                min_dist = d
                # Bearing world -> body frame
                alpha      = np.arctan2(obs_y - self.y, obs_x - self.x)
                alpha_body = np.arctan2(np.sin(alpha - self.psi),
                                         np.cos(alpha - self.psi))
                # Konvensi vision: positif = obstacle di kanan citra
                target_beta = -alpha_body

        if not np.isfinite(min_dist):
            self.obs_state_pub.publish(Point(x=999.0, y=0.0, z=0.0))
        else:
            self.obs_state_pub.publish(Point(x=float(min_dist), y=float(target_beta), z=0.0))

    def update(self):
        TX, TN, TK = self._compute_forces()
        Vdot, eta_dot = usv4dof(self.V, TX, TN, TK, self.psi, self.phi, self.PARAMS)

        self.V   = self.V + Vdot * self.DT
        self.x  += eta_dot[0] * self.DT
        self.y  += eta_dot[1] * self.DT
        self.psi = wrap_to_pi(self.psi + eta_dot[2] * self.DT)
        self.phi = wrap_to_pi(self.phi + eta_dot[3] * self.DT)
        self.t_sim += self.DT

        # Dynamic obstacle detection
        self._update_dyn_obstacles()

        # Jika GPS fix tersedia, boat_tf.py yang publish — fake_pose diam
        if self.gps_active:
            return

        # Publish pose (indoor / GPS tidak tersedia)
        pos = Point()
        pos.x = self.x; pos.y = self.y
        self.pose_pub.publish(pos)
        self.yaw_pub.publish(float(self.psi))

        rviz = PoseStamped()
        rviz.header.stamp    = rospy.Time.now()
        rviz.header.frame_id = 'map'
        rviz.pose.position.x = self.x
        rviz.pose.position.y = self.y
        self.rviz_pose_pub.publish(rviz)

    def run(self):
        rate = rospy.Rate(1.0 / self.DT)
        while not rospy.is_shutdown():
            self.update()
            rospy.loginfo_throttle(
                1.0,
                f"FakeBoat x={self.x:.2f} y={self.y:.2f} "
                f"yaw={np.degrees(self.psi):.1f}° roll={np.degrees(self.phi):.1f}° "
                f"u={self.V[0]:.2f} r={self.V[3]:.3f}")
            rate.sleep()


if __name__ == '__main__':
    boat = FakeBoat()
    boat.run()

#!/usr/bin/env python3
"""
global_planner.py
=================
IFDS-Yao (Interfered Fluid Dynamic System) global path planner.
Pendekatan modulasi aliran fluida dengan isopotensial halangan superelipsoidal.

Subscribe:
  /waypoints/raw              (Path)  - waypoint mentah dari waypoint_loader
Publish:
  /waypoints/mission_1/in     (Path)  - jalur padat hasil IFDS (resampled)
"""
import rospy
import numpy as np
import json
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String


# ===================================================================
#  IFDS-Yao CORE
# ===================================================================

def gamma_obs(P, obs, augR):
    """
    Persamaan isopotensial halangan superelipsoidal.
    obs = [cx, cy, r, p, q, a, b]
      a,b = setengah-sumbu; p,q = pangkat (1 = elips, >1 = lebih boxy)
    Gamma > 1 = di luar halangan, = 1 = di permukaan, < 1 = di dalam.
    """
    cx, cy = obs[0], obs[1]
    p, q   = obs[3], obs[4]
    a      = obs[5] + augR
    b      = obs[6] + augR
    G = ((P[0] - cx) / a) ** (2 * p) + ((P[1] - cy) / b) ** (2 * q)
    return G


def ifds_yao(start_xy, goal_xy, obstacles,
              rho=1.0, u0_mag=1.0, dT=0.05,
              maxIter=6000, goalTol=0.05, safeAug=0.7):
    """
    Compute fluid-modulated path dari start ke goal.
    rho      : pangkat decay modulasi (1.0 = standar Yao 2017)
    u0_mag   : magnitude vektor kecepatan referensi
    dT       : step integrasi
    safeAug  : augmentasi keamanan jari-jari halangan (m)
    """
    P = np.array(start_xy, dtype=float)
    G = np.array(goal_xy, dtype=float)
    path = [P.copy()]
    prev_dist = float('inf')
    stall = 0

    K = obstacles.shape[0]
    if K == 0:
        # Tidak ada halangan -> garis lurus
        return np.array([P, G])

    for it in range(maxIter):
        gvec = G - P
        dg   = np.linalg.norm(gvec)
        if dg < goalTol:
            path.append(G.copy())
            return np.array(path)

        # Vektor kecepatan referensi (menuju goal)
        u0   = u0_mag * gvec / (dg + 1e-9)
        Mbar = np.eye(2)
        Gamma_all = np.zeros(K)
        for k in range(K):
            Gamma_all[k] = gamma_obs(P, obstacles[k], safeAug)

        # Kalkulasi matriks modulasi per halangan
        for k in range(K):
            obs = obstacles[k]
            cx, cy   = obs[0], obs[1]
            p_sh, q_sh = obs[3], obs[4]
            a_sh = obs[5] + safeAug
            b_sh = obs[6] + safeAug

            # Bobot omega_k (weighted contribution per halangan)
            if K == 1:
                omega_k = 1.0
            else:
                prod_o = 1.0
                for i in range(K):
                    if i != k:
                        prod_o *= (Gamma_all[i] - 1.0)
                dw = (Gamma_all[k] - 1.0) + prod_o
                if abs(dw) < 1e-9:
                    dw = 1e-9
                omega_k = prod_o / dw

            # Normal vektor n_k = gradient dari gamma
            dx_n = (P[0] - cx) / a_sh
            dy_n = (P[1] - cy) / b_sh
            if abs(dx_n) < 1e-9:
                dx_n = np.sign(dx_n + 1e-12) * 1e-9
            if abs(dy_n) < 1e-9:
                dy_n = np.sign(dy_n + 1e-12) * 1e-9

            n_x = (2 * p_sh / a_sh) * np.sign(dx_n) * (abs(dx_n) ** (2 * p_sh - 1))
            n_y = (2 * q_sh / b_sh) * np.sign(dy_n) * (abs(dy_n) ** (2 * q_sh - 1))
            n_k = np.array([n_x, n_y])
            nTn = np.dot(n_k, n_k)
            if nTn < 1e-12:
                continue

            Gk  = max(Gamma_all[k], 1.0001)
            # Matriks modulasi M_k (eq. Yao 2017)
            M_k = np.eye(2) - (omega_k / ((Gk ** (1.0 / rho)) * nTn)) * np.outer(n_k, n_k)
            Mbar = np.dot(Mbar, M_k)

        # Vektor kecepatan termodulasi
        u_bar = np.dot(Mbar, u0)
        nu    = np.linalg.norm(u_bar)
        if nu < 1e-9:
            u_bar = (G - P) / (np.linalg.norm(G - P) + 1e-9)
        else:
            u_bar = u_bar / nu

        P_next = P + dT * u_bar
        curr_dist = np.linalg.norm(P_next - G)

        # Stall handling: kalau jarak tidak berubah, dorong langsung
        if abs(curr_dist - prev_dist) < 1e-4:
            stall += 1
            if stall > 100:
                dg2 = G - P
                if np.linalg.norm(dg2) > 0:
                    P_next = P + dT * 3 * dg2 / np.linalg.norm(dg2)
                stall = 0
        else:
            stall = 0

        prev_dist = curr_dist
        P = P_next.copy()
        path.append(P.copy())

    if np.linalg.norm(P - G) > goalTol:
        path.append(G.copy())
        rospy.logwarn('IFDS dipaksa ke goal (Max Iter tercapai).')

    return np.array(path)


# ===================================================================
#  RESAMPLING (uniform arc-length)
# ===================================================================

def cumulative_arc(P):
    if len(P) < 2:
        return np.array([0.0])
    return np.insert(np.cumsum(np.sqrt(np.sum(np.diff(P, axis=0)**2, axis=1))), 0, 0.0)


def resample_path(pIn, nPts):
    """Resample agar kerapatan titik seragam (sesuai MATLAB sim)."""
    cum = cumulative_arc(pIn)
    if cum[-1] < 1e-9:
        return pIn
    sN   = np.linspace(0, cum[-1], nPts)
    pOut = np.zeros((nPts, 2))
    for ii in range(nPts):
        idx_arr = np.where(cum <= sN[ii])[0]
        jj      = idx_arr[-1] if len(idx_arr) > 0 else 0
        jj      = max(0, min(len(pIn) - 2, jj))
        if cum[jj+1] - cum[jj] < 1e-9:
            pOut[ii, :] = pIn[jj, :]
        else:
            t = (sN[ii] - cum[jj]) / (cum[jj+1] - cum[jj])
            pOut[ii, :] = pIn[jj, :] + t * (pIn[jj+1, :] - pIn[jj, :])
    return pOut


# ===================================================================
#  ROS NODE
# ===================================================================

class GlobalPlannerNode:
    def __init__(self):
        rospy.init_node('global_planner_ifds', anonymous=False)

        # --- Parameter IFDS ---
        self.rho     = rospy.get_param('~rho',     3.5)
        self.u0_mag  = rospy.get_param('~u0_mag',  1.0)
        self.dT      = rospy.get_param('~dT',      0.05)
        self.maxIter = rospy.get_param('~maxIter', 6000)
        self.goalTol = rospy.get_param('~goalTol', 0.05)
        self.safeAug = rospy.get_param('~safeAug', 1.25)
        self.n_resample = rospy.get_param('~n_resample', 500)

        # --- Halangan statis: load dari config/static_obstacles.yaml ---
        # Format YAML (sederhana): list of {x, y, r} - bola lingkaran.
        # Otomatis di-convert ke format IFDS [cx, cy, r, p, q, a, b]
        # dengan p=q=1 dan a=b=r (circular).
        obs_param = rospy.get_param('~static_obstacles', [])
        if obs_param:
            self.obstacles_static = np.array([
                [float(o['x']), float(o['y']), float(o['r']),
                 1, 1, float(o['r']), float(o['r'])]
                for o in obs_param
            ])
            rospy.loginfo('[IFDS] Loaded %d static obstacles dari YAML.',
                          len(self.obstacles_static))
        else:
            self.obstacles_static = np.empty((0, 7))
            rospy.logwarn('[IFDS] Tidak ada static_obstacles di YAML. '
                          'IFDS akan menghasilkan garis lurus antar waypoint.')

        self.last_raw_path  = None   # simpan path terakhir untuk replan
        self.last_path_msg  = None   # simpan Path msg terakhir untuk heartbeat

        self.path_pub  = rospy.Publisher('/waypoints/mission_1/in', Path,   queue_size=1, latch=True)
        self.obs_relay = rospy.Publisher('/static_obstacles/current', String, queue_size=1, latch=True)
        rospy.Subscriber('/waypoints/raw', Path, self._raw_path_cb, queue_size=1)
        rospy.Subscriber('/static_obstacles/update', String, self._static_obs_cb, queue_size=1)

        # Heartbeat: republish path terakhir setiap 3 detik agar System Health tidak OFFLINE
        rospy.Timer(rospy.Duration(3.0), self._heartbeat_cb)
        rospy.loginfo('Global Planner IFDS-Yao siap (rho=%.2f, safeAug=%.2f).',
                      self.rho, self.safeAug)

    def _static_obs_cb(self, msg):
        try:
            obs_list = json.loads(msg.data)
            if obs_list:
                self.obstacles_static = np.array([
                    [float(o['x']), float(o['y']), float(o['r']),
                     1, 1, float(o['r']), float(o['r'])]
                    for o in obs_list
                ])
                rospy.loginfo('[IFDS] Update %d static obstacles dari Web UI.', len(obs_list))
            else:
                self.obstacles_static = np.empty((0, 7))
                rospy.loginfo('[IFDS] Static obstacles dikosongkan.')
            # Replan dengan obstacle baru jika sudah ada path
            if self.last_raw_path is not None:
                self._raw_path_cb(self.last_raw_path)
            # relay dengan latch agar sim_visualizer yang start belakangan tetap dapat data
            self.obs_relay.publish(msg)
        except Exception as e:
            rospy.logerr('[IFDS] Gagal parse static_obstacles: %s', e)

    def _raw_path_cb(self, msg):
        self.last_raw_path = msg
        if len(msg.poses) < 2:
            rospy.logwarn('Waypoint mentah < 2, abaikan komputasi IFDS.')
            return

        rospy.loginfo('Menerima rute kasar. Memulai komputasi IFDS-Yao...')

        # Ekstrak XY
        raw_pts = [[p.pose.position.x, p.pose.position.y] for p in msg.poses]

        # IFDS per segmen
        dense = []
        for idx in range(len(raw_pts) - 1):
            sub = ifds_yao(raw_pts[idx], raw_pts[idx + 1], self.obstacles_static,
                            self.rho, self.u0_mag, self.dT,
                            self.maxIter, self.goalTol, self.safeAug)
            if idx == 0:
                dense.extend(sub)
            else:
                dense.extend(sub[1:])

        dense_arr = np.array(dense)
        final = resample_path(dense_arr, max(self.n_resample, len(dense_arr)))

        # Publish ke mission_control
        out = Path()
        out.header.stamp    = rospy.Time.now()
        out.header.frame_id = 'map'
        for pt in final:
            ps = PoseStamped()
            ps.header.frame_id = 'map'
            ps.pose.position.x = pt[0]
            ps.pose.position.y = pt[1]
            ps.pose.position.z = 0.0
            out.poses.append(ps)
        self.last_path_msg = out
        self.path_pub.publish(out)
        rospy.loginfo('Jalur padat IFDS dipublish (total %d titik).', len(final))


    def _heartbeat_cb(self, event):
        if self.last_path_msg is not None:
            self.path_pub.publish(self.last_path_msg)


def main():
    try:
        GlobalPlannerNode()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""
mission_control.py
==================
Improved ILOS (Integral Line-of-Sight) + PID eksplisit untuk yaw.
Strategi arbitrasi: switch hard - kalau /autonomy/obstacle_status = True,
node ini diam dan OA (Fuzzy DOA) yang mengirim Twist.

Subscribe:
  /waypoints/mission_1/in               (Path)         - jalur padat dari IFDS
  /autonomy/mission_manager/state_cmd   (String)       - start/stop/restart
  /autonomy/obstacle_status             (Bool)         - take-over flag dari OA
  /autonomy/mission_manager/speed       (Float64)      - speed setpoint
  /tf_simple/pose                       (Point)        - posisi XY lokal
  /tf_simple/yaw                        (Float64)      - heading (rad)
  /mavros/global_position/raw/gps_vel   (TwistStamped) - SOG untuk governor

Publish:
  /autonomy/pathfollowing          (Twist)   - linear.x=speed, angular.z=yaw_cmd
  /autonomy/mission_manager/error  (Float64) - heading error (rad)
  /autonomy/mission_manager/cte    (Float64) - cross-track error (m)
  /autonomy/mission_manager/state  (String)  - 'running'/'stopped'
  /autonomy/mission_manager/mode   (String)  - 'gps'/'vision'
"""
import rospy
import math
import numpy as np
from nav_msgs.msg import Path
from geometry_msgs.msg import Twist, Point, TwistStamped
from std_msgs.msg import Float64, String, Bool, UInt32

_SPEED_GOV_KI = 0.6    # gain integral governor SOG (one-sided anti-overspeed)
_MIN_SPEED    = 0.10   # m/s floor saat governor aktif

_HALT_RUD_FRAC    = 0.95   # fraksi rudder max → dianggap saturasi
_HALT_SOG_THRESH  = 0.10   # m/s → di bawah ini kapal dianggap diam
_HALT_TARGET_VMIN = 0.20   # m/s → halt hanya aktif kalau speed setpoint ≥ ini
_HALT_TRIGGER_T   = 3.0    # detik stuck harus persisten sebelum halt
_HALT_GRACE_T     = 8.0    # detik awal misi — grace period, halt belum boleh aktif


def wrap_to_pi(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class ILOSController:
    """Improved ILOS + PID yaw eksplisit (port MATLAB)."""

    def __init__(self, dt):
        self.dt = dt
        self.path = None
        self.path_idx = 1
        self.current_pos = np.array([0.0, 0.0])
        self.current_yaw = 0.0
        self.waypoint_threshold = 2.0  # Threshold misi selesai di WP terakhir (m)

        # --- Distance-based path tracking ---
        # Lookahead/lookback dalam METER (bukan jumlah titik),
        # sehingga bekerja benar untuk jalur padat maupun jarang.
        self.path_lookahead_dist  = 3.5   # jarak target ILOS di depan kapal (m)
        self.path_lookback_dist   = 3.0   # jarak referensi arah di belakang kapal (m)

        # --- Parameter Waypoint Brake ---
        self.brake_start_dist     = 8.0   # mulai brake dalam 8m sebelum target
        self.brake_turn_thresh    = 20.0  # mulai brake jika belokan > 20°
        self.min_speed_scale      = 0.25  # kecepatan minimum saat belokan tajam (25%)
        self.brake_lookahead_dist = 8.0   # jarak maju untuk deteksi belokan (m)

        # --- Parameter ILOS ---
        self.kid          = 0.01
        self.kiimin       = 0.01
        self.z            = 0.20
        self.Dmin         = 3.0
        self.c            = 0.3
        self.k            = 0.90
        self.kappa        = 0.30
        self.intMax       = 1.5
        self.leak         = 0.999
        self.recovery_thresh = 0.50
        self.recovery_off    = 0.30
        self.recovery_boost  = 1.4
        self.dye_filt_tau    = 0.02

        # --- Parameter PID Yaw ---
        self.Kp_psi        = 1.50
        self.Ki_psi        = 0.03
        self.Kd_psi        = 0.15
        self.intMax_psi    = 0.5
        self.outMax_psi    = 0.8
        self.derFiltTau_psi = 0.02

        self.reset_states()

    def reset_states(self):
        self.path_idx = 1
        self.y_int = 0.0
        self.y_e_prev = 0.0
        self.Delta_y_e_filt = 0.0
        self.recovery_mode = False
        self.e_psi_int = 0.0
        self.e_psi_prev = 0.0
        self.e_psi_der_filt = 0.0

    def set_path(self, path_msg):
        new_path = [np.array([p.pose.position.x, p.pose.position.y])
                    for p in path_msg.poses]
        if not new_path:
            return

        # Saat path diperbarui mid-mission, lanjutkan dari titik terdekat
        # agar boat tidak disuruh balik ke awal path.
        if self.path and len(new_path) >= 2:
            dists = [np.linalg.norm(pt - self.current_pos) for pt in new_path]
            nearest = int(np.argmin(dists))
            self.path = new_path
            self.path_idx = max(1, min(nearest, len(new_path) - 1))
            # Reset hanya integral CTE; pertahankan yaw state agar tidak hunting
            self.y_int = 0.0
            self.y_e_prev = 0.0
            self.Delta_y_e_filt = 0.0
            self.recovery_mode = False
        else:
            self.path = new_path
            self.reset_states()

    def is_arrived_last_WP(self):
        if not self.path or len(self.path) < 2:
            return False
        if self.path_idx < len(self.path) - 1:
            return False
        return np.linalg.norm(self.path[-1] - self.current_pos) < self.waypoint_threshold

    def calculate_control(self, speed_target):
        if not self.path or len(self.path) < 2:
            return 0.0, 0.0, 0.0, 1.0

        # ── 0. Advance path_idx menggunakan proyeksi ──────────────────────────
        # Maju ketika kapal sudah >50% melewati segmen path[idx]→path[idx+1].
        # Ini DISTANCE-INDEPENDENT: bekerja benar untuk path sepadat apapun.
        while self.path_idx < len(self.path) - 1:
            seg    = self.path[self.path_idx + 1] - self.path[self.path_idx]
            to_cur = self.current_pos - self.path[self.path_idx]
            seg_sq = float(np.dot(seg, seg))
            if seg_sq < 1e-12:
                self.path_idx += 1
                continue
            if np.dot(to_cur, seg) / seg_sq >= 0.5:
                self.path_idx += 1
            else:
                break

        if self.is_arrived_last_WP():
            return 0.0, 0.0, 0.0, 1.0

        # ── 1. Pilih p2: titik path TERDEKAT yang >= lookahead_dist di depan ──
        p2 = self.path[-1]
        for i in range(self.path_idx, len(self.path)):
            if np.linalg.norm(self.path[i] - self.current_pos) >= self.path_lookahead_dist:
                p2 = self.path[i]
                break

        # ── 2. Pilih p1: titik path TERDEKAT yang >= lookback_dist di belakang ─
        p1 = self.path[0]
        for i in range(self.path_idx, -1, -1):
            if np.linalg.norm(self.path[i] - self.current_pos) >= self.path_lookback_dist:
                p1 = self.path[i]
                break

        # ── 3. Cross-track error ──────────────────────────────────────────────
        seg_vec = p2 - p1
        seg_len = np.linalg.norm(seg_vec)
        if seg_len < 1e-6:
            return 0.0, 0.0, 0.0, 1.0

        psi_path   = math.atan2(seg_vec[1], seg_vec[0])
        cross_prod = (seg_vec[0] * (self.current_pos[1] - p1[1]) -
                       seg_vec[1] * (self.current_pos[0] - p1[0]))
        y_e = cross_prod / seg_len

        # ── 4. ILOS — adaptive lookahead + integral ───────────────────────────
        Delta = self.Dmin + self.c * math.exp(-self.k * y_e**2)
        k_ip  = 1.0 / max(Delta, 0.1)
        k_ii  = self.kiimin + self.z * math.exp(-y_e**2)

        if not self.recovery_mode and abs(y_e) > self.recovery_thresh:
            self.recovery_mode = True
        elif self.recovery_mode and abs(y_e) < self.recovery_off:
            self.recovery_mode = False

        leak_adaptive = self.leak - 0.049 * (1 - math.exp(-y_e**2 / 4))
        int_gain      = self.recovery_boost if self.recovery_mode else 1.0

        U_speed = max(0.1, speed_target)
        denom   = math.sqrt(Delta**2 + (y_e + self.kappa * self.y_int)**2)

        self.y_int = leak_adaptive * self.y_int + int_gain * U_speed * y_e / max(denom, 1e-6) * self.dt
        self.y_int = max(-self.intMax, min(self.intMax, self.y_int))

        Delta_y_e_raw = y_e - self.y_e_prev
        a_dye = self.dt / (self.dye_filt_tau + self.dt)
        self.Delta_y_e_filt += a_dye * (Delta_y_e_raw - self.Delta_y_e_filt)
        self.y_e_prev = y_e

        psi_d_raw = wrap_to_pi(psi_path - math.atan(
            k_ip * y_e + k_ii * self.y_int + self.kid * self.Delta_y_e_filt))

        # ── 5. PID Yaw ────────────────────────────────────────────────────────
        e_psi = wrap_to_pi(psi_d_raw - self.current_yaw)

        self.e_psi_int += e_psi * self.dt
        self.e_psi_int  = max(-self.intMax_psi, min(self.intMax_psi, self.e_psi_int))

        e_psi_der_raw   = (e_psi - self.e_psi_prev) / self.dt
        a_d             = self.dt / (self.derFiltTau_psi + self.dt)
        self.e_psi_der_filt += a_d * (e_psi_der_raw - self.e_psi_der_filt)
        self.e_psi_prev = e_psi

        yaw_cmd = (self.Kp_psi * e_psi +
                   self.Ki_psi * self.e_psi_int +
                   self.Kd_psi * self.e_psi_der_filt)
        yaw_cmd = max(-self.outMax_psi, min(self.outMax_psi, yaw_cmd))

        # ── 6. Predictive brake: deteksi belokan tajam di depan ──────────────
        # Cari titik path sejauh brake_lookahead_dist di depan (dalam meter).
        wp_brake_scale = 1.0
        brake_ahead_idx = self.path_idx
        for i in range(self.path_idx, len(self.path)):
            if np.linalg.norm(self.path[i] - self.current_pos) >= self.brake_lookahead_dist:
                brake_ahead_idx = i
                break
        dist_to_p2 = np.linalg.norm(p2 - self.current_pos)
        if dist_to_p2 < self.brake_start_dist and brake_ahead_idx > self.path_idx:
            seg_to_p2    = p2 - self.current_pos
            seg_after_p2 = self.path[brake_ahead_idx] - p2
            norm_to      = np.linalg.norm(seg_to_p2)
            norm_after   = np.linalg.norm(seg_after_p2)
            if norm_to > 0.1 and norm_after > 0.1:
                cos_turn = np.dot(seg_to_p2, seg_after_p2) / (norm_to * norm_after)
                turn_deg = math.degrees(math.acos(np.clip(cos_turn, -1.0, 1.0)))
                if turn_deg > self.brake_turn_thresh:
                    ramp = (dist_to_p2 - self.waypoint_threshold) / \
                           max(self.brake_start_dist - self.waypoint_threshold, 0.1)
                    ramp = max(0.0, min(1.0, ramp))
                    turn_factor  = min(1.0, (turn_deg - self.brake_turn_thresh) / 70.0)
                    min_s        = max(self.min_speed_scale, 1.0 - turn_factor * 0.65)
                    wp_brake_scale = min_s + (1.0 - min_s) * ramp

        return yaw_cmd, y_e, e_psi, wp_brake_scale


class MissionManagerNode:
    def __init__(self):
        rospy.init_node('mission_manager_node', anonymous=False)

        self.dt = 1.0 / 20.0  # 20 Hz

        # --- State & controller (inisialisasi SEBELUM subscriber agar callback aman) ---
        self.is_started        = False
        self.obstacle_detected = False
        self.speed             = 0.0
        self.controller        = ILOSController(self.dt)

        # --- Waypoint index tracker (raw WP dari /waypoints/raw) ---
        self.raw_waypoints   = []
        self.current_wp_idx  = -1
        self.wp_reach_thresh = 3.0   # meter: dianggap WP tercapai

        # --- Speed governor (SOG anti-overspeed, one-sided) ---
        self.sog           = 0.0
        self._sog_last_t   = rospy.Time(0)
        self._spd_trim     = 0.0    # trim ∈ [-(v-min), 0] — hanya bisa kurangi speed
        self._closest_goal = float('inf')   # untuk deteksi overshoot

        # --- Safety-halt (stuck detection) ---
        self.rudder_rad       = 0.0
        self.halt_active      = False
        self._stuck_since     = None
        self._mission_start_t = rospy.Time(0)

        # --- Publishers ---
        self.pub_cmd     = rospy.Publisher('/autonomy/pathfollowing',              Twist,   queue_size=1)
        self.pub_err     = rospy.Publisher('/autonomy/mission_manager/error',      Float64, queue_size=1)
        self.pub_cte     = rospy.Publisher('/autonomy/mission_manager/cte',        Float64, queue_size=1)
        self.pub_state   = rospy.Publisher('/autonomy/mission_manager/state',      String,  queue_size=1)
        self.pub_mode    = rospy.Publisher('/autonomy/mission_manager/mode',       String,  queue_size=1)
        self.pub_wp_idx  = rospy.Publisher('/autonomy/mission_manager/waypoint_index', UInt32,  queue_size=1)
        self.pub_psi_des = rospy.Publisher('/autonomy/mission_manager/psi_des',   Float64, queue_size=1)

        # --- Subscribers (setelah state siap) ---
        rospy.Subscriber('/waypoints/raw',                       Path,         self._cb_raw_waypoints, queue_size=1)
        rospy.Subscriber('/waypoints/mission_1/in',              Path,         self._cb_path,    queue_size=10)
        rospy.Subscriber('/autonomy/mission_manager/state_cmd',  String,       self._cb_cmd,     queue_size=10)
        rospy.Subscriber('/autonomy/obstacle_status',            Bool,         self._cb_obstacle,queue_size=10)
        rospy.Subscriber('/autonomy/mission_manager/speed',      Float64,      self._cb_speed,   queue_size=10)
        rospy.Subscriber('/tf_simple/pose',                      Point,        self._cb_pose)
        rospy.Subscriber('/tf_simple/yaw',                       Float64,      self._cb_yaw)
        rospy.Subscriber('/mavros/global_position/raw/gps_vel',  TwistStamped, self._cb_gps_vel, queue_size=1)

        self.timer = rospy.Timer(rospy.Duration(self.dt), self._update)

    # ---- Callbacks ----
    def _cb_pose(self, msg):
        self.controller.current_pos = np.array([msg.x, msg.y])
    def _cb_yaw(self, msg):      self.controller.current_yaw = msg.data
    def _cb_speed(self, msg):    self.speed = msg.data
    def _cb_gps_vel(self, msg):
        self.sog = math.hypot(msg.twist.linear.x, msg.twist.linear.y)
        self._sog_last_t = rospy.Time.now()

    def _cb_obstacle(self, msg):
        self.obstacle_detected = msg.data
        if self.obstacle_detected:
            rospy.logwarn_throttle(2.0, 'Obstacle detected - switching to avoidance mode')

    def _cb_cmd(self, msg):
        cmd = msg.data.lower()
        if cmd == 'start':
            if not self.controller.path:
                rospy.logwarn('[MC] Start ditolak — path IFDS belum diterima. '
                              'Tunggu /waypoints/mission_1/in.')
                return
            if self.controller.is_arrived_last_WP():
                self.controller.reset_states()
            self._spd_trim        = 0.0
            self._closest_goal    = float('inf')
            self.halt_active      = False
            self._stuck_since     = None
            self._mission_start_t = rospy.Time.now()
            self.current_wp_idx   = 0 if self.raw_waypoints else -1
            self.is_started = True
        elif cmd == 'stop':
            self.is_started = False
            self.pub_cmd.publish(Twist())
        elif cmd == 'restart': self._restart()
        st = String(); st.data = 'running' if self.is_started else 'stopped'
        self.pub_state.publish(st)

    def _restart(self):
        self.controller.reset_states()
        self._spd_trim        = 0.0
        self._closest_goal    = float('inf')
        self.halt_active      = False
        self._stuck_since     = None
        self._mission_start_t = rospy.Time.now()
        self.current_wp_idx   = 0 if self.raw_waypoints else -1
        self.is_started = True
        rospy.loginfo('Mission restarted')

    def _check_safety_halt(self, fwd_cmd, yaw_cmd):
        """Stuck detection: rudder saturasi + kapal diam + seharusnya maju."""
        if self.halt_active:
            return True
        rudder_sat = abs(yaw_cmd) >= _HALT_RUD_FRAC * self.controller.outMax_psi
        boat_diam  = self.sog < _HALT_SOG_THRESH
        should_go  = fwd_cmd >= _HALT_TARGET_VMIN
        grace_ok   = (rospy.Time.now() - self._mission_start_t).to_sec() > _HALT_GRACE_T
        if rudder_sat and boat_diam and should_go and grace_ok:
            if self._stuck_since is None:
                self._stuck_since = rospy.Time.now()
            elif (rospy.Time.now() - self._stuck_since).to_sec() >= _HALT_TRIGGER_T:
                rospy.logwarn('[MC] Safety-halt aktif — stuck terdeteksi, motor stop.')
                self.halt_active = True
                self.is_started  = False
                self.pub_cmd.publish(Twist())
                return True
        else:
            self._stuck_since = None
        return False

    def _cb_raw_waypoints(self, msg):
        self.raw_waypoints = [
            np.array([p.pose.position.x, p.pose.position.y])
            for p in msg.poses
        ]
        if self.raw_waypoints and self.current_wp_idx < 0:
            self.current_wp_idx = 0
        rospy.loginfo('[MC] Raw WP diterima: %d titik', len(self.raw_waypoints))

    def _cb_path(self, msg):
        self.controller.set_path(msg)
        rospy.loginfo('Path received (%d titik)', len(msg.poses))

    # ---- Main loop ----
    def _update(self, event):
        if not self.is_started:
            return

        # Switch hard: kalau OA aktif, mission_control diam
        if self.obstacle_detected:
            mode = String(); mode.data = 'vision'
            self.pub_mode.publish(mode)
            return

        mode = String(); mode.data = 'gps'
        self.pub_mode.publish(mode)
        st = String(); st.data = 'running'
        self.pub_state.publish(st)

        if self.controller.is_arrived_last_WP():
            if self.is_started:
                rospy.loginfo('Mission Finished — semua waypoint tercapai.')
                self.is_started = False
                self.pub_cmd.publish(Twist())
            return

        # Advance waypoint index saat kapal sudah dekat WP aktif
        if self.raw_waypoints and 0 <= self.current_wp_idx < len(self.raw_waypoints):
            dist_wp = float(np.linalg.norm(
                self.raw_waypoints[self.current_wp_idx] - self.controller.current_pos))
            if dist_wp < self.wp_reach_thresh and self.current_wp_idx < len(self.raw_waypoints) - 1:
                rospy.loginfo('[MC] WP %d tercapai (dist=%.2fm), lanjut WP %d',
                              self.current_wp_idx, dist_wp, self.current_wp_idx + 1)
                self.current_wp_idx += 1
        self.pub_wp_idx.publish(UInt32(data=max(0, self.current_wp_idx)))

        yaw_cmd, y_e, e_psi, wp_brake_scale = self.controller.calculate_control(self.speed)

        # Desired heading untuk logging: psi_des = current_yaw + e_psi
        psi_des = wrap_to_pi(self.controller.current_yaw + e_psi)
        self.pub_psi_des.publish(Float64(data=math.degrees(psi_des)))

        # Brake heading error: kurangi speed saat heading error > 30°
        err_deg = abs(math.degrees(e_psi))
        err_scale = max(0.15, 1.0 - (err_deg - 30.0) / 100.0) if err_deg > 30.0 else 1.0
        v_des = self.speed * min(err_scale, wp_brake_scale)

        # Deteksi overshoot: kapal sempat dekat goal lalu menjauh (overspeed)
        if self.controller.path:
            d_goal = float(np.linalg.norm(
                self.controller.path[-1] - self.controller.current_pos))
            self._closest_goal = min(self._closest_goal, d_goal)
            if (self._closest_goal < self.controller.waypoint_threshold * 2.0
                    and d_goal > self._closest_goal + 1.5):
                rospy.loginfo('[MC] Overshoot terdeteksi — stop misi.')
                self.is_started = False
                self.pub_cmd.publish(Twist())
                return

        # Governor SOG anti-overspeed (one-sided integral)
        # Trim ∈ [-(v_des - _MIN_SPEED), 0] → hanya bisa pelan, tidak bisa runaway
        sog_fresh = (rospy.Time.now() - self._sog_last_t).to_sec() < 2.0
        if sog_fresh and v_des > _MIN_SPEED:
            self._spd_trim += _SPEED_GOV_KI * (v_des - self.sog) * self.dt
            self._spd_trim  = float(np.clip(self._spd_trim,
                                            -(v_des - _MIN_SPEED), 0.0))
            fwd_cmd = max(_MIN_SPEED, v_des + self._spd_trim)
        else:
            self._spd_trim = 0.0
            fwd_cmd = v_des

        self.rudder_rad = yaw_cmd
        if self._check_safety_halt(fwd_cmd, yaw_cmd):
            return

        twist = Twist()
        twist.linear.x  = fwd_cmd
        twist.angular.z = yaw_cmd
        self.pub_cmd.publish(twist)

        self.pub_err.publish(Float64(data=e_psi))
        self.pub_cte.publish(Float64(data=y_e))

        rospy.loginfo_throttle(2.0,
            '[MC] idx=%d/%d cte=%.2fm e_psi=%.0f° v_cmd=%.2f sog=%.2f trim=%.2f',
            self.controller.path_idx,
            len(self.controller.path) - 1 if self.controller.path else 0,
            y_e, math.degrees(e_psi), fwd_cmd, self.sog, self._spd_trim)


def main():
    try:
        MissionManagerNode()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass


if __name__ == '__main__':
    main()

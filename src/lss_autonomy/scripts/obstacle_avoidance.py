#!/usr/bin/env python3
"""
obstacle_avoidance.py
=====================
Fuzzy DOA (Decision Obstacle Avoidance) - Mamdani 3x3 rule base.
Mendukung dua mode operasi via ROS param ~sim_mode.

Mode hardware (sim_mode=false):
  Subscribe:
    /detect/object/bool             (Bool)    - True = ada objek dari kamera
    /robot/vision/raw_yaw           (Int32)   - arah kemudi PWM (1000-2000)
    /tf_simple/yaw                  (Float64) - heading kapal
    /autonomy/mission_manager/speed (Float64) - speed setpoint

Mode simulasi (sim_mode=true):
  Subscribe:
    /detect/obstacle_state          (Point)   - x=jarak(m), y=bearing(rad)
    /autonomy/mission_manager/speed (Float64) - speed setpoint

Publish (keduanya):
  /autonomy/pathfollowing           (Twist)   - take-over command saat obstacle
  /autonomy/obstacle_status         (Bool)    - sinyal take-over ke mission_control

Catatan hardware mode:
  Kamera tidak menyediakan jarak; diasumsikan ~hw_assumed_dist (default=d_near=3m)
  saat objek terdeteksi. Bearing diturunkan dari PWM: 1500=lurus, 2000=kanan, 1000=kiri.
"""
import rospy
import math
import numpy as np
from geometry_msgs.msg import Twist, Point
from std_msgs.msg import Bool, Float64, Int32


class FuzzyDOANode:
    def __init__(self):
        rospy.init_node('obstacle_avoidance_node', anonymous=False)

        self.sim_mode = rospy.get_param('~sim_mode', False)

        # --- Parameter Fuzzy DOA ---
        self.d_near          = rospy.get_param('~d_near',          3.0)
        self.d_med           = rospy.get_param('~d_med',           5.0)
        self.d_far           = rospy.get_param('~d_far',           8.0)
        self.beta_small      = math.radians(rospy.get_param('~beta_small_deg',  20))
        self.beta_med        = math.radians(rospy.get_param('~beta_med_deg',    60))
        self.beta_large      = math.radians(rospy.get_param('~beta_large_deg', 120))
        self.maxCorr         = math.radians(rospy.get_param('~max_corr_deg',    35))
        self.thresh_arb      = rospy.get_param('~thresh_arb',      0.05)
        # Jarak asumsi saat hardware mode (kamera tidak punya sensor jarak)
        self.hw_assumed_dist = rospy.get_param('~hw_assumed_dist', self.d_near)

        # --- State ---
        self.current_yaw     = 0.0
        self.target_speed    = 0.5
        self.obs_dist        = 999.0   # m  — inisialisasi "sangat jauh" = aman
        self.obs_beta        = 0.0    # rad — bearing obstacle relatif ke kapal
        self.persistent_side = 0      # +1=hindar kiri, -1=hindar kanan, 0=belum dipilih

        rospy.Subscriber('/autonomy/mission_manager/speed', Float64, self._speed_cb)

        if self.sim_mode:
            rospy.Subscriber('/detect/obstacle_state', Point, self._vision_state_cb)
            rospy.loginfo('[FUZZY DOA] Mode simulasi — subscribe /detect/obstacle_state.')
        else:
            rospy.Subscriber('/detect/object/bool',   Bool,    self._hw_obstacle_cb)
            rospy.Subscriber('/robot/vision/raw_yaw', Int32,   self._hw_yaw_cb)
            rospy.Subscriber('/tf_simple/yaw',        Float64, self._yaw_cb)
            rospy.loginfo('[FUZZY DOA] Mode hardware — subscribe /detect/object/bool.')

        self.cmd_pub    = rospy.Publisher('/autonomy/pathfollowing',   Twist, queue_size=1)
        self.status_pub = rospy.Publisher('/autonomy/obstacle_status', Bool,  queue_size=1)

        self.timer = rospy.Timer(rospy.Duration(1.0 / 15.0), self._control_loop)
        rospy.loginfo('Obstacle Avoidance (Fuzzy DOA) aktif @ 15 Hz.')

    # ---- Callback sim mode ----
    def _vision_state_cb(self, msg):
        # Point.x = jarak (m), Point.y = bearing (rad, positif=kanan)
        self.obs_dist = msg.x
        self.obs_beta = msg.y

    # ---- Callbacks hardware mode ----
    def _hw_obstacle_cb(self, msg):
        if msg.data:
            # Obstacle terdeteksi: asumsikan jarak hw_assumed_dist, bearing dari PWM
            self.obs_dist = self.hw_assumed_dist
        else:
            # Bersih: reset ke kondisi aman
            self.obs_dist = 999.0
            self.obs_beta = 0.0

    def _hw_yaw_cb(self, msg):
        # PWM → bearing obstacle: 1500=lurus, 2000=kanan(+), 1000=kiri(-)
        # Kamera mengarahkan steer ke arah obstacle, bukan menjauhinya
        normalized = (msg.data - 1500) / 500.0
        self.obs_beta = normalized * (math.pi / 2)

    def _yaw_cb(self, msg):
        self.current_yaw = msg.data

    # ---- Shared callback ----
    def _speed_cb(self, msg):
        self.target_speed = msg.data

    # ---- Fuzzy membership functions ----
    @staticmethod
    def _trimf(x, abc):
        """Triangular membership function."""
        a, b, c = abc
        if x <= a or x >= c: return 0.0
        elif x <= b:         return (x - a) / max(b - a, 1e-9)
        else:                return (c - x) / max(c - b, 1e-9)

    @staticmethod
    def _trapmf(x, abcd):
        """Trapezoidal membership function."""
        a, b, c, d = abcd
        if x <= a or x >= d: return 0.0
        elif x < b:          return (x - a) / max(b - a, 1e-9)
        elif x <= c:         return 1.0
        else:                return (d - x) / max(d - c, 1e-9)

    def _fuzzy_inference(self, d, beta):
        """
        Mamdani 3x3 rule base.
        Input : d (jarak, m), beta (bearing, rad)
        Output: evasion magnitude [0..1]

        Rule base (rows=jarak N/M/F, cols=sudut F/S/W):
          Near+Front=1.0  Near+Side=0.6  Near+Wide=0.3
          Med+Front =0.6  Med+Side =0.3  Med+Wide =0.0
          Far+Front =0.0  Far+Side =0.0  Far+Wide =0.0
        """
        beta_abs = abs(beta)

        # Fuzzifikasi jarak
        mu_dN = self._trapmf(d, [0,           0,           self.d_near, self.d_med])
        mu_dM = self._trimf (d, [self.d_near,  self.d_med,  self.d_far])
        mu_dF = self._trapmf(d, [self.d_med,   self.d_far,  1000,        1000])

        # Fuzzifikasi sudut bearing
        mu_bF = self._trapmf(beta_abs, [0,              0,              self.beta_small, self.beta_med])
        mu_bS = self._trimf (beta_abs, [self.beta_small, self.beta_med,  self.beta_large])
        mu_bW = self._trapmf(beta_abs, [self.beta_med,   self.beta_large, math.pi,        math.pi])

        rules = np.array([
            [1.0, 0.6, 0.3],
            [0.6, 0.3, 0.0],
            [0.0, 0.0, 0.0],
        ])
        mu_d = [mu_dN, mu_dM, mu_dF]
        mu_b = [mu_bF, mu_bS, mu_bW]

        # Defuzzifikasi weighted average
        num, den = 0.0, 0.0
        for i in range(3):
            for j in range(3):
                w = min(mu_d[i], mu_b[j])
                num += w * rules[i][j]
                den += w
        return max(0.0, min(1.0, num / den if den > 1e-9 else 0.0))

    # ---- Main loop ----
    def _control_loop(self, event):
        evasion_mag = self._fuzzy_inference(self.obs_dist, self.obs_beta)
        is_threat   = evasion_mag > self.thresh_arb

        self.status_pub.publish(Bool(data=is_threat))

        if is_threat:
            # Kunci arah hindar sejak pertama terdeteksi (anti-dithering)
            if self.persistent_side == 0:
                self.persistent_side = 1 if self.obs_beta < 0 else -1

            yaw_avoid_cmd = self.persistent_side * evasion_mag * self.maxCorr

            # Perlambat proporsional terhadap urgensi ancaman
            speed_scale = max(0.2, 1.0 - 0.8 * evasion_mag)
            fwd_cmd     = self.target_speed * speed_scale

            twist = Twist()
            twist.linear.x  = fwd_cmd
            twist.angular.z = yaw_avoid_cmd
            self.cmd_pub.publish(twist)

            rospy.logwarn_throttle(1.0,
                '[FUZZY DOA] Menghindar! mag=%.2f sudut=%.1f° speed=%.2f',
                evasion_mag, math.degrees(yaw_avoid_cmd), fwd_cmd)
        else:
            # Aman: bersihkan state agar siap untuk ancaman berikutnya
            self.persistent_side = 0
            if self.obs_dist > self.d_far:
                self.obs_dist = 999.0
                self.obs_beta = 0.0


if __name__ == '__main__':
    try:
        FuzzyDOANode()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass

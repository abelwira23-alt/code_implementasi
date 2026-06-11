#!/usr/bin/env python3
"""
differential_control.py
=======================
PWM bridge ke ESC + servo dengan:
  - LPF orde-1 (tau_t untuk thruster, tau_r untuk rudder)
  - Rate limiter (max accel + max servo rate)
  - Serial port persistent (open sekali, neutral signal saat shutdown)

Subscribe:
  /autonomy/pathfollowing (Twist) - linear.x = thrust pct (-1..1)
                                    angular.z = sudut kemudi (rad, ±max_delta)
"""
import rospy
import numpy as np
import serial
import struct
import time
from geometry_msgs.msg import Twist


class DifferentialControlNode:
    def __init__(self):
        rospy.init_node('differential_control_node', anonymous=False)

        # --- Serial port (buka sekali, persistent) ---
        port     = rospy.get_param('~serial_port', '/dev/ttyUSB0')
        baudrate = rospy.get_param('~baudrate',    115200)
        try:
            self.ser = serial.Serial(port, baudrate=baudrate, timeout=0.1)
            rospy.loginfo('Serial port %s @ %d baud terbuka.', port, baudrate)
            rospy.sleep(2.0)  # tunggu Arduino selesai boot setelah DTR reset
            self.ser.reset_input_buffer()
            self.ser.reset_output_buffer()
            rospy.loginfo('Serial port siap.')
        except serial.SerialException as e:
            rospy.logerr('Gagal buka serial port: %s', e)
            self.ser = None

        # --- Parameter dinamika aktuator ---
        self.dt    = 1.0 / 20.0           # 20 Hz loop
        self.tau_t = rospy.get_param('~tau_thruster', 0.5)  # detik
        self.tau_r = rospy.get_param('~tau_rudder',   0.3)  # detik

        # Batasan fisik
        self.max_delta       = np.radians(rospy.get_param('~max_delta_deg', 35))
        self.max_rate_thrust = rospy.get_param('~max_rate_thrust', 2.0)            # per detik
        self.max_rate_delta  = np.radians(rospy.get_param('~max_rate_delta_deg', 15))

        # --- State target & actual ---
        self.target_thrust = 0.0
        self.target_delta  = 0.0
        self.actual_thrust = 0.0
        self.actual_delta  = 0.0

        rospy.Subscriber('/autonomy/pathfollowing', Twist, self._twist_cb, queue_size=10)
        self.timer = rospy.Timer(rospy.Duration(self.dt), self._update_and_send)

    def _twist_cb(self, target):
        # Clamp target di sumber
        self.target_thrust = max(-1.0, min(1.0, target.linear.x))
        self.target_delta  = max(-self.max_delta, min(self.max_delta, target.angular.z))

    # ---- PWM mapping ----
    @staticmethod
    def _percent_to_pwm(thrust_percentage):
        clamp = lambda x: max(min(x, 2000), 1000)
        if abs(thrust_percentage) < 0.001:
            return 1500
        if thrust_percentage > 0:
            return clamp(int(1528 + (1832 - 1528) * thrust_percentage))
        else:
            return clamp(int(1472 + (1472 - 1100) * thrust_percentage))

    def _rad_to_pwm(self, rad):
        clamp = lambda x: max(min(x, 2000), 1000)
        # Skala dengan max_delta agar full PWM (1000..2000) saat di batas mekanis
        return clamp(1500 + int(-rad * 500 / self.max_delta))

    # ---- Main loop ----
    def _update_and_send(self, event):
        # 1. LPF orde-1 (dinamika aktuator)
        thrust_next = self.actual_thrust + (self.dt / self.tau_t) * (self.target_thrust - self.actual_thrust)
        delta_next  = self.actual_delta  + (self.dt / self.tau_r) * (self.target_delta  - self.actual_delta)

        # 2. Rate limiter (batas mekanis)
        rate_thrust       = np.clip((thrust_next - self.actual_thrust) / self.dt,
                                     -self.max_rate_thrust, self.max_rate_thrust)
        self.actual_thrust += rate_thrust * self.dt

        rate_delta         = np.clip((delta_next - self.actual_delta) / self.dt,
                                      -self.max_rate_delta, self.max_rate_delta)
        self.actual_delta += rate_delta * self.dt

        # 3. Konversi ke PWM
        pwm_speed = self._percent_to_pwm(self.actual_thrust)
        pwm_angle = self._rad_to_pwm(self.actual_delta)

        # 4. Kirim via serial persistent
        rospy.loginfo_throttle(1.0, '[CTRL] thrust=%.3f pwm_speed=%d pwm_angle=%d',
                               self.actual_thrust, pwm_speed, pwm_angle)
        if self.ser is not None and self.ser.is_open:
            try:
                packet = struct.pack('<3shh', b'its', pwm_speed, pwm_angle)
                self.ser.write(packet)
            except serial.SerialException as e:
                rospy.logerr_throttle(2.0, 'Serial write error: %s', e)

    def on_shutdown(self):
        """Kirim sinyal netral berulang lalu tutup port."""
        if hasattr(self, 'ser') and self.ser is not None and self.ser.is_open:
            try:
                neutral = struct.pack('<3shh', b'its', 1500, 1500)
                for _ in range(10):
                    self.ser.write(neutral)
                self.ser.flush()
                time.sleep(0.2)
                self.ser.close()
                rospy.loginfo('Serial port ditutup (neutral sent).')
            except Exception as e:
                rospy.logwarn('Shutdown serial error: %s', e)


def main():
    try:
        node = DifferentialControlNode()
        rospy.on_shutdown(node.on_shutdown)
        rospy.spin()
    except rospy.ROSInterruptException:
        pass


if __name__ == '__main__':
    main()

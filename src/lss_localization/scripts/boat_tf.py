#!/usr/bin/env python3

import rospy
import math
import tf2_ros
import geometry_msgs.msg
import numpy as np
from sensor_msgs.msg import NavSatFix
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64, Float64MultiArray
from geometry_msgs.msg import Point


class BoatLocalization:
    def __init__(self):
        rospy.init_node('boat_localization', anonymous=False)

        self.lat_top    = -7.286040
        self.long_top   = 112.794951
        self.lat_bottom = -7.287745
        self.long_bottom = 112.797922

        self.lat_center  = (self.lat_top  + self.lat_bottom) / 2
        self.long_center = (self.long_top + self.long_bottom) / 2

        self.LON_TO_METER = 113321
        self.LAT_TO_METER = 111000

        self.heading         = 0.0
        self.gps_fix_active  = False  # gate: hanya publish yaw saat GPS fix tersedia

        # Heading sanity check — anti-glitch dari interferensi motor
        self._last_heading_rad   = None
        self._last_heading_t     = None
        self._heading_reject_cnt = 0

        # EMA filter untuk GPS noise (alpha=0.3: 70% smooth, 30% raw)
        self.alpha_gps = 0.3
        self.filt_x    = None
        self.filt_y    = None

        self.pose_pub       = rospy.Publisher('/tf_simple/pose',  Point,            queue_size=10)
        self.yaw_pub        = rospy.Publisher('/tf_simple/yaw',   Float64,          queue_size=10)
        self.odom_pub       = rospy.Publisher('/asv/odom',        Odometry,         queue_size=10)
        self.map_corner_pub = rospy.Publisher('/map/corners',     Float64MultiArray, queue_size=10)

        self.br = tf2_ros.TransformBroadcaster()

        rospy.Subscriber('/mavros/global_position/global',      NavSatFix, self.gps_callback)
        rospy.Subscriber('/mavros/global_position/compass_hdg', Float64,   self.compass_callback)

        self.publish_map_corners()

    def publish_map_corners(self):
        msg = Float64MultiArray()
        msg.data = [self.lat_top, self.long_top, self.lat_bottom, self.long_bottom]
        self.map_corner_pub.publish(msg)

    def global_to_local(self, lat, lon):
        y = self.LON_TO_METER * (self.long_center - lon)
        x = self.LAT_TO_METER * (self.lat_center - lat)
        return -y, -x

    def get_quaternion(self, yaw):
        return [0.0, 0.0, np.sin(yaw / 2), np.cos(yaw / 2)]

    def compass_callback(self, msg):
        angle = msg.data - 90.0
        if -angle <= -180:
            angle = 360 - angle
        else:
            angle = -angle
        heading_new = angle * np.pi / 180

        # Tolak spike heading >90° dalam <300ms (interferensi motor di D8 ITS)
        now = rospy.Time.now()
        if self._last_heading_rad is not None and self._last_heading_t is not None:
            dt_h = (now - self._last_heading_t).to_sec()
            diff = abs(math.atan2(math.sin(heading_new - self._last_heading_rad),
                                  math.cos(heading_new - self._last_heading_rad)))
            if diff > math.pi / 2 and dt_h < 0.3:
                self._heading_reject_cnt += 1
                rospy.logwarn_throttle(1.0,
                    '[boat_tf] Heading spike %.0f° dalam %.0fms — ditolak (total %d)',
                    math.degrees(diff), dt_h * 1000, self._heading_reject_cnt)
                return

        self._last_heading_rad = heading_new
        self._last_heading_t   = now
        self.heading = heading_new
        if self.gps_fix_active:
            self.yaw_pub.publish(self.heading)

    def gps_callback(self, msg):
        if msg.status.status < 0:
            self.gps_fix_active = False
            rospy.logwarn_throttle(5, "GPS fix not available")
            return
        self.gps_fix_active = True
        if abs(msg.latitude) > 90 or abs(msg.longitude) > 180:
            rospy.logwarn_throttle(5, "Invalid GPS coordinates")
            return

        x, y = self.global_to_local(msg.latitude, msg.longitude)

        # EMA: halus noise GPS sebelum publish ke controller
        if self.filt_x is None:
            self.filt_x, self.filt_y = x, y
        else:
            self.filt_x = self.alpha_gps * x + (1.0 - self.alpha_gps) * self.filt_x
            self.filt_y = self.alpha_gps * y + (1.0 - self.alpha_gps) * self.filt_y

        pose_msg = Point()
        pose_msg.x = self.filt_x
        pose_msg.y = self.filt_y
        self.pose_pub.publish(pose_msg)

        q  = self.get_quaternion(self.heading)
        q0 = self.get_quaternion(0)
        q_laser = self.get_quaternion(np.pi / 2)

        def make_tf(frame_id, child_id, tx, ty, rot):
            t = geometry_msgs.msg.TransformStamped()
            t.header.stamp    = rospy.Time.now()
            t.header.frame_id = frame_id
            t.child_frame_id  = child_id
            t.transform.translation.x = tx
            t.transform.translation.y = ty
            t.transform.translation.z = 0.0
            t.transform.rotation.x = rot[0]
            t.transform.rotation.y = rot[1]
            t.transform.rotation.z = rot[2]
            t.transform.rotation.w = rot[3]
            return t

        self.br.sendTransform(make_tf('map',           'asv/odom',       x, y, q))
        self.br.sendTransform(make_tf('asv/odom',      'asv/base_link',  0, 0, q0))
        self.br.sendTransform(make_tf('asv/base_link', 'asv/laser_link', 0, 0, q_laser))

        odom = Odometry()
        odom.header.stamp          = rospy.Time.now()
        odom.header.frame_id       = 'asv/odom'
        odom.child_frame_id        = 'asv/base_link'
        odom.pose.pose.position.x  = x
        odom.pose.pose.position.y  = y
        odom.pose.pose.orientation.x = q[0]
        odom.pose.pose.orientation.y = q[1]
        odom.pose.pose.orientation.z = q[2]
        odom.pose.pose.orientation.w = q[3]
        self.odom_pub.publish(odom)


def main():
    try:
        node = BoatLocalization()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass


if __name__ == '__main__':
    main()

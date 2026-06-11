#!/usr/bin/python3
"""
waypoint_loader.py
==================
Thin loader: baca waypoints.yaml -> GPS lat/lon -> XY lokal -> publish Path mentah.
Penyederhanaan (planning berat dipindah ke global_planner.py / IFDS-Yao).

Publish:
  /waypoints/raw              (Path)   - waypoint mentah untuk IFDS
  /waypoints/loader/status    (String) - status load/save

Subscribe:
  /waypoints/save_request     (Path)   - simpan kembali ke YAML (dari Web UI)
"""
import rospy
import yaml
import os
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String


# ===================================================================
#  KOORDINAT: GPS <-> Local XY (D8 ITS)
# ===================================================================
LAT_TOP    = -7.286040
LON_TOP    = 112.794951
LAT_BOTTOM = -7.287745
LON_BOTTOM = 112.797922
LAT_CENTER = (LAT_TOP + LAT_BOTTOM) / 2
LON_CENTER = (LON_TOP + LON_BOTTOM) / 2
LON_TO_M   = 113321
LAT_TO_M   = 111000


def global_pos_to_local(lat, lon):
    y = LON_TO_M * (LON_CENTER - lon)
    x = LAT_TO_M * (LAT_CENTER - lat)
    return -y, -x


def local_to_global(x, y):
    lon = LON_CENTER - (-x / LON_TO_M)
    lat = LAT_CENTER - (-y / LAT_TO_M)
    return lat, lon


class WaypointLoader:
    def __init__(self):
        rospy.init_node('waypoint_loader', anonymous=False)

        self.path_pub   = rospy.Publisher('/waypoints/raw',           Path,   queue_size=10, latch=True)
        self.status_pub = rospy.Publisher('/waypoints/loader/status', String, queue_size=10)

        self.yaml_file = rospy.get_param(
            '~waypoints_file',
            os.path.join(os.path.dirname(__file__), '../config/waypoints.yaml'))

        rospy.Subscriber('/waypoints/save_request', Path, self._save_cb)
        self.load_and_publish(self.yaml_file)

    def load_and_publish(self, yaml_file):
        try:
            with open(yaml_file, 'r') as f:
                data = yaml.safe_load(f)
            waypoints = data.get('waypoints', [])
            if not waypoints or (len(waypoints) == 1 and waypoints[0]['lat'] == 0.0):
                rospy.logwarn('No valid waypoints in YAML')
                return

            path_msg = Path()
            path_msg.header.stamp    = rospy.Time.now()
            path_msg.header.frame_id = 'map'

            for wp in waypoints:
                x, y = global_pos_to_local(wp['lat'], wp['lon'])
                pose = PoseStamped()
                pose.header.stamp    = rospy.Time.now()
                pose.header.frame_id = 'map'
                pose.pose.position.x = x
                pose.pose.position.y = y
                pose.pose.position.z = 0.0
                path_msg.poses.append(pose)
                rospy.loginfo('Waypoint: lat=%.6f lon=%.6f -> x=%.2f y=%.2f',
                              wp['lat'], wp['lon'], x, y)

            rospy.sleep(1.0)
            self.path_pub.publish(path_msg)

            status = String()
            status.data = 'Loaded %d waypoints' % len(waypoints)
            self.status_pub.publish(status)
            rospy.loginfo('Published %d waypoints to /waypoints/raw', len(waypoints))

        except Exception as e:
            rospy.logerr('Failed to load waypoints: %s', e)

    def _save_cb(self, msg):
        try:
            waypoints = []
            for pose in msg.poses:
                lat, lon = local_to_global(pose.pose.position.x, pose.pose.position.y)
                waypoints.append({'lat': lat, 'lon': lon})
            with open(self.yaml_file, 'w') as f:
                yaml.dump({'waypoints': waypoints}, f, default_flow_style=False)
            rospy.loginfo('Saved %d waypoints', len(waypoints))
            self.load_and_publish(self.yaml_file)
            status = String()
            status.data = 'Saved & published %d waypoints' % len(waypoints)
            self.status_pub.publish(status)
        except Exception as e:
            rospy.logerr('save_cb error: %s', e)


def main():
    try:
        loader = WaypointLoader()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass


if __name__ == '__main__':
    main()

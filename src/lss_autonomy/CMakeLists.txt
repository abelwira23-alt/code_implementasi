cmake_minimum_required(VERSION 3.0.2)
project(lss_autonomy)

find_package(catkin REQUIRED COMPONENTS
  rospy
  geometry_msgs
  nav_msgs
  std_msgs
)

catkin_package()

catkin_install_python(PROGRAMS
  scripts/mission_control.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

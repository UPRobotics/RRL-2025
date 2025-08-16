cmake_minimum_required(VERSION 3.0.2)
project(telemetry_display)

find_package(catkin REQUIRED COMPONENTS
  rospy
  robotica_msgs
  std_msgs
)

catkin_package()

catkin_install_python(PROGRAMS
  scripts/telemetry_display.py
  scripts/telemetry_gui.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

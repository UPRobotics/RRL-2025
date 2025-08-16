cmake_minimum_required(VERSION 3.0.2)
project(magnetometer)

find_package(catkin REQUIRED COMPONENTS
  rospy
  std_msgs
  geometry_msgs
  message_generation
)

add_message_files(
  FILES
  MagnetometerData.msg
)

generate_messages(
  DEPENDENCIES
  std_msgs
  geometry_msgs
)

catkin_package(
  CATKIN_DEPENDS rospy std_msgs geometry_msgs message_runtime
)

include_directories(
  ${catkin_INCLUDE_DIRS}
)

# Instalar scripts de Python
catkin_install_python(PROGRAMS
  scripts/magnetometer_node.py
  scripts/magnetometer_gui.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

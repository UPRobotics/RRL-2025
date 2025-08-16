# generated from genmsg/cmake/pkg-genmsg.cmake.em

message(STATUS "robotica_msgs: 12 messages, 0 services")

set(MSG_I_FLAGS "-Irobotica_msgs:/home/robotica/robocup_ws/src/robotica_msgs/msg;-Istd_msgs:/opt/ros/noetic/share/std_msgs/cmake/../msg")

# Find all generators
find_package(gencpp REQUIRED)
find_package(geneus REQUIRED)
find_package(genlisp REQUIRED)
find_package(gennodejs REQUIRED)
find_package(genpy REQUIRED)

add_custom_target(robotica_msgs_generate_messages ALL)

# verify that message/service dependencies have not changed since configure



get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/ControlState.msg" NAME_WE)
add_custom_target(_robotica_msgs_generate_messages_check_deps_${_filename}
  COMMAND ${CATKIN_ENV} ${PYTHON_EXECUTABLE} ${GENMSG_CHECK_DEPS_SCRIPT} "robotica_msgs" "/home/robotica/robocup_ws/src/robotica_msgs/msg/ControlState.msg" ""
)

get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/Data.msg" NAME_WE)
add_custom_target(_robotica_msgs_generate_messages_check_deps_${_filename}
  COMMAND ${CATKIN_ENV} ${PYTHON_EXECUTABLE} ${GENMSG_CHECK_DEPS_SCRIPT} "robotica_msgs" "/home/robotica/robocup_ws/src/robotica_msgs/msg/Data.msg" ""
)

get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/IndividualMotorLimits.msg" NAME_WE)
add_custom_target(_robotica_msgs_generate_messages_check_deps_${_filename}
  COMMAND ${CATKIN_ENV} ${PYTHON_EXECUTABLE} ${GENMSG_CHECK_DEPS_SCRIPT} "robotica_msgs" "/home/robotica/robocup_ws/src/robotica_msgs/msg/IndividualMotorLimits.msg" ""
)

get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/IndividualMotorTest.msg" NAME_WE)
add_custom_target(_robotica_msgs_generate_messages_check_deps_${_filename}
  COMMAND ${CATKIN_ENV} ${PYTHON_EXECUTABLE} ${GENMSG_CHECK_DEPS_SCRIPT} "robotica_msgs" "/home/robotica/robocup_ws/src/robotica_msgs/msg/IndividualMotorTest.msg" ""
)

get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/MotorConnectionStatus.msg" NAME_WE)
add_custom_target(_robotica_msgs_generate_messages_check_deps_${_filename}
  COMMAND ${CATKIN_ENV} ${PYTHON_EXECUTABLE} ${GENMSG_CHECK_DEPS_SCRIPT} "robotica_msgs" "/home/robotica/robocup_ws/src/robotica_msgs/msg/MotorConnectionStatus.msg" ""
)

get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/MotorControlModes.msg" NAME_WE)
add_custom_target(_robotica_msgs_generate_messages_check_deps_${_filename}
  COMMAND ${CATKIN_ENV} ${PYTHON_EXECUTABLE} ${GENMSG_CHECK_DEPS_SCRIPT} "robotica_msgs" "/home/robotica/robocup_ws/src/robotica_msgs/msg/MotorControlModes.msg" ""
)

get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/MotorInversion.msg" NAME_WE)
add_custom_target(_robotica_msgs_generate_messages_check_deps_${_filename}
  COMMAND ${CATKIN_ENV} ${PYTHON_EXECUTABLE} ${GENMSG_CHECK_DEPS_SCRIPT} "robotica_msgs" "/home/robotica/robocup_ws/src/robotica_msgs/msg/MotorInversion.msg" ""
)

get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/MotorNames.msg" NAME_WE)
add_custom_target(_robotica_msgs_generate_messages_check_deps_${_filename}
  COMMAND ${CATKIN_ENV} ${PYTHON_EXECUTABLE} ${GENMSG_CHECK_DEPS_SCRIPT} "robotica_msgs" "/home/robotica/robocup_ws/src/robotica_msgs/msg/MotorNames.msg" ""
)

get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/MotorTargets.msg" NAME_WE)
add_custom_target(_robotica_msgs_generate_messages_check_deps_${_filename}
  COMMAND ${CATKIN_ENV} ${PYTHON_EXECUTABLE} ${GENMSG_CHECK_DEPS_SCRIPT} "robotica_msgs" "/home/robotica/robocup_ws/src/robotica_msgs/msg/MotorTargets.msg" "std_msgs/Header"
)

get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/RPMLimits.msg" NAME_WE)
add_custom_target(_robotica_msgs_generate_messages_check_deps_${_filename}
  COMMAND ${CATKIN_ENV} ${PYTHON_EXECUTABLE} ${GENMSG_CHECK_DEPS_SCRIPT} "robotica_msgs" "/home/robotica/robocup_ws/src/robotica_msgs/msg/RPMLimits.msg" ""
)

get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/RPMTarget.msg" NAME_WE)
add_custom_target(_robotica_msgs_generate_messages_check_deps_${_filename}
  COMMAND ${CATKIN_ENV} ${PYTHON_EXECUTABLE} ${GENMSG_CHECK_DEPS_SCRIPT} "robotica_msgs" "/home/robotica/robocup_ws/src/robotica_msgs/msg/RPMTarget.msg" ""
)

get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/RobotStatus.msg" NAME_WE)
add_custom_target(_robotica_msgs_generate_messages_check_deps_${_filename}
  COMMAND ${CATKIN_ENV} ${PYTHON_EXECUTABLE} ${GENMSG_CHECK_DEPS_SCRIPT} "robotica_msgs" "/home/robotica/robocup_ws/src/robotica_msgs/msg/RobotStatus.msg" ""
)

#
#  langs = gencpp;geneus;genlisp;gennodejs;genpy
#

### Section generating for lang: gencpp
### Generating Messages
_generate_msg_cpp(robotica_msgs
  "/home/robotica/robocup_ws/src/robotica_msgs/msg/ControlState.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${gencpp_INSTALL_DIR}/robotica_msgs
)
_generate_msg_cpp(robotica_msgs
  "/home/robotica/robocup_ws/src/robotica_msgs/msg/Data.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${gencpp_INSTALL_DIR}/robotica_msgs
)
_generate_msg_cpp(robotica_msgs
  "/home/robotica/robocup_ws/src/robotica_msgs/msg/IndividualMotorLimits.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${gencpp_INSTALL_DIR}/robotica_msgs
)
_generate_msg_cpp(robotica_msgs
  "/home/robotica/robocup_ws/src/robotica_msgs/msg/IndividualMotorTest.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${gencpp_INSTALL_DIR}/robotica_msgs
)
_generate_msg_cpp(robotica_msgs
  "/home/robotica/robocup_ws/src/robotica_msgs/msg/MotorConnectionStatus.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${gencpp_INSTALL_DIR}/robotica_msgs
)
_generate_msg_cpp(robotica_msgs
  "/home/robotica/robocup_ws/src/robotica_msgs/msg/MotorControlModes.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${gencpp_INSTALL_DIR}/robotica_msgs
)
_generate_msg_cpp(robotica_msgs
  "/home/robotica/robocup_ws/src/robotica_msgs/msg/MotorInversion.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${gencpp_INSTALL_DIR}/robotica_msgs
)
_generate_msg_cpp(robotica_msgs
  "/home/robotica/robocup_ws/src/robotica_msgs/msg/MotorNames.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${gencpp_INSTALL_DIR}/robotica_msgs
)
_generate_msg_cpp(robotica_msgs
  "/home/robotica/robocup_ws/src/robotica_msgs/msg/MotorTargets.msg"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg"
  ${CATKIN_DEVEL_PREFIX}/${gencpp_INSTALL_DIR}/robotica_msgs
)
_generate_msg_cpp(robotica_msgs
  "/home/robotica/robocup_ws/src/robotica_msgs/msg/RPMLimits.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${gencpp_INSTALL_DIR}/robotica_msgs
)
_generate_msg_cpp(robotica_msgs
  "/home/robotica/robocup_ws/src/robotica_msgs/msg/RPMTarget.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${gencpp_INSTALL_DIR}/robotica_msgs
)
_generate_msg_cpp(robotica_msgs
  "/home/robotica/robocup_ws/src/robotica_msgs/msg/RobotStatus.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${gencpp_INSTALL_DIR}/robotica_msgs
)

### Generating Services

### Generating Module File
_generate_module_cpp(robotica_msgs
  ${CATKIN_DEVEL_PREFIX}/${gencpp_INSTALL_DIR}/robotica_msgs
  "${ALL_GEN_OUTPUT_FILES_cpp}"
)

add_custom_target(robotica_msgs_generate_messages_cpp
  DEPENDS ${ALL_GEN_OUTPUT_FILES_cpp}
)
add_dependencies(robotica_msgs_generate_messages robotica_msgs_generate_messages_cpp)

# add dependencies to all check dependencies targets
get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/ControlState.msg" NAME_WE)
add_dependencies(robotica_msgs_generate_messages_cpp _robotica_msgs_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/Data.msg" NAME_WE)
add_dependencies(robotica_msgs_generate_messages_cpp _robotica_msgs_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/IndividualMotorLimits.msg" NAME_WE)
add_dependencies(robotica_msgs_generate_messages_cpp _robotica_msgs_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/IndividualMotorTest.msg" NAME_WE)
add_dependencies(robotica_msgs_generate_messages_cpp _robotica_msgs_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/MotorConnectionStatus.msg" NAME_WE)
add_dependencies(robotica_msgs_generate_messages_cpp _robotica_msgs_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/MotorControlModes.msg" NAME_WE)
add_dependencies(robotica_msgs_generate_messages_cpp _robotica_msgs_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/MotorInversion.msg" NAME_WE)
add_dependencies(robotica_msgs_generate_messages_cpp _robotica_msgs_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/MotorNames.msg" NAME_WE)
add_dependencies(robotica_msgs_generate_messages_cpp _robotica_msgs_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/MotorTargets.msg" NAME_WE)
add_dependencies(robotica_msgs_generate_messages_cpp _robotica_msgs_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/RPMLimits.msg" NAME_WE)
add_dependencies(robotica_msgs_generate_messages_cpp _robotica_msgs_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/RPMTarget.msg" NAME_WE)
add_dependencies(robotica_msgs_generate_messages_cpp _robotica_msgs_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/RobotStatus.msg" NAME_WE)
add_dependencies(robotica_msgs_generate_messages_cpp _robotica_msgs_generate_messages_check_deps_${_filename})

# target for backward compatibility
add_custom_target(robotica_msgs_gencpp)
add_dependencies(robotica_msgs_gencpp robotica_msgs_generate_messages_cpp)

# register target for catkin_package(EXPORTED_TARGETS)
list(APPEND ${PROJECT_NAME}_EXPORTED_TARGETS robotica_msgs_generate_messages_cpp)

### Section generating for lang: geneus
### Generating Messages
_generate_msg_eus(robotica_msgs
  "/home/robotica/robocup_ws/src/robotica_msgs/msg/ControlState.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${geneus_INSTALL_DIR}/robotica_msgs
)
_generate_msg_eus(robotica_msgs
  "/home/robotica/robocup_ws/src/robotica_msgs/msg/Data.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${geneus_INSTALL_DIR}/robotica_msgs
)
_generate_msg_eus(robotica_msgs
  "/home/robotica/robocup_ws/src/robotica_msgs/msg/IndividualMotorLimits.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${geneus_INSTALL_DIR}/robotica_msgs
)
_generate_msg_eus(robotica_msgs
  "/home/robotica/robocup_ws/src/robotica_msgs/msg/IndividualMotorTest.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${geneus_INSTALL_DIR}/robotica_msgs
)
_generate_msg_eus(robotica_msgs
  "/home/robotica/robocup_ws/src/robotica_msgs/msg/MotorConnectionStatus.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${geneus_INSTALL_DIR}/robotica_msgs
)
_generate_msg_eus(robotica_msgs
  "/home/robotica/robocup_ws/src/robotica_msgs/msg/MotorControlModes.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${geneus_INSTALL_DIR}/robotica_msgs
)
_generate_msg_eus(robotica_msgs
  "/home/robotica/robocup_ws/src/robotica_msgs/msg/MotorInversion.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${geneus_INSTALL_DIR}/robotica_msgs
)
_generate_msg_eus(robotica_msgs
  "/home/robotica/robocup_ws/src/robotica_msgs/msg/MotorNames.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${geneus_INSTALL_DIR}/robotica_msgs
)
_generate_msg_eus(robotica_msgs
  "/home/robotica/robocup_ws/src/robotica_msgs/msg/MotorTargets.msg"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg"
  ${CATKIN_DEVEL_PREFIX}/${geneus_INSTALL_DIR}/robotica_msgs
)
_generate_msg_eus(robotica_msgs
  "/home/robotica/robocup_ws/src/robotica_msgs/msg/RPMLimits.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${geneus_INSTALL_DIR}/robotica_msgs
)
_generate_msg_eus(robotica_msgs
  "/home/robotica/robocup_ws/src/robotica_msgs/msg/RPMTarget.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${geneus_INSTALL_DIR}/robotica_msgs
)
_generate_msg_eus(robotica_msgs
  "/home/robotica/robocup_ws/src/robotica_msgs/msg/RobotStatus.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${geneus_INSTALL_DIR}/robotica_msgs
)

### Generating Services

### Generating Module File
_generate_module_eus(robotica_msgs
  ${CATKIN_DEVEL_PREFIX}/${geneus_INSTALL_DIR}/robotica_msgs
  "${ALL_GEN_OUTPUT_FILES_eus}"
)

add_custom_target(robotica_msgs_generate_messages_eus
  DEPENDS ${ALL_GEN_OUTPUT_FILES_eus}
)
add_dependencies(robotica_msgs_generate_messages robotica_msgs_generate_messages_eus)

# add dependencies to all check dependencies targets
get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/ControlState.msg" NAME_WE)
add_dependencies(robotica_msgs_generate_messages_eus _robotica_msgs_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/Data.msg" NAME_WE)
add_dependencies(robotica_msgs_generate_messages_eus _robotica_msgs_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/IndividualMotorLimits.msg" NAME_WE)
add_dependencies(robotica_msgs_generate_messages_eus _robotica_msgs_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/IndividualMotorTest.msg" NAME_WE)
add_dependencies(robotica_msgs_generate_messages_eus _robotica_msgs_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/MotorConnectionStatus.msg" NAME_WE)
add_dependencies(robotica_msgs_generate_messages_eus _robotica_msgs_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/MotorControlModes.msg" NAME_WE)
add_dependencies(robotica_msgs_generate_messages_eus _robotica_msgs_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/MotorInversion.msg" NAME_WE)
add_dependencies(robotica_msgs_generate_messages_eus _robotica_msgs_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/MotorNames.msg" NAME_WE)
add_dependencies(robotica_msgs_generate_messages_eus _robotica_msgs_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/MotorTargets.msg" NAME_WE)
add_dependencies(robotica_msgs_generate_messages_eus _robotica_msgs_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/RPMLimits.msg" NAME_WE)
add_dependencies(robotica_msgs_generate_messages_eus _robotica_msgs_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/RPMTarget.msg" NAME_WE)
add_dependencies(robotica_msgs_generate_messages_eus _robotica_msgs_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/RobotStatus.msg" NAME_WE)
add_dependencies(robotica_msgs_generate_messages_eus _robotica_msgs_generate_messages_check_deps_${_filename})

# target for backward compatibility
add_custom_target(robotica_msgs_geneus)
add_dependencies(robotica_msgs_geneus robotica_msgs_generate_messages_eus)

# register target for catkin_package(EXPORTED_TARGETS)
list(APPEND ${PROJECT_NAME}_EXPORTED_TARGETS robotica_msgs_generate_messages_eus)

### Section generating for lang: genlisp
### Generating Messages
_generate_msg_lisp(robotica_msgs
  "/home/robotica/robocup_ws/src/robotica_msgs/msg/ControlState.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${genlisp_INSTALL_DIR}/robotica_msgs
)
_generate_msg_lisp(robotica_msgs
  "/home/robotica/robocup_ws/src/robotica_msgs/msg/Data.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${genlisp_INSTALL_DIR}/robotica_msgs
)
_generate_msg_lisp(robotica_msgs
  "/home/robotica/robocup_ws/src/robotica_msgs/msg/IndividualMotorLimits.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${genlisp_INSTALL_DIR}/robotica_msgs
)
_generate_msg_lisp(robotica_msgs
  "/home/robotica/robocup_ws/src/robotica_msgs/msg/IndividualMotorTest.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${genlisp_INSTALL_DIR}/robotica_msgs
)
_generate_msg_lisp(robotica_msgs
  "/home/robotica/robocup_ws/src/robotica_msgs/msg/MotorConnectionStatus.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${genlisp_INSTALL_DIR}/robotica_msgs
)
_generate_msg_lisp(robotica_msgs
  "/home/robotica/robocup_ws/src/robotica_msgs/msg/MotorControlModes.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${genlisp_INSTALL_DIR}/robotica_msgs
)
_generate_msg_lisp(robotica_msgs
  "/home/robotica/robocup_ws/src/robotica_msgs/msg/MotorInversion.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${genlisp_INSTALL_DIR}/robotica_msgs
)
_generate_msg_lisp(robotica_msgs
  "/home/robotica/robocup_ws/src/robotica_msgs/msg/MotorNames.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${genlisp_INSTALL_DIR}/robotica_msgs
)
_generate_msg_lisp(robotica_msgs
  "/home/robotica/robocup_ws/src/robotica_msgs/msg/MotorTargets.msg"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg"
  ${CATKIN_DEVEL_PREFIX}/${genlisp_INSTALL_DIR}/robotica_msgs
)
_generate_msg_lisp(robotica_msgs
  "/home/robotica/robocup_ws/src/robotica_msgs/msg/RPMLimits.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${genlisp_INSTALL_DIR}/robotica_msgs
)
_generate_msg_lisp(robotica_msgs
  "/home/robotica/robocup_ws/src/robotica_msgs/msg/RPMTarget.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${genlisp_INSTALL_DIR}/robotica_msgs
)
_generate_msg_lisp(robotica_msgs
  "/home/robotica/robocup_ws/src/robotica_msgs/msg/RobotStatus.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${genlisp_INSTALL_DIR}/robotica_msgs
)

### Generating Services

### Generating Module File
_generate_module_lisp(robotica_msgs
  ${CATKIN_DEVEL_PREFIX}/${genlisp_INSTALL_DIR}/robotica_msgs
  "${ALL_GEN_OUTPUT_FILES_lisp}"
)

add_custom_target(robotica_msgs_generate_messages_lisp
  DEPENDS ${ALL_GEN_OUTPUT_FILES_lisp}
)
add_dependencies(robotica_msgs_generate_messages robotica_msgs_generate_messages_lisp)

# add dependencies to all check dependencies targets
get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/ControlState.msg" NAME_WE)
add_dependencies(robotica_msgs_generate_messages_lisp _robotica_msgs_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/Data.msg" NAME_WE)
add_dependencies(robotica_msgs_generate_messages_lisp _robotica_msgs_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/IndividualMotorLimits.msg" NAME_WE)
add_dependencies(robotica_msgs_generate_messages_lisp _robotica_msgs_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/IndividualMotorTest.msg" NAME_WE)
add_dependencies(robotica_msgs_generate_messages_lisp _robotica_msgs_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/MotorConnectionStatus.msg" NAME_WE)
add_dependencies(robotica_msgs_generate_messages_lisp _robotica_msgs_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/MotorControlModes.msg" NAME_WE)
add_dependencies(robotica_msgs_generate_messages_lisp _robotica_msgs_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/MotorInversion.msg" NAME_WE)
add_dependencies(robotica_msgs_generate_messages_lisp _robotica_msgs_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/MotorNames.msg" NAME_WE)
add_dependencies(robotica_msgs_generate_messages_lisp _robotica_msgs_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/MotorTargets.msg" NAME_WE)
add_dependencies(robotica_msgs_generate_messages_lisp _robotica_msgs_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/RPMLimits.msg" NAME_WE)
add_dependencies(robotica_msgs_generate_messages_lisp _robotica_msgs_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/RPMTarget.msg" NAME_WE)
add_dependencies(robotica_msgs_generate_messages_lisp _robotica_msgs_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/RobotStatus.msg" NAME_WE)
add_dependencies(robotica_msgs_generate_messages_lisp _robotica_msgs_generate_messages_check_deps_${_filename})

# target for backward compatibility
add_custom_target(robotica_msgs_genlisp)
add_dependencies(robotica_msgs_genlisp robotica_msgs_generate_messages_lisp)

# register target for catkin_package(EXPORTED_TARGETS)
list(APPEND ${PROJECT_NAME}_EXPORTED_TARGETS robotica_msgs_generate_messages_lisp)

### Section generating for lang: gennodejs
### Generating Messages
_generate_msg_nodejs(robotica_msgs
  "/home/robotica/robocup_ws/src/robotica_msgs/msg/ControlState.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${gennodejs_INSTALL_DIR}/robotica_msgs
)
_generate_msg_nodejs(robotica_msgs
  "/home/robotica/robocup_ws/src/robotica_msgs/msg/Data.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${gennodejs_INSTALL_DIR}/robotica_msgs
)
_generate_msg_nodejs(robotica_msgs
  "/home/robotica/robocup_ws/src/robotica_msgs/msg/IndividualMotorLimits.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${gennodejs_INSTALL_DIR}/robotica_msgs
)
_generate_msg_nodejs(robotica_msgs
  "/home/robotica/robocup_ws/src/robotica_msgs/msg/IndividualMotorTest.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${gennodejs_INSTALL_DIR}/robotica_msgs
)
_generate_msg_nodejs(robotica_msgs
  "/home/robotica/robocup_ws/src/robotica_msgs/msg/MotorConnectionStatus.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${gennodejs_INSTALL_DIR}/robotica_msgs
)
_generate_msg_nodejs(robotica_msgs
  "/home/robotica/robocup_ws/src/robotica_msgs/msg/MotorControlModes.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${gennodejs_INSTALL_DIR}/robotica_msgs
)
_generate_msg_nodejs(robotica_msgs
  "/home/robotica/robocup_ws/src/robotica_msgs/msg/MotorInversion.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${gennodejs_INSTALL_DIR}/robotica_msgs
)
_generate_msg_nodejs(robotica_msgs
  "/home/robotica/robocup_ws/src/robotica_msgs/msg/MotorNames.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${gennodejs_INSTALL_DIR}/robotica_msgs
)
_generate_msg_nodejs(robotica_msgs
  "/home/robotica/robocup_ws/src/robotica_msgs/msg/MotorTargets.msg"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg"
  ${CATKIN_DEVEL_PREFIX}/${gennodejs_INSTALL_DIR}/robotica_msgs
)
_generate_msg_nodejs(robotica_msgs
  "/home/robotica/robocup_ws/src/robotica_msgs/msg/RPMLimits.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${gennodejs_INSTALL_DIR}/robotica_msgs
)
_generate_msg_nodejs(robotica_msgs
  "/home/robotica/robocup_ws/src/robotica_msgs/msg/RPMTarget.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${gennodejs_INSTALL_DIR}/robotica_msgs
)
_generate_msg_nodejs(robotica_msgs
  "/home/robotica/robocup_ws/src/robotica_msgs/msg/RobotStatus.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${gennodejs_INSTALL_DIR}/robotica_msgs
)

### Generating Services

### Generating Module File
_generate_module_nodejs(robotica_msgs
  ${CATKIN_DEVEL_PREFIX}/${gennodejs_INSTALL_DIR}/robotica_msgs
  "${ALL_GEN_OUTPUT_FILES_nodejs}"
)

add_custom_target(robotica_msgs_generate_messages_nodejs
  DEPENDS ${ALL_GEN_OUTPUT_FILES_nodejs}
)
add_dependencies(robotica_msgs_generate_messages robotica_msgs_generate_messages_nodejs)

# add dependencies to all check dependencies targets
get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/ControlState.msg" NAME_WE)
add_dependencies(robotica_msgs_generate_messages_nodejs _robotica_msgs_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/Data.msg" NAME_WE)
add_dependencies(robotica_msgs_generate_messages_nodejs _robotica_msgs_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/IndividualMotorLimits.msg" NAME_WE)
add_dependencies(robotica_msgs_generate_messages_nodejs _robotica_msgs_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/IndividualMotorTest.msg" NAME_WE)
add_dependencies(robotica_msgs_generate_messages_nodejs _robotica_msgs_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/MotorConnectionStatus.msg" NAME_WE)
add_dependencies(robotica_msgs_generate_messages_nodejs _robotica_msgs_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/MotorControlModes.msg" NAME_WE)
add_dependencies(robotica_msgs_generate_messages_nodejs _robotica_msgs_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/MotorInversion.msg" NAME_WE)
add_dependencies(robotica_msgs_generate_messages_nodejs _robotica_msgs_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/MotorNames.msg" NAME_WE)
add_dependencies(robotica_msgs_generate_messages_nodejs _robotica_msgs_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/MotorTargets.msg" NAME_WE)
add_dependencies(robotica_msgs_generate_messages_nodejs _robotica_msgs_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/RPMLimits.msg" NAME_WE)
add_dependencies(robotica_msgs_generate_messages_nodejs _robotica_msgs_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/RPMTarget.msg" NAME_WE)
add_dependencies(robotica_msgs_generate_messages_nodejs _robotica_msgs_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/RobotStatus.msg" NAME_WE)
add_dependencies(robotica_msgs_generate_messages_nodejs _robotica_msgs_generate_messages_check_deps_${_filename})

# target for backward compatibility
add_custom_target(robotica_msgs_gennodejs)
add_dependencies(robotica_msgs_gennodejs robotica_msgs_generate_messages_nodejs)

# register target for catkin_package(EXPORTED_TARGETS)
list(APPEND ${PROJECT_NAME}_EXPORTED_TARGETS robotica_msgs_generate_messages_nodejs)

### Section generating for lang: genpy
### Generating Messages
_generate_msg_py(robotica_msgs
  "/home/robotica/robocup_ws/src/robotica_msgs/msg/ControlState.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${genpy_INSTALL_DIR}/robotica_msgs
)
_generate_msg_py(robotica_msgs
  "/home/robotica/robocup_ws/src/robotica_msgs/msg/Data.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${genpy_INSTALL_DIR}/robotica_msgs
)
_generate_msg_py(robotica_msgs
  "/home/robotica/robocup_ws/src/robotica_msgs/msg/IndividualMotorLimits.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${genpy_INSTALL_DIR}/robotica_msgs
)
_generate_msg_py(robotica_msgs
  "/home/robotica/robocup_ws/src/robotica_msgs/msg/IndividualMotorTest.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${genpy_INSTALL_DIR}/robotica_msgs
)
_generate_msg_py(robotica_msgs
  "/home/robotica/robocup_ws/src/robotica_msgs/msg/MotorConnectionStatus.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${genpy_INSTALL_DIR}/robotica_msgs
)
_generate_msg_py(robotica_msgs
  "/home/robotica/robocup_ws/src/robotica_msgs/msg/MotorControlModes.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${genpy_INSTALL_DIR}/robotica_msgs
)
_generate_msg_py(robotica_msgs
  "/home/robotica/robocup_ws/src/robotica_msgs/msg/MotorInversion.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${genpy_INSTALL_DIR}/robotica_msgs
)
_generate_msg_py(robotica_msgs
  "/home/robotica/robocup_ws/src/robotica_msgs/msg/MotorNames.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${genpy_INSTALL_DIR}/robotica_msgs
)
_generate_msg_py(robotica_msgs
  "/home/robotica/robocup_ws/src/robotica_msgs/msg/MotorTargets.msg"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg"
  ${CATKIN_DEVEL_PREFIX}/${genpy_INSTALL_DIR}/robotica_msgs
)
_generate_msg_py(robotica_msgs
  "/home/robotica/robocup_ws/src/robotica_msgs/msg/RPMLimits.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${genpy_INSTALL_DIR}/robotica_msgs
)
_generate_msg_py(robotica_msgs
  "/home/robotica/robocup_ws/src/robotica_msgs/msg/RPMTarget.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${genpy_INSTALL_DIR}/robotica_msgs
)
_generate_msg_py(robotica_msgs
  "/home/robotica/robocup_ws/src/robotica_msgs/msg/RobotStatus.msg"
  "${MSG_I_FLAGS}"
  ""
  ${CATKIN_DEVEL_PREFIX}/${genpy_INSTALL_DIR}/robotica_msgs
)

### Generating Services

### Generating Module File
_generate_module_py(robotica_msgs
  ${CATKIN_DEVEL_PREFIX}/${genpy_INSTALL_DIR}/robotica_msgs
  "${ALL_GEN_OUTPUT_FILES_py}"
)

add_custom_target(robotica_msgs_generate_messages_py
  DEPENDS ${ALL_GEN_OUTPUT_FILES_py}
)
add_dependencies(robotica_msgs_generate_messages robotica_msgs_generate_messages_py)

# add dependencies to all check dependencies targets
get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/ControlState.msg" NAME_WE)
add_dependencies(robotica_msgs_generate_messages_py _robotica_msgs_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/Data.msg" NAME_WE)
add_dependencies(robotica_msgs_generate_messages_py _robotica_msgs_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/IndividualMotorLimits.msg" NAME_WE)
add_dependencies(robotica_msgs_generate_messages_py _robotica_msgs_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/IndividualMotorTest.msg" NAME_WE)
add_dependencies(robotica_msgs_generate_messages_py _robotica_msgs_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/MotorConnectionStatus.msg" NAME_WE)
add_dependencies(robotica_msgs_generate_messages_py _robotica_msgs_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/MotorControlModes.msg" NAME_WE)
add_dependencies(robotica_msgs_generate_messages_py _robotica_msgs_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/MotorInversion.msg" NAME_WE)
add_dependencies(robotica_msgs_generate_messages_py _robotica_msgs_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/MotorNames.msg" NAME_WE)
add_dependencies(robotica_msgs_generate_messages_py _robotica_msgs_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/MotorTargets.msg" NAME_WE)
add_dependencies(robotica_msgs_generate_messages_py _robotica_msgs_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/RPMLimits.msg" NAME_WE)
add_dependencies(robotica_msgs_generate_messages_py _robotica_msgs_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/RPMTarget.msg" NAME_WE)
add_dependencies(robotica_msgs_generate_messages_py _robotica_msgs_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/robotica/robocup_ws/src/robotica_msgs/msg/RobotStatus.msg" NAME_WE)
add_dependencies(robotica_msgs_generate_messages_py _robotica_msgs_generate_messages_check_deps_${_filename})

# target for backward compatibility
add_custom_target(robotica_msgs_genpy)
add_dependencies(robotica_msgs_genpy robotica_msgs_generate_messages_py)

# register target for catkin_package(EXPORTED_TARGETS)
list(APPEND ${PROJECT_NAME}_EXPORTED_TARGETS robotica_msgs_generate_messages_py)



if(gencpp_INSTALL_DIR AND EXISTS ${CATKIN_DEVEL_PREFIX}/${gencpp_INSTALL_DIR}/robotica_msgs)
  # install generated code
  install(
    DIRECTORY ${CATKIN_DEVEL_PREFIX}/${gencpp_INSTALL_DIR}/robotica_msgs
    DESTINATION ${gencpp_INSTALL_DIR}
  )
endif()
if(TARGET std_msgs_generate_messages_cpp)
  add_dependencies(robotica_msgs_generate_messages_cpp std_msgs_generate_messages_cpp)
endif()

if(geneus_INSTALL_DIR AND EXISTS ${CATKIN_DEVEL_PREFIX}/${geneus_INSTALL_DIR}/robotica_msgs)
  # install generated code
  install(
    DIRECTORY ${CATKIN_DEVEL_PREFIX}/${geneus_INSTALL_DIR}/robotica_msgs
    DESTINATION ${geneus_INSTALL_DIR}
  )
endif()
if(TARGET std_msgs_generate_messages_eus)
  add_dependencies(robotica_msgs_generate_messages_eus std_msgs_generate_messages_eus)
endif()

if(genlisp_INSTALL_DIR AND EXISTS ${CATKIN_DEVEL_PREFIX}/${genlisp_INSTALL_DIR}/robotica_msgs)
  # install generated code
  install(
    DIRECTORY ${CATKIN_DEVEL_PREFIX}/${genlisp_INSTALL_DIR}/robotica_msgs
    DESTINATION ${genlisp_INSTALL_DIR}
  )
endif()
if(TARGET std_msgs_generate_messages_lisp)
  add_dependencies(robotica_msgs_generate_messages_lisp std_msgs_generate_messages_lisp)
endif()

if(gennodejs_INSTALL_DIR AND EXISTS ${CATKIN_DEVEL_PREFIX}/${gennodejs_INSTALL_DIR}/robotica_msgs)
  # install generated code
  install(
    DIRECTORY ${CATKIN_DEVEL_PREFIX}/${gennodejs_INSTALL_DIR}/robotica_msgs
    DESTINATION ${gennodejs_INSTALL_DIR}
  )
endif()
if(TARGET std_msgs_generate_messages_nodejs)
  add_dependencies(robotica_msgs_generate_messages_nodejs std_msgs_generate_messages_nodejs)
endif()

if(genpy_INSTALL_DIR AND EXISTS ${CATKIN_DEVEL_PREFIX}/${genpy_INSTALL_DIR}/robotica_msgs)
  install(CODE "execute_process(COMMAND \"/usr/bin/python3\" -m compileall \"${CATKIN_DEVEL_PREFIX}/${genpy_INSTALL_DIR}/robotica_msgs\")")
  # install generated code
  install(
    DIRECTORY ${CATKIN_DEVEL_PREFIX}/${genpy_INSTALL_DIR}/robotica_msgs
    DESTINATION ${genpy_INSTALL_DIR}
  )
endif()
if(TARGET std_msgs_generate_messages_py)
  add_dependencies(robotica_msgs_generate_messages_py std_msgs_generate_messages_py)
endif()

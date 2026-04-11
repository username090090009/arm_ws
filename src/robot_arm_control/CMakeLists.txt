cmake_minimum_required(VERSION 2.8.3)
project(robot_arm_control)
add_compile_options(-std=c++11)
find_package(catkin REQUIRED COMPONENTS
  controller_manager
  hardware_interface
  arm_ethercat
  roscpp
  rospy
  std_msgs
  message_generation

  actionlib
  moveit_msgs
  moveit_ros_planning_interface
  control_msgs
  trajectory_msgs
  sensor_msgs
  geometry_msgs
)




add_message_files(
  FILES
  robot_arm_state.msg
)

generate_messages(
  DEPENDENCIES
  std_msgs
)

catkin_package(
   INCLUDE_DIRS include
#  LIBRARIES iceira_diff_hardware_interface iceira_diff_serial
   CATKIN_DEPENDS controller_manager hardware_interface roscpp message_runtime std_msgs    message_generation actionlib moveit_msgs
#  DEPENDS system_lib
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}

)
include_directories(/opt/etherlab/include)
link_directories(/opt/etherlab/lib)


add_definitions(${EIGEN_DEFINITIONS})

## Declare a C++ library
add_library(robot_arm_hw_interface src/robot_arm_hw_interface.cpp)
target_link_libraries(robot_arm_hw_interface arm_ethercat ${catkin_LIBRARIES})

add_executable(robot_arm_ros_control 
	src/robot_arm_ros_control.cpp
	include/robot_arm_control/robot_arm_hw_interface.h)
target_link_libraries(robot_arm_ros_control robot_arm_hw_interface ${catkin_LIBRARIES} )









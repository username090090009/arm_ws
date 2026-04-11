cmake_minimum_required(VERSION 2.8.3)
project(robot_arm_goup)
add_compile_options(-std=c++11)
find_package(catkin REQUIRED COMPONENTS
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
  tf2_ros
  tf2_eigen
)




add_message_files(
  FILES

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



add_definitions(${EIGEN_DEFINITIONS})

## Declare a C++ library
add_executable(robot_arm_goup src/robot_arm_planning.cpp)
target_link_libraries(robot_arm_goup  ${catkin_LIBRARIES})

#add_executable(robot_arm_ros_control 
#	src/robot_arm_ros_control.cpp
#	include/robot_arm_control/robot_arm_hw_interface.h)
#target_link_libraries(robot_arm_ros_control robot_arm_hw_interface ${catkin_LIBRARIES} )









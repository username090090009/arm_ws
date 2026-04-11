cmake_minimum_required(VERSION 3.0.2)
project(arm_ethercat)

find_package(catkin REQUIRED)

catkin_package(
INCLUDE_DIRS include
LIBRARIES arm_ethercat 
#  CATKIN_DEPENDS hardware_interface roscpp
  DEPENDS system_lib
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}	
)

include_directories(/opt/etherlab/include)

link_directories(/opt/etherlab/lib)

## Declare a cpp library
add_library(arm_ethercat
  src/arm_ethercat.c
)

## Specify libraries to link a library or executable target against
target_link_libraries(arm_ethercat ethercat ${catkin_LIBRARIES}  ${ETHERCAT_LIBRARY})


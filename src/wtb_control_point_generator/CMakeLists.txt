cmake_minimum_required(VERSION 3.0.2)
project(wtb_control_point_generator)

add_compile_options(-std=c++14 -Wall -Wextra)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  sensor_msgs
  nav_msgs
  std_msgs
  geometry_msgs
  visualization_msgs
  pcl_conversions
)

find_package(PCL REQUIRED)
find_package(Eigen3 REQUIRED)

catkin_package(
  CATKIN_DEPENDS
    roscpp
    sensor_msgs
    nav_msgs
    std_msgs
    geometry_msgs
    visualization_msgs
    pcl_conversions
  DEPENDS PCL EIGEN3
)

include_directories(
  ${catkin_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
)

add_executable(wtb_tower_detector_node
  src/wtb_tower_detector_node.cpp
)

add_dependencies(wtb_tower_detector_node
  ${catkin_EXPORTED_TARGETS}
)

target_link_libraries(wtb_tower_detector_node
  ${catkin_LIBRARIES}
  ${PCL_LIBRARIES}
)

install(TARGETS wtb_tower_detector_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

cmake_minimum_required(VERSION 3.0.2)
project(wtb_planning)

add_compile_options(-std=c++14 -Wall -Wextra -Wpedantic)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  roscpp
  sensor_msgs
  std_msgs
  visualization_msgs
  wtb_perception
  wtb_msgs
  message_generation
  nav_msgs
)
find_package(Eigen3 REQUIRED)

add_message_files(
  FILES
  InspectionPath.msg
  InspectionPathArray.msg
)

generate_messages(
  DEPENDENCIES
  geometry_msgs
  std_msgs
  wtb_msgs
)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES wtb_planning_core
  CATKIN_DEPENDS
    geometry_msgs
    roscpp
    sensor_msgs
    std_msgs
    visualization_msgs
    wtb_perception
    wtb_msgs
    message_runtime
    nav_msgs
  DEPENDS EIGEN3
)

include_directories(include ${catkin_INCLUDE_DIRS} ${EIGEN3_INCLUDE_DIRS})

add_library(wtb_planning_core
  src/blade_executor.cpp
  src/blade_executor_ros.cpp
  src/blade_path_planner.cpp)
target_link_libraries(wtb_planning_core ${catkin_LIBRARIES})
add_dependencies(wtb_planning_core ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

add_executable(blade_path_planner_node src/nodes/blade_path_planner_node.cpp)
target_link_libraries(blade_path_planner_node
  wtb_planning_core ${catkin_LIBRARIES})
add_dependencies(blade_path_planner_node ${catkin_EXPORTED_TARGETS})

add_executable(blade_executor_node src/nodes/blade_executor_node.cpp)
target_link_libraries(blade_executor_node wtb_planning_core ${catkin_LIBRARIES})
add_dependencies(blade_executor_node ${catkin_EXPORTED_TARGETS})

if(CATKIN_ENABLE_TESTING)
  catkin_add_gtest(test_blade_path_planner test/test_blade_path_planner.cpp)
  if(TARGET test_blade_path_planner)
    target_link_libraries(test_blade_path_planner
      wtb_planning_core ${catkin_LIBRARIES})
  endif()
  catkin_add_gtest(test_blade_executor test/test_blade_executor.cpp)
  if(TARGET test_blade_executor)
    target_link_libraries(test_blade_executor
      wtb_planning_core ${catkin_LIBRARIES})
  endif()
  catkin_add_gtest(test_blade_executor_ros test/test_blade_executor_ros.cpp)
  if(TARGET test_blade_executor_ros)
    target_link_libraries(test_blade_executor_ros
      wtb_planning_core ${catkin_LIBRARIES})
  endif()
endif()

install(TARGETS wtb_planning_core blade_path_planner_node blade_executor_node
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION})

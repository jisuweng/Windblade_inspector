cmake_minimum_required(VERSION 3.0.2)
project(wtb_planning)

add_compile_options(-std=c++14 -Wall -Wextra -Wpedantic)

find_package(catkin REQUIRED COMPONENTS wtb_perception)
find_package(Eigen3 REQUIRED)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES wtb_planning_core
  CATKIN_DEPENDS wtb_perception
  DEPENDS EIGEN3
)

include_directories(include ${catkin_INCLUDE_DIRS} ${EIGEN3_INCLUDE_DIRS})

add_library(wtb_planning_core src/blade_path_planner.cpp)
target_link_libraries(wtb_planning_core ${catkin_LIBRARIES})

if(CATKIN_ENABLE_TESTING)
  catkin_add_gtest(test_blade_path_planner test/test_blade_path_planner.cpp)
  if(TARGET test_blade_path_planner)
    target_link_libraries(test_blade_path_planner
      wtb_planning_core ${catkin_LIBRARIES})
  endif()
endif()

install(TARGETS wtb_planning_core
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION})
install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION})

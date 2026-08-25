cmake_minimum_required(VERSION 3.0.2)
project(wtb_perception)

add_compile_options(-std=c++14 -Wall -Wextra -Wpedantic)

find_package(catkin REQUIRED)
find_package(Eigen3 REQUIRED)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES wtb_perception_core
  DEPENDS EIGEN3
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
)

add_library(wtb_perception_core
  src/front_geometry_detector.cpp
)
target_link_libraries(wtb_perception_core ${catkin_LIBRARIES})

if(CATKIN_ENABLE_TESTING)
  catkin_add_gtest(test_front_geometry_detector
    test/test_front_geometry_detector.cpp
  )
  if(TARGET test_front_geometry_detector)
    target_link_libraries(test_front_geometry_detector
      wtb_perception_core
      ${catkin_LIBRARIES}
    )
  endif()
endif()

install(TARGETS wtb_perception_core
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
)
install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
)

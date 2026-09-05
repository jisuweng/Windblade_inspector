cmake_minimum_required(VERSION 3.0.2)
project(wtb_perception)

add_compile_options(-std=c++14 -Wall -Wextra -Wpedantic)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  nav_msgs
  roscpp
  rosbag
  sensor_msgs
  std_msgs
  visualization_msgs
  wtb_msgs
  message_generation
)
find_package(Eigen3 REQUIRED)

catkin_python_setup()

add_message_files(
  FILES
  BladeBBox.msg
)

generate_messages(
  DEPENDENCIES
  geometry_msgs
  std_msgs
)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES wtb_perception_core
  CATKIN_DEPENDS
    geometry_msgs
    nav_msgs
    roscpp
    rosbag
    sensor_msgs
    std_msgs
    visualization_msgs
    wtb_msgs
    message_runtime
  DEPENDS EIGEN3
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
)

add_library(wtb_perception_core
  src/blade/blade_bbox_tracker.cpp
  src/blade/blade_geometry_ros.cpp
  src/front_geometry_detector.cpp
  src/fermat_refiner.cpp
  src/hub_refine_fsm.cpp
  src/hub_refine_manager.cpp
  src/blade_rest_angle_estimator.cpp
  src/tower/tower_cloud_filter.cpp
  src/tower/tower_profile_estimator.cpp
  src/tower/tower_profile_pipeline.cpp
  src/tower/tower_profile_tracker.cpp
)
target_link_libraries(wtb_perception_core ${catkin_LIBRARIES})
add_dependencies(wtb_perception_core ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

add_executable(front_geometry_node
  src/nodes/front_geometry_node.cpp
)
target_link_libraries(front_geometry_node
  wtb_perception_core
  ${catkin_LIBRARIES}
)

add_executable(hub_refine_node
  src/nodes/hub_refine_node.cpp
)
target_link_libraries(hub_refine_node
  wtb_perception_core
  ${catkin_LIBRARIES}
)

add_executable(blade_rest_angle_node
  src/nodes/blade_rest_angle_node.cpp
)
target_link_libraries(blade_rest_angle_node
  wtb_perception_core
  ${catkin_LIBRARIES}
)

add_executable(tower_profile_node
  src/nodes/tower_profile_node.cpp
)
target_link_libraries(tower_profile_node
  wtb_perception_core
  ${catkin_LIBRARIES}
)

add_executable(blade_bbox_node
  src/nodes/blade_bbox_node.cpp
)
target_link_libraries(blade_bbox_node
  wtb_perception_core
  ${catkin_LIBRARIES}
)

if(CATKIN_ENABLE_TESTING)
  catkin_add_gtest(test_blade_bbox_tracker_cpp
    test/test_blade_bbox_tracker_cpp.cpp
  )
  if(TARGET test_blade_bbox_tracker_cpp)
    target_link_libraries(test_blade_bbox_tracker_cpp
      wtb_perception_core
      ${catkin_LIBRARIES}
    )
  endif()

  catkin_add_gtest(test_blade_geometry_cpp
    test/test_blade_geometry_cpp.cpp
  )
  if(TARGET test_blade_geometry_cpp)
    target_link_libraries(test_blade_geometry_cpp
      wtb_perception_core
      ${catkin_LIBRARIES}
    )
  endif()

  catkin_add_gtest(test_front_geometry_detector
    test/test_front_geometry_detector.cpp
  )
  if(TARGET test_front_geometry_detector)
    target_link_libraries(test_front_geometry_detector
      wtb_perception_core
      ${catkin_LIBRARIES}
    )
  endif()

  catkin_add_gtest(test_rotor_geometry_algorithms
    test/test_rotor_geometry_algorithms.cpp
  )
  if(TARGET test_rotor_geometry_algorithms)
    target_link_libraries(test_rotor_geometry_algorithms
      wtb_perception_core
      ${catkin_LIBRARIES}
    )
  endif()

  catkin_add_gtest(test_tower_profile_estimator
    test/test_tower_profile_estimator.cpp
  )
  if(TARGET test_tower_profile_estimator)
    target_link_libraries(test_tower_profile_estimator
      wtb_perception_core
      ${catkin_LIBRARIES}
    )
  endif()

  catkin_add_gtest(test_tower_profile_tracker
    test/test_tower_profile_tracker.cpp
  )
  if(TARGET test_tower_profile_tracker)
    target_link_libraries(test_tower_profile_tracker
      wtb_perception_core
      ${catkin_LIBRARIES}
    )
  endif()

  catkin_add_gtest(test_tower_cloud_filter
    test/test_tower_cloud_filter.cpp
  )
  if(TARGET test_tower_cloud_filter)
    target_link_libraries(test_tower_cloud_filter
      wtb_perception_core
      ${catkin_LIBRARIES}
    )
  endif()

  catkin_add_gtest(test_tower_profile_pipeline
    test/test_tower_profile_pipeline.cpp
  )
  if(TARGET test_tower_profile_pipeline)
    target_link_libraries(test_tower_profile_pipeline
      wtb_perception_core
      ${catkin_LIBRARIES}
    )
  endif()

  catkin_add_nosetests(test/test_blade_geometry.py)
  catkin_add_nosetests(test/test_blade_bbox_tracker.py)

  add_executable(stop_angle_bag_evaluator
    test/停机角bag离线评估.cpp
  )
  target_link_libraries(stop_angle_bag_evaluator
    wtb_perception_core
    ${catkin_LIBRARIES}
  )

  add_executable(stop_position_bag_evaluator
    test/停机位置bag离线评估.cpp
  )
  target_link_libraries(stop_position_bag_evaluator
    wtb_perception_core
    ${catkin_LIBRARIES}
  )
endif()

install(TARGETS
  wtb_perception_core
  front_geometry_node
  hub_refine_node
  blade_rest_angle_node
  tower_profile_node
  blade_bbox_node
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
)
install(DIRECTORY launch/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
)

cmake_minimum_required(VERSION 3.0.2)
project(wtb_control)

add_compile_options(-std=c++14 -Wall -Wextra -Wpedantic)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  mavros_msgs
  nav_msgs
  roscpp
  sensor_msgs
  std_msgs
  wtb_msgs
  message_generation
)
find_package(Eigen3 REQUIRED)

add_message_files(
  FILES
  ControlHealth.msg
  SafetyStatus.msg
)

generate_messages(
  DEPENDENCIES
  std_msgs
)

catkin_package(
  INCLUDE_DIRS include
  CATKIN_DEPENDS geometry_msgs mavros_msgs nav_msgs roscpp sensor_msgs std_msgs wtb_msgs message_runtime
  DEPENDS EIGEN3
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
)

add_executable(controller_node
  src/command_limiter.cpp
  src/control_health.cpp
  src/control_manager.cpp
  src/controller_node.cpp
  src/hub_controller.cpp
  src/tower_controller.cpp
  src/blade_controller.cpp
  src/mission_status_wire.cpp
)
target_link_libraries(controller_node ${catkin_LIBRARIES})
add_dependencies(controller_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

add_executable(inspection_mission_fsm_node
  src/inspection_mission_fsm_node.cpp
  src/mission_fsm.cpp
  src/mission_status_wire.cpp
)
target_link_libraries(inspection_mission_fsm_node ${catkin_LIBRARIES})
add_dependencies(inspection_mission_fsm_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

add_executable(safety_node
  src/safety_node.cpp
  src/safety_monitor.cpp
  src/safety_requirements.cpp
  src/mission_status_wire.cpp
)
target_link_libraries(safety_node ${catkin_LIBRARIES})
add_dependencies(safety_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

if(CATKIN_ENABLE_TESTING)
  catkin_add_gtest(test_control_math test/test_control_math.cpp)
  if(TARGET test_control_math)
    target_link_libraries(test_control_math ${catkin_LIBRARIES})
  endif()

  catkin_add_gtest(test_command_limiter
    test/test_command_limiter.cpp
    src/command_limiter.cpp
  )
  if(TARGET test_command_limiter)
    target_link_libraries(test_command_limiter ${catkin_LIBRARIES})
  endif()

  catkin_add_gtest(test_control_manager
    test/test_control_manager.cpp
    src/blade_controller.cpp
    src/command_limiter.cpp
    src/control_health.cpp
    src/control_manager.cpp
    src/hub_controller.cpp
    src/mission_status_wire.cpp
    src/tower_controller.cpp
  )
  if(TARGET test_control_manager)
    target_link_libraries(test_control_manager ${catkin_LIBRARIES})
    add_dependencies(test_control_manager ${catkin_EXPORTED_TARGETS})
  endif()

  catkin_add_gtest(test_tower_hub_controllers
    test/test_tower_hub_controllers.cpp
    src/hub_controller.cpp
    src/tower_controller.cpp
  )
  if(TARGET test_tower_hub_controllers)
    target_link_libraries(test_tower_hub_controllers ${catkin_LIBRARIES})
    add_dependencies(test_tower_hub_controllers ${catkin_EXPORTED_TARGETS})
  endif()

  catkin_add_gtest(test_blade_controller
    test/test_blade_controller.cpp
    src/blade_controller.cpp
  )
  if(TARGET test_blade_controller)
    target_link_libraries(test_blade_controller ${catkin_LIBRARIES})
    add_dependencies(test_blade_controller ${catkin_EXPORTED_TARGETS})
  endif()

  catkin_add_gtest(test_mission_fsm
    test/test_mission_fsm.cpp
    src/mission_fsm.cpp
    src/safety_requirements.cpp
  )
  if(TARGET test_mission_fsm)
    target_link_libraries(test_mission_fsm ${catkin_LIBRARIES})
    add_dependencies(test_mission_fsm ${catkin_EXPORTED_TARGETS})
  endif()

  catkin_add_gtest(test_mission_status_wire
    test/test_mission_status_wire.cpp
    src/mission_status_wire.cpp
  )
  if(TARGET test_mission_status_wire)
    target_link_libraries(test_mission_status_wire ${catkin_LIBRARIES})
    add_dependencies(test_mission_status_wire ${catkin_EXPORTED_TARGETS})
  endif()

  catkin_add_gtest(test_safety_monitor
    test/test_safety_monitor.cpp
    src/safety_monitor.cpp
    src/safety_requirements.cpp
  )
  if(TARGET test_safety_monitor)
    target_link_libraries(test_safety_monitor ${catkin_LIBRARIES})
    add_dependencies(test_safety_monitor ${catkin_EXPORTED_TARGETS})
  endif()
endif()

install(TARGETS
  controller_node
  inspection_mission_fsm_node
  safety_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
)
install(DIRECTORY config launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

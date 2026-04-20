cmake_minimum_required(VERSION 3.8)
project(g1_mujoco_bridge)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(unitree_sdk2 QUIET)
find_package(unitree_go_msg QUIET)

add_executable(g1_mujoco_bridge
  src/g1_mujoco_bridge_node.cpp
)

ament_target_dependencies(g1_mujoco_bridge
  rclcpp
  geometry_msgs
  sensor_msgs
  std_msgs
)

if(unitree_go_msg_FOUND)
  ament_target_dependencies(g1_mujoco_bridge unitree_go_msg)
  target_compile_definitions(g1_mujoco_bridge PRIVATE HAVE_UNITREE_GO_MSG)
else()
  message(WARNING "unitree_go_msg khong tim thay - su dung mock LowCmd")
  target_compile_definitions(g1_mujoco_bridge PRIVATE UNITREE_GO_MSG_MOCK)
endif()

if(unitree_sdk2_FOUND)
  target_link_libraries(g1_mujoco_bridge unitree_sdk2::unitree_sdk2)
else()
  message(WARNING "Unitree SDK v2 khong tim thay - su dung mock simulation mode")
  target_compile_definitions(g1_mujoco_bridge PRIVATE UNITREE_SDK_MOCK)
endif()

install(TARGETS
  g1_mujoco_bridge
  DESTINATION lib/${PROJECT_NAME}
)

install(
  PROGRAMS
    scripts/monitor_gui.py
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()

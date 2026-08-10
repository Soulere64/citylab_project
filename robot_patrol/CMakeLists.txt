cmake_minimum_required(VERSION 3.8)
project(robot_patrol)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(custom_interfaces REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)


# --- Checkpoint 5: standalone patrol node ---
add_executable(patrol src/patrol.cpp)
ament_target_dependencies(patrol rclcpp geometry_msgs sensor_msgs)

# --- Checkpoint 6: direction service server ---
add_executable(direction_service src/direction_service.cpp)
ament_target_dependencies(direction_service rclcpp sensor_msgs custom_interfaces)

# --- Checkpoint 6: patrol node using the service ---
add_executable(patrol_with_service src/patrol_with_service.cpp)
ament_target_dependencies(patrol_with_service
  rclcpp geometry_msgs sensor_msgs custom_interfaces)



add_executable(test_service src/test_service.cpp)
ament_target_dependencies(test_service rclcpp sensor_msgs custom_interfaces)

rosidl_generate_interfaces(${PROJECT_NAME}
  "action/GoToPose.action"
  DEPENDENCIES geometry_msgs
)

add_executable(go_to_pose_action src/go_to_pose_action.cpp)
ament_target_dependencies(go_to_pose_action
  rclcpp rclcpp_action geometry_msgs nav_msgs tf2 tf2_geometry_msgs)

rosidl_get_typesupport_target(cpp_typesupport_target
  ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(go_to_pose_action "${cpp_typesupport_target}")

install(TARGETS
  patrol
  direction_service
  patrol_with_service
  test_service
  go_to_pose_action
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  rviz
  DESTINATION share/${PROJECT_NAME}
)

ament_export_dependencies(rosidl_default_runtime)

ament_package()
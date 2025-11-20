cmake_minimum_required(VERSION 3.10.2)
project(dsr_moveit_config_m1013)
find_package(ament_cmake REQUIRED)

find_package(moveit_core REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)

ament_package()

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME}
  PATTERN "setup_assistant.launch" EXCLUDE)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(FILES .setup_assistant DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/jacobian_publisher.py DESTINATION lib/${PROJECT_NAME})#syf 加的


add_executable(jacob src/jacob.cpp)
ament_target_dependencies(jacob rclcpp moveit_core moveit_ros_planning_interface)
install(TARGETS
  jacob
  DESTINATION lib/${PROJECT_NAME}
)

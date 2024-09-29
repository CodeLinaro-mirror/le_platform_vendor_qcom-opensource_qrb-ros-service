cmake_minimum_required(VERSION 3.8)
project(qrb_ros_robot_arm_service)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# find dependencies
find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

include_directories(
  ${PROJECT_SOURCE_DIR}/include/${PROJECT_NAME}
)

ament_auto_add_library(${PROJECT_NAME} SHARED
  src/topic/laser_subscriber.cpp
  src/topic/system_status_subscriber.cpp
  src/service/manipulator_control_client.cpp
  src/service/arm_manual_control_server.cpp
  src/service/arm_record_playback_file_server.cpp
  src/service/pose_compensation_file_server.cpp
  src/action/arm_record_playback_action_server.cpp
  src/action/motion_service_caller_action_client.cpp
  src/action/pose_compensation_action_server.cpp
)

ament_target_dependencies(${PROJECT_NAME} 
  rclcpp
  rclcpp_action
  qrb_ros_manipulator_msgs
  qrb_ros_robot_arm_service_msgs
)

target_link_libraries(${PROJECT_NAME} qrb_robot_arm_manager)

rclcpp_components_register_nodes(${PROJECT_NAME}
  "qrb_ros::arm_service::LaserSubscriber"
  "qrb_ros::arm_service::SyetemStatusSubscriber"
  "qrb_ros::arm_service::ManipulatorControlClient"
  "qrb_ros::arm_service::ArmManualControlServer"
  "qrb_ros::arm_service::ArmRecordPlaybackFileServer"
  "qrb_ros::arm_service::PoseCompensationFileServer"
  "qrb_ros::arm_service::ArmRecordPlaybackActionServer"
  "qrb_ros::arm_service::MotionServiceCallerActionClient"
  "qrb_ros::arm_service::PoseCompensationActionServer" 
)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  LIBRARY DESTINATION lib
)

install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_auto_package()

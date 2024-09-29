cmake_minimum_required(VERSION 3.8)
project(qrb_ros_arm_service)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -std=c++17)
endif()

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(glog REQUIRED)
find_package(PCL REQUIRED )
find_package(OpenCV REQUIRED)
find_package(qrb_arm_manager REQUIRED)
find_package(qrb_ros_manipulator_msgs REQUIRED)
find_package(qrb_ros_arm_service_msgs REQUIRED)
find_package(qrb_ros_motion_msgs REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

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
  ${PROJECT_SOURCE_DIR}/include/qrb_ros_arm_service
)

add_library(${PROJECT_NAME} SHARED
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

SET_TARGET_PROPERTIES(${PROJECT_NAME} PROPERTIES VERSION 1.0.0 SOVERSION 1)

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

ament_target_dependencies(${PROJECT_NAME}
  rclcpp
  rclcpp_action
  rclcpp_components
  geometry_msgs
  sensor_msgs
  qrb_arm_manager
  qrb_ros_manipulator_msgs
  qrb_ros_arm_service_msgs
  qrb_ros_motion_msgs
  glog
  PCL
  OpenCV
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

ament_package()

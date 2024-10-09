cmake_minimum_required(VERSION 3.8)
project(qrb_ros_arm_service_msgs)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/ArmServiceCheckFile.srv"
  "srv/ArmServiceSaveDeleteFile.srv"
  "action/ArmServiceRecord.action"
  "action/ArmServicePlayback.action"
  "action/ArmServicePoseCompensation.action"
  DEPENDENCIES std_msgs)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()


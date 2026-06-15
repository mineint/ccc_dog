cmake_minimum_required(VERSION 3.5)
project(usb2can_ros)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

set(USB2CAN_ROS_WORKSPACE_DIR "")
set(USB2CAN_ROS_WORKSPACE_HINTS
  "${CMAKE_CURRENT_SOURCE_DIR}/../../.."
  "${CMAKE_CURRENT_SOURCE_DIR}/../.."
)
foreach(workspace_hint IN LISTS USB2CAN_ROS_WORKSPACE_HINTS)
  get_filename_component(candidate_workspace_dir "${workspace_hint}" ABSOLUTE)
  if(EXISTS "${candidate_workspace_dir}/src")
    set(USB2CAN_ROS_WORKSPACE_DIR "${candidate_workspace_dir}")
    break()
  endif()
endforeach()

if(NOT USB2CAN_ROS_WORKSPACE_DIR)
  message(FATAL_ERROR "Failed to infer workspace root from ${CMAKE_CURRENT_SOURCE_DIR}")
endif()

set(USB2CAN_ROS_SDK_DIR "${USB2CAN_ROS_WORKSPACE_DIR}/SDK")
find_path(USB2CAN_ROS_INCLUDE_DIR
  NAMES usb_can.h
  HINTS
    /usr/local/include
    ${USB2CAN_ROS_SDK_DIR}
)
find_library(USB2CAN_ROS_SHARED_LIBRARY
  NAMES usb_can libusb_can.so
  HINTS
    /usr/local/lib
    ${USB2CAN_ROS_SDK_DIR}
)

if(NOT USB2CAN_ROS_INCLUDE_DIR)
  message(FATAL_ERROR "Missing usb_can.h. Install the SDK to /usr/local/include or provide ${USB2CAN_ROS_SDK_DIR}/usb_can.h")
endif()

if(NOT USB2CAN_ROS_SHARED_LIBRARY)
  message(FATAL_ERROR "Missing libusb_can.so. Install the SDK to /usr/local/lib or provide ${USB2CAN_ROS_SDK_DIR}/libusb_can.so")
endif()

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/MotorCommand.msg"
  "msg/MotorState.msg"
  DEPENDENCIES std_msgs
)

include_directories(
  include
  ${USB2CAN_ROS_INCLUDE_DIR}
)

add_executable(quadruped_motor_node
  src/Tangair_usb2can.cpp
  src/quadruped_motor_node.cpp
)

ament_target_dependencies(quadruped_motor_node
  rclcpp
  std_msgs
  std_srvs
)

target_link_libraries(quadruped_motor_node
  ${USB2CAN_ROS_SHARED_LIBRARY}
)

rosidl_target_interfaces(quadruped_motor_node
  ${PROJECT_NAME} "rosidl_typesupport_cpp"
)

target_compile_features(quadruped_motor_node PUBLIC cxx_std_17)

install(TARGETS quadruped_motor_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

install(FILES ${USB2CAN_ROS_SHARED_LIBRARY}
  DESTINATION lib
)

ament_export_dependencies(rosidl_default_runtime)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()

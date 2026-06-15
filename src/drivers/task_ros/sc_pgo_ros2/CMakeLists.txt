cmake_minimum_required(VERSION 3.10)
project(sc_pgo_ros2)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_SUPPRESS_DEVELOPER_WARNINGS ON)

# 策略设置（静默三方库内部CMake警告）
if(POLICY CMP0074)
  cmake_policy(SET CMP0074 NEW)
endif()
if(POLICY CMP0144)
  set(CMAKE_POLICY_DEFAULT_CMP0144 NEW)
endif()
if(POLICY CMP0167)
  set(CMAKE_POLICY_DEFAULT_CMP0167 NEW)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io filters)

# 添加Eigen
find_package(Eigen3 REQUIRED)

# 添加GTSAM
find_package(GTSAM REQUIRED)

# 添加OpenCV
find_package(OpenCV REQUIRED)

# GTSAM策略
if(POLICY CMP0167)
  cmake_policy(SET CMP0167 NEW)
endif()

# ScanContext库
add_library(scan_context_lib src/Scancontext.cpp)
target_include_directories(scan_context_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${PCL_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
)
target_link_libraries(scan_context_lib ${PCL_LIBRARIES} ${OpenCV_LIBS})
ament_target_dependencies(scan_context_lib cv_bridge pcl_conversions)

# SC-PGO节点
add_executable(sc_pgo_node src/sc_pgo_node.cpp)
target_include_directories(sc_pgo_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${PCL_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
  ${GTSAM_INCLUDE_DIRS}
)
ament_target_dependencies(sc_pgo_node
  rclcpp
  std_msgs
  sensor_msgs
  nav_msgs
  geometry_msgs
  tf2_ros
  pcl_conversions
  visualization_msgs
  cv_bridge
)
target_link_libraries(sc_pgo_node 
  ${PCL_LIBRARIES} 
  scan_context_lib
  gtsam
)

install(TARGETS sc_pgo_node scan_context_lib
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch/)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()

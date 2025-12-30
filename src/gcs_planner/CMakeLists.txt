cmake_minimum_required(VERSION 3.8)
project(gcs_planner)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(Eigen3 REQUIRED)

# Find Ceres and glog (glog is a dependency of Ceres)
find_package(Ceres REQUIRED)
find_package(glog REQUIRED)  # Explicitly link glog to fix LogMessageFatal errors

add_executable(gcs_planner_node 
  src/gcs_planner_node.cpp 
  src/gcs_optimizer.cpp 
  src/corridor_builder.cpp
)

target_link_libraries(gcs_planner_node
  ${CERES_LIBRARIES}
  glog::glog  # Fixes all google::LogMessageFatal errors
  Eigen3::Eigen
)

ament_target_dependencies(gcs_planner_node 
  rclcpp 
  nav_msgs 
  geometry_msgs
  visualization_msgs
  tf2
  tf2_ros
)

target_include_directories(gcs_planner_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${EIGEN3_INCLUDE_DIRS}
)

install(TARGETS gcs_planner_node DESTINATION lib/${PROJECT_NAME})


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

ament_package()

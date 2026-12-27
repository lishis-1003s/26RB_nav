cmake_minimum_required(VERSION 3.8)
project(patrol)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

add_executable(patrol_next src/patrol_next.cpp)
ament_target_dependencies(patrol_next rclcpp nav2_msgs rclcpp_action tf2_ros tf2_geometry_msgs)


add_executable(patrol_node1 src/patrol.cpp)
ament_target_dependencies(patrol_node1 rclcpp nav2_msgs rclcpp_action)

add_executable(pat_node src/pat.cpp)
ament_target_dependencies(pat_node rclcpp nav2_msgs rclcpp_action tf2_ros tf2_geometry_msgs)

install(TARGETS
  patrol_node1
  patrol_next
  pat_node
  DESTINATION lib/${PROJECT_NAME}
)

# 安装消息目录
install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}
)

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

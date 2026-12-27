cmake_minimum_required(VERSION 3.8)
project(chuankou)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(serial REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rosidl_default_runtime REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(nav2_map_server REQUIRED)
find_package(nav2_navfn_planner REQUIRED)
find_package(tf2 REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(actionlib_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(rosidl_generator_cpp REQUIRED)
find_package(rosidl_runtime_cpp REQUIRED)
find_package(tf2_geometry_msgs)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/STM32data.msg"
  "msg/ROSdata.msg"
  "msg/AngleData.msg"
  DEPENDENCIES builtin_interfaces std_msgs geometry_msgs nav2_msgs
)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)
include_directories(
  ${CMAKE_CURRENT_BINARY_DIR}
  ${CMAKE_CURRENT_BINARY_DIR}/rosidl_generator_cpp
  ${ament_cmake_INCLUDE_DIRS}
  ${rclcpp_INCLUDE_DIRS}
  ${rosidl_default_runtime_INCLUDE_DIRS}
  ${std_msgs_INCLUDE_DIRS}
  ${Boost_INCLUDE_DIRS}
)

# 添加可执行文件
add_executable(uart_node1 src/uart1.cpp)
add_executable(setpose src/setpose.cpp)

# 链接依赖项
ament_target_dependencies(
  uart_node1
  rclcpp
  sensor_msgs
  std_msgs
  pcl_conversions
  tf2
  tf2_ros
  tf2_geometry_msgs
  nav2_msgs
  geometry_msgs
  actionlib_msgs
  builtin_interfaces
  message_filters 
  serial
) 

ament_target_dependencies(setpose rclcpp geometry_msgs tf2_ros)

# 显式链接生成的消息支持库
target_link_libraries(uart_node1
  ${rosidl_generate_interfaces_cpp_LIBRARIES}  # 确保链接生成的消息库
  chuankou__rosidl_typesupport_cpp         # 自定义消息的类型支持库
)

# 为特定目标添加包含目录
target_include_directories(uart_node1 SYSTEM PRIVATE /usr/include)


# 安装可执行文件
install(TARGETS setpose
  DESTINATION lib/${PROJECT_NAME})

install(TARGETS
  uart_node1
  DESTINATION lib/${PROJECT_NAME}
)

# 安装消息目录
install(DIRECTORY
  msg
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

cmake_minimum_required(VERSION 3.8)
project(uart_ws)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rm_interfaces REQUIRED)
find_package(serial REQUIRED)
find_package(geometry_msgs REQUIRED) 

# 
add_executable(uart_receiver_node src/uart_receiver.cpp)
ament_target_dependencies(uart_receiver_node
 rclcpp std_msgs rm_interfaces serial geometry_msgs tf2 tf2_ros tf2_geometry_msgs )


# 
add_executable(test_publisher_node src/test_publisher.cpp)
ament_target_dependencies(test_publisher_node
  rclcpp std_msgs rm_interfaces serial geometry_msgs tf2 tf2_ros tf2_geometry_msgs )

add_executable(uart1_node src/uart1.cpp)
ament_target_dependencies(uart1_node
 rclcpp std_msgs rm_interfaces serial geometry_msgs tf2 tf2_ros tf2_geometry_msgs )


add_executable(setpose_node src/setpose.cpp)
ament_target_dependencies(setpose_node
  rclcpp std_msgs rm_interfaces serial geometry_msgs tf2 tf2_ros tf2_geometry_msgs )

install(TARGETS
  uart_receiver_node
  test_publisher_node
  uart1_node 
  setpose_node
  DESTINATION lib/${PROJECT_NAME}
)

# 安装launch文件
install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}
)


if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
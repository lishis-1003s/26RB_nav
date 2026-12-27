cmake_minimum_required(VERSION 3.8)
project(velocity_filter_node)

# 设置C++标准
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 查找依赖包
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

# 添加可执行文件
add_executable(velocity_filter_node src/velocity_filter_node.cpp)

# 添加依赖
ament_target_dependencies(velocity_filter_node 
    rclcpp 
    geometry_msgs 
    tf2 
    tf2_ros
)

# 安装可执行文件
install(TARGETS velocity_filter_node
    DESTINATION lib/${PROJECT_NAME}
)

# 安装启动文件
install(DIRECTORY launch/
    DESTINATION share/${PROJECT_NAME}
)

ament_package()
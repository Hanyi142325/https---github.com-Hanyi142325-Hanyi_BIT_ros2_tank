cmake_minimum_required(VERSION 3.8)
project(commun_cpp_pkg)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 查找依赖
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

# 添加可执行文件
add_executable(chassis_node_cpp src/chassis_node.cpp)

# 设置包含目录
target_include_directories(chassis_node_cpp PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

# 链接库
ament_target_dependencies(chassis_node_cpp
  rclcpp
  geometry_msgs
  nav_msgs
  std_msgs
  sensor_msgs
)

# 安装规则
install(TARGETS chassis_node_cpp
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include/
  DESTINATION include)

ament_package()
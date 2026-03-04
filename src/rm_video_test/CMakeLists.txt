cmake_minimum_required(VERSION 3.8)
project(rm_video_test)

# 设置默认C++标准
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

# 查找依赖项
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)
find_package(yaml-cpp REQUIRED)

# 添加可执行文件
add_executable(rm_video_test 
  src/video_test.cpp
)

# 链接依赖库
target_include_directories(rm_video_test PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(rm_video_test
  rclcpp
  sensor_msgs
  cv_bridge
  OpenCV
)

target_link_libraries(rm_video_test
  yaml-cpp
)

# 安装可执行文件
install(TARGETS rm_video_test
  DESTINATION lib/${PROJECT_NAME})

# 导出依赖
ament_package()
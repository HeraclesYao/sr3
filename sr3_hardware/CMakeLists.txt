cmake_minimum_required(VERSION 3.10)
project(sr3_hardware)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(controller_manager REQUIRED)
find_package(pluginlib REQUIRED)
find_package(sensor_msgs REQUIRED)

# 添加机械臂接口相关的依赖包
find_package(mercury_interface REQUIRED)
find_package(amit_interface REQUIRED)

# 查找jsoncpp库
find_package(PkgConfig REQUIRED)
pkg_check_modules(JSONCPP jsoncpp)

# 创建硬件接口库
add_library(sr3_hardware SHARED
  src/sr3_hardware_interface.cpp
)

target_include_directories(sr3_hardware PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

# 添加jsoncpp包含目录
if(JSONCPP_FOUND)
  target_include_directories(sr3_hardware PUBLIC ${JSONCPP_INCLUDE_DIRS})
  target_link_libraries(sr3_hardware ${JSONCPP_LIBRARIES})
endif()

ament_target_dependencies(sr3_hardware
  rclcpp
  rclcpp_lifecycle
  hardware_interface
  controller_manager
  pluginlib
  sensor_msgs
  mercury_interface
  amit_interface
)

# 注册插件
pluginlib_export_plugin_description_file(hardware_interface sr3_hardware.xml)

install(TARGETS sr3_hardware
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include
)

install(FILES sr3_hardware.xml
  DESTINATION share/${PROJECT_NAME}
)

# 安装硬件接口插件描述文件到硬件接口目录
install(FILES sr3_hardware.xml
  DESTINATION share/hardware_interface
)

# 安装启动文件到launch子目录
install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

# 安装配置文件到config子目录
install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
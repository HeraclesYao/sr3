cmake_minimum_required(VERSION 3.10)
project(XMS3_R580_W4G3B1C_description)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)


install(
  DIRECTORY launch meshes urdf rviz
  DESTINATION share/${PROJECT_NAME}
)


if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()

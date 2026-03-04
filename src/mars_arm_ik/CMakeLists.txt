cmake_minimum_required(VERSION 3.8)
project(mars_arm_ik)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)


add_executable(mars_arm_ik_node src/mars_arm_ik_node.cpp)
ament_target_dependencies(mars_arm_ik_node rclcpp geometry_msgs sensor_msgs)

ament_target_dependencies(mars_arm_ik_node rclcpp geometry_msgs sensor_msgs)

install(TARGETS mars_arm_ik_node
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)
ament_package()

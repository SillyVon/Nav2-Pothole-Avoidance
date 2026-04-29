cmake_minimum_required(VERSION 3.5)
project(pothole_detection_ros2_pkg)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/potholebbox.msg"
)
ament_package()

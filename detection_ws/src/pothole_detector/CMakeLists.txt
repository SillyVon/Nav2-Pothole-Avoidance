cmake_minimum_required(VERSION 3.5)
project(pothole_detector)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
)
ament_package()

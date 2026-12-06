cmake_minimum_required(VERSION 3.10)
project(mio_msgs)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
# rosidl_generator_rs is a core generator on Lyrical, so this also makes the Rust types the gateway
# reads through ros-env.
rosidl_generate_interfaces(${PROJECT_NAME} "srv/GrantView.srv")
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
ament_export_dependencies(rosidl_default_runtime)
ament_package()

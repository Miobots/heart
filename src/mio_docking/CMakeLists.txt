cmake_minimum_required(VERSION 3.12)
project(mio_docking)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(action_msgs REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(nlohmann_json REQUIRED)

set(MSGS ${nav2_msgs_TARGETS} ${sensor_msgs_TARGETS} ${std_msgs_TARGETS} ${std_srvs_TARGETS}
         ${diagnostic_msgs_TARGETS} ${action_msgs_TARGETS} ${lifecycle_msgs_TARGETS})

# Docking with its failure ladder, and the low-battery return (H6.1/H6.3, SIM.H9).
add_executable(mio_power src/mio_power.cpp)
target_link_libraries(mio_power rclcpp::rclcpp rclcpp_action::rclcpp_action ${MSGS} yaml-cpp::yaml-cpp)

# Patrol (H9.1). Here rather than in a package of its own because docking pre-empts it.
add_executable(mio_patrol src/mio_patrol.cpp)
target_link_libraries(mio_patrol rclcpp::rclcpp rclcpp_action::rclcpp_action ${MSGS} nlohmann_json::nlohmann_json)

target_compile_features(mio_power PRIVATE cxx_std_17)
target_compile_features(mio_patrol PRIVATE cxx_std_17)
install(TARGETS mio_power mio_patrol DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/sim_checks.sh DESTINATION lib/${PROJECT_NAME})
ament_package()

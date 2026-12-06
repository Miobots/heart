cmake_minimum_required(VERSION 3.10)
project(mio_media)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(mio_msgs REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgcodecs)

add_executable(mjpeg_server src/mjpeg_server.cpp)
target_compile_features(mjpeg_server PRIVATE cxx_std_17)
target_link_libraries(mjpeg_server
  rclcpp::rclcpp
  ${sensor_msgs_TARGETS}
  ${mio_msgs_TARGETS}
  cv_bridge::cv_bridge
  opencv_core opencv_imgcodecs
)

install(TARGETS mjpeg_server DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/stream_proof.sh DESTINATION lib/${PROJECT_NAME})

ament_package()

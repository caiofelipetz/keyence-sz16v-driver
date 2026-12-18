cmake_minimum_required(VERSION 3.16)
project(keyence_sz16v_ros)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(LIBUSB REQUIRED libusb-1.0)

add_executable(keyence_sz16v_node src/keyence_sz16v_node.cpp)
target_include_directories(keyence_sz16v_node PRIVATE ${LIBUSB_INCLUDE_DIRS})
target_link_libraries(keyence_sz16v_node
  rclcpp::rclcpp
  ${sensor_msgs_TARGETS}
  ${LIBUSB_LIBRARIES}
)

install(TARGETS
  keyence_sz16v_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()

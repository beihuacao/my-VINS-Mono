cmake_minimum_required(VERSION 3.8)
project(vio_data_sync)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(imu_frontend REQUIRED)
find_package(vio_interfaces REQUIRED)

add_executable(data_sync_node
  src/main.cpp
  src/data_sync_node.cpp
  src/imu_frontend_processor.cpp
)

target_include_directories(data_sync_node PRIVATE
  include
)

install(
  DIRECTORY include/
  DESTINATION include
)

target_compile_features(data_sync_node PUBLIC cxx_std_17)
ament_target_dependencies(
  data_sync_node
  rclcpp
  sensor_msgs
  imu_frontend
  vio_interfaces
)

install(TARGETS data_sync_node
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME})

ament_package()

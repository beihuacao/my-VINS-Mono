cmake_minimum_required(VERSION 3.8)
project(imu_frontend)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)

add_library(imu_frontend
  src/imu_interpolation.cpp
  src/imu_math.cpp
  src/imu_state_propagation.cpp
  src/imu_preintegration.cpp
  src/imu_residual.cpp
  src/imu_sequence_preintegration.cpp
)

target_compile_features(imu_frontend PUBLIC cxx_std_17)

target_include_directories(imu_frontend PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_link_libraries(imu_frontend PUBLIC Eigen3::Eigen)



install(
  DIRECTORY include/
  DESTINATION include
)

install(
  DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

install(
  TARGETS imu_frontend
  EXPORT export_imu_frontend
)

ament_export_targets(export_imu_frontend HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3)


ament_package()

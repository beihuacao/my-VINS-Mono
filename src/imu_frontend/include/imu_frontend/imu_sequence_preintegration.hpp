#pragma once

#include <vector>

#include <Eigen/Core>

#include "imu_frontend/imu_measurement.hpp"
#include "imu_frontend/imu_parameters.hpp"
#include "imu_frontend/imu_preintegration.hpp"

namespace imu_frontend
{

// 对包含起点和终点的完整IMU序列执行预积分。
//
// measurements:
//
//   [boundary_i, interior..., boundary_j]
//
// 返回的预积分对象覆盖图像时刻i到图像时刻j。
ImuPreintegration preintegrate_imu_sequence(
    const std::vector<ImuMeasurement>& measurements,
    const Eigen::Vector3d& accelerometer_bias,
    const Eigen::Vector3d& gyroscope_bias,
    const ImuParameters& parameters);

}  // namespace imu_frontend
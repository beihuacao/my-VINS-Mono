#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace imu_frontend
{

Eigen::Matrix3d skew_symmetric(
    const Eigen::Vector3d& vector);

Eigen::Quaterniond delta_quaternion(
    const Eigen::Vector3d& rotation_vector);

}  // namespace imu_frontend
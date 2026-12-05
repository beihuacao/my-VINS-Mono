#include "imu_frontend/imu_math.hpp"

namespace imu_frontend
{

Eigen::Matrix3d skew_symmetric(
    const Eigen::Vector3d& vector)
{
    Eigen::Matrix3d matrix;

    matrix << 0.0, -vector.z(), vector.y(),
              vector.z(), 0.0, -vector.x(),
              -vector.y(), vector.x(), 0.0;

    return matrix;
}

Eigen::Quaterniond delta_quaternion(
    const Eigen::Vector3d& rotation_vector)
{
    Eigen::Quaterniond quaternion;

    quaternion.w() = 1.0;
    quaternion.x() = 0.5 * rotation_vector.x();
    quaternion.y() = 0.5 * rotation_vector.y();
    quaternion.z() = 0.5 * rotation_vector.z();

    return quaternion;
}

}  // namespace imu_frontend
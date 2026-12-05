#include "imu_frontend/imu_sequence_preintegration.hpp"

#include <stdexcept>

namespace imu_frontend
{

ImuPreintegration preintegrate_imu_sequence(
    const std::vector<ImuMeasurement>& measurements,
    const Eigen::Vector3d& accelerometer_bias,
    const Eigen::Vector3d& gyroscope_bias,
    const ImuParameters& parameters)
{
    if (measurements.size() < 2) {
        throw std::invalid_argument(
            "IMU preintegration requires at least "
            "two measurements");
    }

    ImuPreintegration preintegration(
        measurements.front(),
        accelerometer_bias,
        gyroscope_bias,
        parameters);

    for (std::size_t index = 1;
         index < measurements.size();
         ++index) {
        preintegration.integrate(
            measurements[index]);
    }

    return preintegration;
}

}  // namespace imu_frontend
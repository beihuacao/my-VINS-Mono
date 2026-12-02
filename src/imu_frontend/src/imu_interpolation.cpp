#include "imu_frontend/imu_interpolation.hpp"

#include <stdexcept>

namespace imu_frontend
{

ImuMeasurement interpolate_imu_measurement(
    const ImuMeasurement& before,
    const ImuMeasurement& after,
    std::int64_t target_timestamp_ns)
{
    if (after.timestamp_ns <= before.timestamp_ns) {
        throw std::invalid_argument(
            "IMU interpolation timestamps must increase");
    }

    if (target_timestamp_ns < before.timestamp_ns ||
        target_timestamp_ns > after.timestamp_ns) {
        throw std::invalid_argument(
            "IMU interpolation target is outside interval");
    }

    if (target_timestamp_ns == before.timestamp_ns) {
        return before;
    }

    if (target_timestamp_ns == after.timestamp_ns) {
        return after;
    }

    const double alpha = 
        static_cast<double>(target_timestamp_ns - before.timestamp_ns) / 
        static_cast<double>(after.timestamp_ns - before.timestamp_ns);

    ImuMeasurement result;
    result.timestamp_ns = target_timestamp_ns;

    result.acceleration = (1 - alpha) * before.acceleration + alpha * after.acceleration;
    result.angular_velocity = (1 - alpha) * before.angular_velocity + alpha * after.angular_velocity;

    return result;
}

}  // namespace imu_frontend
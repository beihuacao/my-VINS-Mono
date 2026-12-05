#include "imu_frontend/imu_state_propagation.hpp"

#include <stdexcept>

#include "imu_frontend/imu_math.hpp"

namespace imu_frontend
{

ImuState propagate_imu_state_midpoint(
    const ImuState& state_before,
    const ImuMeasurement& measurement_before,
    const ImuMeasurement& measurement_after,
    const Eigen::Vector3d& gravity_world)
{
    if (!state_before.all_finite()) {
        throw std::invalid_argument(
            "IMU state contains non-finite values");
    }

    if (!measurement_before.acceleration.allFinite() ||
        !measurement_before.angular_velocity.allFinite() ||
        !measurement_after.acceleration.allFinite() ||
        !measurement_after.angular_velocity.allFinite()) {
        throw std::invalid_argument(
            "IMU measurement contains non-finite values");
    }

    if (!gravity_world.allFinite()) {
        throw std::invalid_argument(
            "Gravity vector contains non-finite values");
    }

    const std::int64_t interval_ns =
        measurement_after.timestamp_ns -
        measurement_before.timestamp_ns;

    if (interval_ns <= 0) {
        throw std::invalid_argument(
            "IMU measurement timestamps must increase");
    }

    if (state_before.timestamp_ns !=
        measurement_before.timestamp_ns) {
        throw std::invalid_argument(
            "IMU state timestamp must match interval start");
    }

    const double delta_time =
        static_cast<double>(interval_ns) * 1e-9;

    const Eigen::Matrix3d rotation_before =
        state_before.rotation_world_body();

    const Eigen::Vector3d angular_velocity_midpoint =
        0.5 *
            (measurement_before.angular_velocity +
             measurement_after.angular_velocity) -
        state_before.gyroscope_bias;

    const Eigen::Quaterniond orientation_after =
        (state_before.orientation_world_body *
         delta_quaternion(
             angular_velocity_midpoint * delta_time))
            .normalized();

    const Eigen::Matrix3d rotation_after =
        orientation_after.toRotationMatrix();

    const Eigen::Vector3d acceleration_world_before =
        rotation_before *
            (measurement_before.acceleration -
             state_before.accelerometer_bias) -
        gravity_world;

    const Eigen::Vector3d acceleration_world_after =
        rotation_after *
            (measurement_after.acceleration -
             state_before.accelerometer_bias) -
        gravity_world;

    const Eigen::Vector3d acceleration_world_midpoint =
        0.5 *
        (acceleration_world_before +
         acceleration_world_after);

    ImuState state_after = state_before;

    state_after.timestamp_ns =
        measurement_after.timestamp_ns;

    state_after.position_world_body =
        state_before.position_world_body +
        state_before.velocity_world * delta_time +
        0.5 * acceleration_world_midpoint *
            delta_time * delta_time;

    state_after.orientation_world_body =
        orientation_after;

    state_after.velocity_world =
        state_before.velocity_world +
        acceleration_world_midpoint * delta_time;

    // 在一次确定性状态传播中，偏置保持不变。
    // 偏置随机游走会在协方差传播中处理。
    state_after.accelerometer_bias =
        state_before.accelerometer_bias;

    state_after.gyroscope_bias =
        state_before.gyroscope_bias;

    return state_after;
}

}  // namespace imu_frontend
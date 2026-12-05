#include "vio_data_sync/imu_frontend_processor.hpp"

#include <chrono>
#include <stdexcept>
#include <utility>

#include "imu_frontend/imu_residual.hpp"
#include "imu_frontend/imu_sequence_preintegration.hpp"

namespace vio_data_sync
{

ImuFrontendProcessor::ImuFrontendProcessor(
    imu_frontend::ImuParameters parameters,
    rclcpp::Logger logger)
    : parameters_(std::move(parameters)),
      logger_(std::move(logger))
{
    parameters_.validate();
}

void ImuFrontendProcessor::process(
    const SynchronizedMeasurement& measurement)
{
    if (measurement.imus.size() < 2) {
        throw std::invalid_argument(
            "Synchronized interval contains fewer "
            "than two IMU measurements");
    }

    const auto start_time =
        std::chrono::steady_clock::now();

    const imu_frontend::ImuPreintegration preintegration =
        imu_frontend::preintegrate_imu_sequence(
            measurement.imus,
            accelerometer_bias_,
            gyroscope_bias_,
            parameters_);

    if (preintegration.start_timestamp_ns() !=
        measurement.start_timestamp_ns) {
        throw std::runtime_error(
            "Preintegration start timestamp mismatch");
    }

    if (preintegration.end_timestamp_ns() !=
        measurement.end_timestamp_ns) {
        throw std::runtime_error(
            "Preintegration end timestamp mismatch");
    }

    if (!preintegration.delta_position().allFinite() ||
        !preintegration.delta_orientation()
             .coeffs().allFinite() ||
        !preintegration.delta_velocity().allFinite() ||
        !preintegration.jacobian().allFinite() ||
        !preintegration.covariance().allFinite()) {
        throw std::runtime_error(
            "Preintegration produced non-finite values");
    }

    // 同时检查协方差能否完成Cholesky分解。
    const imu_frontend::ImuErrorStateMatrix
        sqrt_information =
            imu_frontend::compute_imu_sqrt_information(
                preintegration);

    if (!sqrt_information.allFinite()) {
        throw std::runtime_error(
            "IMU square-root information is non-finite");
    }

    const double covariance_asymmetry =
        (
            preintegration.covariance() -
            preintegration.covariance().transpose()
        ).norm();

    const auto elapsed =
        std::chrono::steady_clock::now() -
        start_time;

    const auto elapsed_microseconds =
        std::chrono::duration_cast<
            std::chrono::microseconds>(elapsed).count();

    RCLCPP_DEBUG_STREAM(
        logger_,
        "IMU preintegration:"
            << " range=["
            << preintegration.start_timestamp_ns()
            << ", "
            << preintegration.end_timestamp_ns()
            << "]"
            << ", imu_count="
            << preintegration.measurement_count()
            << ", dt="
            << preintegration.sum_delta_time()
            << ", delta_p_norm="
            << preintegration.delta_position().norm()
            << ", delta_v_norm="
            << preintegration.delta_velocity().norm()
            << ", covariance_trace="
            << preintegration.covariance().trace()
            << ", covariance_asymmetry="
            << covariance_asymmetry
            << ", elapsed_us="
            << elapsed_microseconds);
}

}  // namespace vio_data_sync
#include "imu_frontend/imu_residual.hpp"

#include <Eigen/Cholesky>

#include <stdexcept>

namespace imu_frontend
{

ImuErrorStateVector compute_imu_residual(
    const ImuState& state_before,
    const ImuState& state_after,
    const ImuPreintegration& preintegration,
    const Eigen::Vector3d& gravity_world)
{
    if (!state_before.all_finite() ||
        !state_after.all_finite()) {
        throw std::invalid_argument(
            "Cannot compute IMU residual from invalid state");
    }

    if (!gravity_world.allFinite()) {
        throw std::invalid_argument(
            "Gravity vector contains non-finite values");
    }

    if (preintegration.measurement_count() < 2) {
        throw std::invalid_argument(
            "IMU residual requires an integrated interval");
    }

    if (state_before.timestamp_ns !=
        preintegration.start_timestamp_ns()) {
        throw std::invalid_argument(
            "State-before timestamp does not match "
            "preintegration start");
    }

    if (state_after.timestamp_ns !=
        preintegration.end_timestamp_ns()) {
        throw std::invalid_argument(
            "State-after timestamp does not match "
            "preintegration end");
    }

    const double delta_time =
        preintegration.sum_delta_time();

    const BiasCorrectedPreintegration corrected =
        preintegration.bias_corrected_delta(
            state_before.accelerometer_bias,
            state_before.gyroscope_bias);

    const Eigen::Quaterniond orientation_before =
        state_before.orientation_world_body.normalized();

    const Eigen::Quaterniond orientation_after =
        state_after.orientation_world_body.normalized();

    const Eigen::Matrix3d rotation_body_world =
        orientation_before
            .toRotationMatrix()
            .transpose();

    ImuErrorStateVector residual =
        ImuErrorStateVector::Zero();

    // 位置残差
    residual.segment<3>(
        ImuErrorStateIndex::position) =
        rotation_body_world *
        (
            0.5 * gravity_world *
                delta_time * delta_time +
            state_after.position_world_body -
            state_before.position_world_body -
            state_before.velocity_world * delta_time
        ) -
        corrected.delta_position;
    
    // 姿态残差
    const Eigen::Quaterniond relative_orientation =
        orientation_before.conjugate() *
        orientation_after;

    const Eigen::Quaterniond orientation_error =
        corrected.delta_orientation.conjugate() *
        relative_orientation;

    residual.segment<3>(
        ImuErrorStateIndex::rotation) =
        2.0 * orientation_error.vec();

    // 速度残差
    residual.segment<3>(
        ImuErrorStateIndex::velocity) =
        rotation_body_world *
        (
            gravity_world * delta_time +
            state_after.velocity_world -
            state_before.velocity_world
        ) -
        corrected.delta_velocity;

    // 偏置残差
    residual.segment<3>(
        ImuErrorStateIndex::accelerometer_bias) =
        state_after.accelerometer_bias -
        state_before.accelerometer_bias;

    residual.segment<3>(
        ImuErrorStateIndex::gyroscope_bias) =
        state_after.gyroscope_bias -
        state_before.gyroscope_bias;

    return residual;
}


ImuErrorStateMatrix compute_imu_sqrt_information(
    const ImuPreintegration& preintegration)
{
    if (preintegration.measurement_count() < 2) {
        throw std::invalid_argument(
            "Cannot compute IMU information matrix "
            "without an integrated interval");
    }

    const ImuErrorStateMatrix& covariance =
        preintegration.covariance();

    if (!covariance.allFinite()) {
        throw std::runtime_error(
            "IMU preintegration covariance contains "
            "non-finite values");
    }

    const Eigen::LLT<ImuErrorStateMatrix> decomposition(
        covariance);

    if (decomposition.info() != Eigen::Success) {
        throw std::runtime_error(
            "IMU preintegration covariance is not "
            "positive definite");
    }

    return decomposition.matrixL().solve(
        ImuErrorStateMatrix::Identity());
}

ImuErrorStateVector compute_whitened_imu_residual(
    const ImuState& state_before,
    const ImuState& state_after,
    const ImuPreintegration& preintegration,
    const Eigen::Vector3d& gravity_world)
{
    const ImuErrorStateVector raw_residual =
        compute_imu_residual(
            state_before,
            state_after,
            preintegration,
            gravity_world);

    const ImuErrorStateMatrix sqrt_information =
        compute_imu_sqrt_information(
            preintegration);

    return sqrt_information * raw_residual;
}

}  // namespace imu_frontend
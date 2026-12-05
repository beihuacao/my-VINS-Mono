#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <vector>

#include "imu_frontend/imu_error_state.hpp"
#include "imu_frontend/imu_parameters.hpp"
#include "imu_frontend/imu_measurement.hpp"

namespace imu_frontend
{

struct BiasCorrectedPreintegration
{
    Eigen::Vector3d delta_position{
        Eigen::Vector3d::Zero()};

    Eigen::Quaterniond delta_orientation{
        Eigen::Quaterniond::Identity()};

    Eigen::Vector3d delta_velocity{
        Eigen::Vector3d::Zero()};
};

class ImuPreintegration
{
public:
    ImuPreintegration(
        const ImuMeasurement& initial_measurement,
        const Eigen::Vector3d& accelerometer_bias,
        const Eigen::Vector3d& gyroscope_bias,
        const ImuParameters& parameters);

    // 清空已有预积分，并以新的首条IMU测量开始。
    void reset(
        const ImuMeasurement& initial_measurement,
        const Eigen::Vector3d& accelerometer_bias,
        const Eigen::Vector3d& gyroscope_bias);

    // 将下一条IMU测量积分进来。
    // 当前保存的previous_measurement_和measurement_after
    // 共同构成一个积分区间。
    void integrate(
        const ImuMeasurement& measurement_after);

    BiasCorrectedPreintegration bias_corrected_delta(
        const Eigen::Vector3d& accelerometer_bias,
        const Eigen::Vector3d& gyroscope_bias) const;

    // 保留原始IMU序列，使用新的偏置线性化点重新预积分。
    void repropagate(
        const Eigen::Vector3d& accelerometer_bias,
        const Eigen::Vector3d& gyroscope_bias);

    double sum_delta_time() const
    {
        return sum_delta_time_;
    }

    const Eigen::Vector3d& delta_position() const
    {
        return delta_position_;
    }

    const Eigen::Quaterniond& delta_orientation() const
    {
        return delta_orientation_;
    }

    const Eigen::Vector3d& delta_velocity() const
    {
        return delta_velocity_;
    }

    const Eigen::Vector3d& linearized_accelerometer_bias() const
    {
        return linearized_accelerometer_bias_;
    }

    const Eigen::Vector3d& linearized_gyroscope_bias() const
    {
        return linearized_gyroscope_bias_;
    }

    const ImuErrorStateMatrix& jacobian() const
    {
        return jacobian_;
    }

    const ImuErrorStateMatrix& covariance() const
    {
        return covariance_;
    }

    const ImuNoiseCovariance& noise_covariance() const
    {
        return noise_covariance_;
    }

    std::size_t measurement_count() const
    {
        // 包含起始测量。
        return 1 + buffered_measurements_.size();
    }

    std::int64_t start_timestamp_ns() const
    {
        return initial_measurement_.timestamp_ns;
    }

    std::int64_t end_timestamp_ns() const
    {
        return previous_measurement_.timestamp_ns;
    }

private:

    // 只执行一个IMU区间的数学积分，不操作历史缓存。
    void integrate_interval(
        const ImuMeasurement& measurement_after);

    ImuMeasurement previous_measurement_;

    double sum_delta_time_{0.0};

    Eigen::Vector3d delta_position_{
        Eigen::Vector3d::Zero()};

    Eigen::Quaterniond delta_orientation_{
        Eigen::Quaterniond::Identity()};

    Eigen::Vector3d delta_velocity_{
        Eigen::Vector3d::Zero()};

    Eigen::Vector3d linearized_accelerometer_bias_{
        Eigen::Vector3d::Zero()};

    Eigen::Vector3d linearized_gyroscope_bias_{
        Eigen::Vector3d::Zero()};

    ImuParameters parameters_;

    ImuErrorStateMatrix jacobian_{
        ImuErrorStateMatrix::Identity()};

    ImuErrorStateMatrix covariance_{
        ImuErrorStateMatrix::Zero()};

    ImuNoiseCovariance noise_covariance_{
        ImuNoiseCovariance::Zero()};


    ImuMeasurement initial_measurement_;

    std::vector<ImuMeasurement> buffered_measurements_;
};

}  // namespace imu_frontend
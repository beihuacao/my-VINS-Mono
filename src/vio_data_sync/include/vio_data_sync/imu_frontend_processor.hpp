#pragma once

#include <rclcpp/rclcpp.hpp>

#include "imu_frontend/imu_parameters.hpp"
#include "vio_data_sync/synchronized_measurement.hpp"

namespace vio_data_sync
{

class ImuFrontendProcessor
{
public:
    ImuFrontendProcessor(
        imu_frontend::ImuParameters parameters,
        rclcpp::Logger logger);

    void process(
        const SynchronizedMeasurement& measurement);

private:
    imu_frontend::ImuParameters parameters_;

    // 初始化尚未完成前，暂时使用零偏置。
    Eigen::Vector3d accelerometer_bias_{
        Eigen::Vector3d::Zero()};

    Eigen::Vector3d gyroscope_bias_{
        Eigen::Vector3d::Zero()};

    rclcpp::Logger logger_;
};

}  // namespace vio_data_sync
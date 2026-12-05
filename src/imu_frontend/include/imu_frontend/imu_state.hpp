#pragma once

#include <cstdint>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace imu_frontend
{

// IMU在某一时刻的名义状态。
//
// 坐标系约定：
// position_world_body：Body原点在World中的位置。
// orientation_world_body：将Body向量旋转到World。
// velocity_world：Body速度，用World坐标系表达。
// accelerometer_bias：用Body坐标系表达。
// gyroscope_bias：用Body坐标系表达。
struct ImuState
{
    std::int64_t timestamp_ns{0};

    Eigen::Vector3d position_world_body{
        Eigen::Vector3d::Zero()};

    Eigen::Quaterniond orientation_world_body{
        Eigen::Quaterniond::Identity()};

    Eigen::Vector3d velocity_world{
        Eigen::Vector3d::Zero()};

    Eigen::Vector3d accelerometer_bias{
        Eigen::Vector3d::Zero()};

    Eigen::Vector3d gyroscope_bias{
        Eigen::Vector3d::Zero()};

    Eigen::Matrix3d rotation_world_body() const
    {
        return orientation_world_body
            .normalized()
            .toRotationMatrix();
    }

    bool all_finite() const
    {
        return position_world_body.allFinite() &&
               orientation_world_body.coeffs().allFinite() &&
               orientation_world_body.norm() > 1e-12 &&
               velocity_world.allFinite() &&
               accelerometer_bias.allFinite() &&
               gyroscope_bias.allFinite();
    }
};

}  // namespace imu_frontend
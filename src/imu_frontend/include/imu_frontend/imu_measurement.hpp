#pragma once

#include <cstdint>
#include <Eigen/Core>

namespace imu_frontend {

struct ImuMeasurement
{
    // 使用整数纳秒保存原始时间戳，避免大时间戳转换成double 后丢失精度
    std::int64_t timestamp_ns{0};

    // IMU 坐标系下的线加速度，单位 m/s^2
    Eigen::Vector3d acceleration{Eigen::Vector3d::Zero()};

    // IMU 坐标系下的角速度， 单位 rad/s
    Eigen::Vector3d angular_velocity{Eigen::Vector3d::Zero()};

    double timestamp_seconds() const {
        return static_cast<double>(timestamp_ns) * 1e-9;
    }
}; // struct ImuMeasurement

} // namespace imu_frontend
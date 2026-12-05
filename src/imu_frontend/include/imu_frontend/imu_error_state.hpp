#pragma once

#include <cstddef>

#include <Eigen/Core>

namespace imu_frontend
{

struct ImuErrorStateIndex
{
    static constexpr std::size_t position = 0;
    static constexpr std::size_t rotation = 3;
    static constexpr std::size_t velocity = 6;
    static constexpr std::size_t accelerometer_bias = 9;
    static constexpr std::size_t gyroscope_bias = 12;
    static constexpr std::size_t size = 15;
};

// 中值积分同时使用区间起点和终点的IMU白噪声，
// 再加上两种偏置随机游走噪声。
struct ImuNoiseIndex
{
    // 区间起点加速度噪声
    static constexpr std::size_t acceleration_before = 0;
    // 区间起点角速度噪声
    static constexpr std::size_t gyroscope_before = 3;
    // 区间终点加速度噪声
    static constexpr std::size_t acceleration_after = 6;
    // 区间终点角速度噪声
    static constexpr std::size_t gyroscope_after = 9;
    // 加速度计偏置随机游走
    static constexpr std::size_t accelerometer_random_walk = 12;
    // 陀螺仪偏置随机游走
    static constexpr std::size_t gyroscope_random_walk = 15;
    static constexpr std::size_t size = 18;
};  

// 15维误差状态顺序为： \Delta x = [\Delta(p, \theta, v, ba, bg)]^T
using ImuErrorStateVector =
    Eigen::Matrix<double, ImuErrorStateIndex::size, 1>;

// 15x15 状态转移 Jacobian   Fk
// Fk 描述一个 IMU区间内， 区间起点的微小误差，会怎样影响区间终点的误差
// J_{ij} = F{i}F{i+1}F{i+2}...F{j} = J{ij}
// 起始时刻 i 的微小误差或偏置变化，最终会对图像帧 j时刻的预积分结果产生多大的影响
// 15x15 预积分协方差        Pk
using ImuErrorStateMatrix =
    Eigen::Matrix<
        double,
        ImuErrorStateIndex::size,
        ImuErrorStateIndex::size>;

// 18x18 IMU 噪声协方差     Q
using ImuNoiseCovariance =
    Eigen::Matrix<
        double,
        ImuNoiseIndex::size,
        ImuNoiseIndex::size>;

// 15x18 噪声 Jacobian
using ImuNoiseJacobian =
    Eigen::Matrix<
        double,
        ImuErrorStateIndex::size,
        ImuNoiseIndex::size>;
    
}  // namespace imu_frontend
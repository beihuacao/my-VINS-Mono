#pragma once

#include <cmath>
#include <stdexcept>

namespace imu_frontend
{

struct ImuParameters
{
    // 加速度计测量白噪声密度。
    double accelerometer_noise_density{0.0};

    // 陀螺仪测量白噪声密度。
    double gyroscope_noise_density{0.0};

    // 加速度计偏置随机游走噪声密度。
    double accelerometer_random_walk{0.0};

    // 陀螺仪偏置随机游走噪声密度。
    double gyroscope_random_walk{0.0};

    // 重力加速度大小，单位 m/s^2。
    double gravity_magnitude{9.81};

    void validate() const
    {
        if (!std::isfinite(accelerometer_noise_density) ||
            accelerometer_noise_density <= 0.0) {
            throw std::invalid_argument(
                "accelerometer_noise_density must be finite "
                "and greater than zero");
        }

        if (!std::isfinite(gyroscope_noise_density) ||
            gyroscope_noise_density <= 0.0) {
            throw std::invalid_argument(
                "gyroscope_noise_density must be finite "
                "and greater than zero");
        }

        if (!std::isfinite(accelerometer_random_walk) ||
            accelerometer_random_walk <= 0.0) {
            throw std::invalid_argument(
                "accelerometer_random_walk must be finite "
                "and greater than zero");
        }

        if (!std::isfinite(gyroscope_random_walk) ||
            gyroscope_random_walk <= 0.0) {
            throw std::invalid_argument(
                "gyroscope_random_walk must be finite "
                "and greater than zero");
        }

        if (!std::isfinite(gravity_magnitude) ||
            gravity_magnitude <= 0.0) {
            throw std::invalid_argument(
                "gravity_magnitude must be finite "
                "and greater than zero");
        }
    }
};

}  // namespace imu_frontend
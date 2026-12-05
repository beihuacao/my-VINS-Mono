#pragma once

#include <Eigen/Core>

#include "imu_frontend/imu_error_state.hpp"
#include "imu_frontend/imu_preintegration.hpp"
#include "imu_frontend/imu_state.hpp"

namespace imu_frontend
{

// 计算图像帧i与图像帧j之间的15维原始IMU残差。
//
// gravity_world沿用当前项目约定：
// 状态传播时从旋转后的加速度中减去该向量。
ImuErrorStateVector compute_imu_residual(
    const ImuState& state_before,
    const ImuState& state_after,
    const ImuPreintegration& preintegration,
    const Eigen::Vector3d& gravity_world);

// 根据预积分协方差计算平方根信息矩阵S，满足：
// S^T * S = covariance^-1
ImuErrorStateMatrix compute_imu_sqrt_information(
    const ImuPreintegration& preintegration);

// 计算经过协方差加权的IMU残差。
ImuErrorStateVector compute_whitened_imu_residual(
    const ImuState& state_before,
    const ImuState& state_after,
    const ImuPreintegration& preintegration,
    const Eigen::Vector3d& gravity_world);

}  // namespace imu_frontend
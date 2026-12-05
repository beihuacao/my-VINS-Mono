#pragma once

#include <Eigen/Core>

#include "imu_frontend/imu_measurement.hpp"
#include "imu_frontend/imu_state.hpp"

namespace imu_frontend
{

// 使用相邻两次IMU测量，对名义状态执行一次中值积分。
//
// gravity_world沿用原版VINS-Mono的定义：
// 它表示需要从旋转后的加速度测量中减去的重力向量。
// 在世界坐标系Z轴向上的约定下通常为(0, 0, 9.81)。
// 
// 状态传播：
// k时刻的(p,q,v) + 区间两端的IMU测量 + g --------> (k+1)时刻的(p,q,v)
ImuState propagate_imu_state_midpoint(
    const ImuState& state_before,
    const ImuMeasurement& measurement_before,
    const ImuMeasurement& measurement_after,
    const Eigen::Vector3d& gravity_world);

}  // namespace imu_frontend
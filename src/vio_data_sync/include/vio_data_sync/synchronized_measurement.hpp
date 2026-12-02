#pragma once

#include <cstdint>
#include <vector>

#include "imu_frontend/imu_measurement.hpp"
#include "vio_interfaces/msg/feature_frame.hpp"

namespace vio_data_sync
{

// 一幅图像及其对应的IMU区间
struct SynchronizedMeasurement
{
    // 当前区间终点对应的图像 tj
    vio_interfaces::msg::FeatureFrame::ConstSharedPtr feature_frame;

    // 上一帧和当前帧图像时间
    std::int64_t start_timestamp_ns{0};
    std::int64_t end_timestamp_ns{0};

    // 包含起点和终点测量的完整 IMU 序列
    std::vector<imu_frontend::ImuMeasurement> imus;
};  // struct SynchronizedMeasurement



} // namespace vio_data_sync
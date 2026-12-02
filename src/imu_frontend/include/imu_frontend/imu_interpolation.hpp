#pragma once

#include <cstdint>

#include "imu_frontend/imu_measurement.hpp"

namespace imu_frontend
{

ImuMeasurement interpolate_imu_measurement(
    const ImuMeasurement& before,
    const ImuMeasurement& after,
    std::int64_t target_timestamp_ns);

}  // namespace imu_frontend
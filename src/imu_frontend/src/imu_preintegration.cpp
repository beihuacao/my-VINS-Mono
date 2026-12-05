#include "imu_frontend/imu_preintegration.hpp"

#include <stdexcept>

#include "imu_frontend/imu_math.hpp"


namespace imu_frontend
{

namespace
{

ImuErrorStateMatrix compute_state_transition_jacobian(
    const double delta_time,
    const Eigen::Matrix3d& rotation_before,
    const Eigen::Matrix3d& rotation_after,
    const Eigen::Vector3d& acceleration_before_body,
    const Eigen::Vector3d& acceleration_after_body,
    const Eigen::Vector3d& angular_velocity_midpoint)
{
    const Eigen::Matrix3d identity =
        Eigen::Matrix3d::Identity();

    const Eigen::Matrix3d angular_velocity_skew =
        skew_symmetric(angular_velocity_midpoint);

    const Eigen::Matrix3d acceleration_before_skew =
        skew_symmetric(acceleration_before_body);

    const Eigen::Matrix3d acceleration_after_skew =
        skew_symmetric(acceleration_after_body);

    const double delta_time_squared =
        delta_time * delta_time;

    const double delta_time_cubed =
        delta_time_squared * delta_time;

    ImuErrorStateMatrix transition =
        ImuErrorStateMatrix::Zero();

    // 位置误差对应的矩阵块
    transition.block<3, 3>(
        ImuErrorStateIndex::position,
        ImuErrorStateIndex::position) =
        identity;

    transition.block<3, 3>(
        ImuErrorStateIndex::position,
        ImuErrorStateIndex::rotation) =
        -0.25 *
            rotation_before *
            acceleration_before_skew *
            delta_time_squared
        -0.25 *
            rotation_after *
            acceleration_after_skew *
            (identity -
             angular_velocity_skew * delta_time) *
            delta_time_squared;

    transition.block<3, 3>(
        ImuErrorStateIndex::position,
        ImuErrorStateIndex::velocity) =
        identity * delta_time;

    transition.block<3, 3>(
        ImuErrorStateIndex::position,
        ImuErrorStateIndex::accelerometer_bias) =
        -0.25 *
        (rotation_before + rotation_after) *
        delta_time_squared;

    transition.block<3, 3>(
        ImuErrorStateIndex::position,
        ImuErrorStateIndex::gyroscope_bias) =
        0.25 *
        rotation_after *
        acceleration_after_skew *
        delta_time_cubed;

    // 旋转误差对应的矩阵块
    transition.block<3, 3>(
        ImuErrorStateIndex::rotation,
        ImuErrorStateIndex::rotation) =
        identity -
        angular_velocity_skew * delta_time;

    transition.block<3, 3>(
        ImuErrorStateIndex::rotation,
        ImuErrorStateIndex::gyroscope_bias) =
        -identity * delta_time;

    // 速度误差对应的矩阵块
    transition.block<3, 3>(
        ImuErrorStateIndex::velocity,
        ImuErrorStateIndex::rotation) =
        -0.5 *
            rotation_before *
            acceleration_before_skew *
            delta_time
        -0.5 *
            rotation_after *
            acceleration_after_skew *
            (identity -
             angular_velocity_skew * delta_time) *
            delta_time;

    transition.block<3, 3>(
        ImuErrorStateIndex::velocity,
        ImuErrorStateIndex::velocity) =
        identity;

    transition.block<3, 3>(
        ImuErrorStateIndex::velocity,
        ImuErrorStateIndex::accelerometer_bias) =
        -0.5 *
        (rotation_before + rotation_after) *
        delta_time;

    transition.block<3, 3>(
        ImuErrorStateIndex::velocity,
        ImuErrorStateIndex::gyroscope_bias) =
        0.5 *
        rotation_after *
        acceleration_after_skew *
        delta_time_squared;

    // 偏置误差对应的矩阵块
    transition.block<3, 3>(
        ImuErrorStateIndex::accelerometer_bias,
        ImuErrorStateIndex::accelerometer_bias) =
        identity;

    transition.block<3, 3>(
        ImuErrorStateIndex::gyroscope_bias,
        ImuErrorStateIndex::gyroscope_bias) =
        identity;

    return transition;
}

ImuNoiseJacobian compute_noise_jacobian(
    const double delta_time,
    const Eigen::Matrix3d& rotation_before,
    const Eigen::Matrix3d& rotation_after,
    const Eigen::Vector3d& acceleration_after_body)
{
    const Eigen::Matrix3d identity =
        Eigen::Matrix3d::Identity();

    const Eigen::Matrix3d acceleration_after_skew =
        skew_symmetric(acceleration_after_body);

    const double delta_time_squared =
        delta_time * delta_time;

    const double delta_time_cubed =
        delta_time_squared * delta_time;

    ImuNoiseJacobian noise_jacobian =
        ImuNoiseJacobian::Zero();

    // 位置误差受到的噪声影响
    noise_jacobian.block<3, 3>(
        ImuErrorStateIndex::position,
        ImuNoiseIndex::acceleration_before) =
        0.25 *
        rotation_before *
        delta_time_squared;

    noise_jacobian.block<3, 3>(
        ImuErrorStateIndex::position,
        ImuNoiseIndex::gyroscope_before) =
        -0.125 *
        rotation_after *
        acceleration_after_skew *
        delta_time_cubed;

    noise_jacobian.block<3, 3>(
        ImuErrorStateIndex::position,
        ImuNoiseIndex::acceleration_after) =
        0.25 *
        rotation_after *
        delta_time_squared;

    noise_jacobian.block<3, 3>(
        ImuErrorStateIndex::position,
        ImuNoiseIndex::gyroscope_after) =
        -0.125 *
        rotation_after *
        acceleration_after_skew *
        delta_time_cubed;

    // 姿态误差受到的噪声影响
    noise_jacobian.block<3, 3>(
        ImuErrorStateIndex::rotation,
        ImuNoiseIndex::gyroscope_before) =
        0.5 * identity * delta_time;

    noise_jacobian.block<3, 3>(
        ImuErrorStateIndex::rotation,
        ImuNoiseIndex::gyroscope_after) =
        0.5 * identity * delta_time;

    // 速度误差受到的噪声影响
    noise_jacobian.block<3, 3>(
        ImuErrorStateIndex::velocity,
        ImuNoiseIndex::acceleration_before) =
        0.5 *
        rotation_before *
        delta_time;

    noise_jacobian.block<3, 3>(
        ImuErrorStateIndex::velocity,
        ImuNoiseIndex::gyroscope_before) =
        -0.25 *
        rotation_after *
        acceleration_after_skew *
        delta_time_squared;

    noise_jacobian.block<3, 3>(
        ImuErrorStateIndex::velocity,
        ImuNoiseIndex::acceleration_after) =
        0.5 *
        rotation_after *
        delta_time;

    noise_jacobian.block<3, 3>(
        ImuErrorStateIndex::velocity,
        ImuNoiseIndex::gyroscope_after) =
        -0.25 *
        rotation_after *
        acceleration_after_skew *
        delta_time_squared;

    // 偏置随机游走
    noise_jacobian.block<3, 3>(
        ImuErrorStateIndex::accelerometer_bias,
        ImuNoiseIndex::accelerometer_random_walk) =
        identity * delta_time;

    noise_jacobian.block<3, 3>(
        ImuErrorStateIndex::gyroscope_bias,
        ImuNoiseIndex::gyroscope_random_walk) =
        identity * delta_time;

    return noise_jacobian;
}

} // namespace


ImuPreintegration::ImuPreintegration(
    const ImuMeasurement& initial_measurement,
    const Eigen::Vector3d& accelerometer_bias,
    const Eigen::Vector3d& gyroscope_bias,
    const ImuParameters& parameters)
    : parameters_(parameters)
{
    parameters_.validate();

    const Eigen::Matrix3d identity =
        Eigen::Matrix3d::Identity();

    noise_covariance_.setZero();

    noise_covariance_.block<3, 3>(
        ImuNoiseIndex::acceleration_before,
        ImuNoiseIndex::acceleration_before) =
        parameters_.accelerometer_noise_density *
        parameters_.accelerometer_noise_density *
        identity;

    noise_covariance_.block<3, 3>(
        ImuNoiseIndex::gyroscope_before,
        ImuNoiseIndex::gyroscope_before) =
        parameters_.gyroscope_noise_density *
        parameters_.gyroscope_noise_density *
        identity;

    noise_covariance_.block<3, 3>(
        ImuNoiseIndex::acceleration_after,
        ImuNoiseIndex::acceleration_after) =
        parameters_.accelerometer_noise_density *
        parameters_.accelerometer_noise_density *
        identity;

    noise_covariance_.block<3, 3>(
        ImuNoiseIndex::gyroscope_after,
        ImuNoiseIndex::gyroscope_after) =
        parameters_.gyroscope_noise_density *
        parameters_.gyroscope_noise_density *
        identity;

    noise_covariance_.block<3, 3>(
        ImuNoiseIndex::accelerometer_random_walk,
        ImuNoiseIndex::accelerometer_random_walk) =
        parameters_.accelerometer_random_walk *
        parameters_.accelerometer_random_walk *
        identity;

    noise_covariance_.block<3, 3>(
        ImuNoiseIndex::gyroscope_random_walk,
        ImuNoiseIndex::gyroscope_random_walk) =
        parameters_.gyroscope_random_walk *
        parameters_.gyroscope_random_walk *
        identity;


    reset(
        initial_measurement,
        accelerometer_bias,
        gyroscope_bias);
}

void ImuPreintegration::reset(
    const ImuMeasurement& initial_measurement,
    const Eigen::Vector3d& accelerometer_bias,
    const Eigen::Vector3d& gyroscope_bias)
{
    if (!initial_measurement.acceleration.allFinite() ||
        !initial_measurement.angular_velocity.allFinite() ||
        !accelerometer_bias.allFinite() ||
        !gyroscope_bias.allFinite()) {
        throw std::invalid_argument(
            "Cannot reset IMU preintegration with "
            "non-finite values");
    }

    initial_measurement_ = initial_measurement;
    previous_measurement_ = initial_measurement;

    buffered_measurements_.clear();
    
    sum_delta_time_ = 0.0;
    delta_position_.setZero();
    delta_orientation_.setIdentity();
    delta_velocity_.setZero();

    jacobian_.setIdentity();
    covariance_.setZero();

    linearized_accelerometer_bias_ =
        accelerometer_bias;

    linearized_gyroscope_bias_ =
        gyroscope_bias;
}

void ImuPreintegration::repropagate(
    const Eigen::Vector3d& accelerometer_bias,
    const Eigen::Vector3d& gyroscope_bias)
{
    if (!accelerometer_bias.allFinite() ||
        !gyroscope_bias.allFinite()) {
        throw std::invalid_argument(
            "Cannot repropagate IMU preintegration with "
            "non-finite bias values");
    }

    // reset()会清空成员缓存，因此先保存一份副本。
    const ImuMeasurement initial_measurement =
        initial_measurement_;

    const std::vector<ImuMeasurement> measurements =
        buffered_measurements_;

    reset(
        initial_measurement,
        accelerometer_bias,
        gyroscope_bias);

    for (const ImuMeasurement& measurement :
         measurements) {
        integrate(measurement);
    }
}

void ImuPreintegration::integrate(
    const ImuMeasurement& measurement_after)
{
    // 先完成积分。只有积分成功，才将测量加入历史缓存。
    integrate_interval(measurement_after);

    buffered_measurements_.push_back(
        measurement_after);
}

// 预积分的最终目的，是计算两帧图像间的 相对量 \Delta (p,v,q)_{ij}
// 但是两帧图像间会有很多积分区间，所以相对量也会从起点 i 不断累积到终点 j。
void ImuPreintegration::integrate_interval(
    const ImuMeasurement& measurement_after)
{
    if (!measurement_after.acceleration.allFinite() ||
        !measurement_after.angular_velocity.allFinite()) {
        throw std::invalid_argument(
            "IMU measurement contains non-finite values");
    }

    // 两次 IMU 测量间的时间差
    const std::int64_t interval_ns =
        measurement_after.timestamp_ns -
        previous_measurement_.timestamp_ns;

    if (interval_ns <= 0) {
        throw std::invalid_argument(
            "IMU measurement timestamps must increase");
    }

    const double delta_time =
        static_cast<double>(interval_ns) * 1e-9;

    // 两次 IMU 测量的平均角速度
    const Eigen::Vector3d angular_velocity_midpoint =
        0.5 *
            (previous_measurement_.angular_velocity +
             measurement_after.angular_velocity) -
        linearized_gyroscope_bias_;

    // 考虑之前累积的旋转 delta_orientation， 再加上本次 IMU 累积的旋转
    const Eigen::Quaterniond orientation_after =
        (delta_orientation_ *
         delta_quaternion(
             angular_velocity_midpoint * delta_time))
            .normalized();

    const Eigen::Matrix3d rotation_before =
        delta_orientation_.toRotationMatrix();

    const Eigen::Matrix3d rotation_after =
        orientation_after.toRotationMatrix();

    const Eigen::Vector3d acceleration_before_body =
        previous_measurement_.acceleration -
        linearized_accelerometer_bias_;

    const Eigen::Vector3d acceleration_after_body =
        measurement_after.acceleration -
        linearized_accelerometer_bias_;

    // 考虑之前累积的旋转，表示在 图像帧 i 对应时刻的 Body/IMU 坐标系 下的加速度
    const Eigen::Vector3d acceleration_before =
        delta_orientation_ * acceleration_before_body;

    // 考虑之前累积的旋转和本次新增的旋转， 表示在 图像帧 i 对应时刻的 Body/IMU 坐标系 下的加速度
    const Eigen::Vector3d acceleration_after =
        orientation_after * acceleration_after_body;

    // 表示在 图像帧 i 对应时刻的 Body/IMU 坐标系 下的平均加速度
    const Eigen::Vector3d acceleration_midpoint =
        0.5 *
        (acceleration_before + acceleration_after);

    // 构造本区间 Fk， 传播累积 Jacobian
    const ImuErrorStateMatrix transition =
        compute_state_transition_jacobian(
            delta_time,
            rotation_before,
            rotation_after,
            acceleration_before_body,
            acceleration_after_body,
            angular_velocity_midpoint);

    const ImuNoiseJacobian noise_jacobian =
        compute_noise_jacobian(
            delta_time,
            rotation_before,
            rotation_after,
            acceleration_after_body);

    covariance_ =
        transition *
            covariance_ *
            transition.transpose() +
        noise_jacobian *
            noise_covariance_ *
            noise_jacobian.transpose();
    
    covariance_ =
        0.5 *
        (covariance_ + covariance_.transpose());
            
    jacobian_ = transition * jacobian_;

    // 注意更新顺序：
    // 位置必须使用更新前的delta_velocity_。
    // 以 图像帧 i 对应时刻的 Body/IMU 坐标系 为起点，到当前时刻累积的位置，速度，姿态变化量
    delta_position_ +=
        delta_velocity_ * delta_time +
        0.5 * acceleration_midpoint *
            delta_time * delta_time;

    delta_velocity_ +=
        acceleration_midpoint * delta_time;

    delta_orientation_ = orientation_after;
    sum_delta_time_ += delta_time;

    previous_measurement_ = measurement_after;
}

BiasCorrectedPreintegration ImuPreintegration::bias_corrected_delta(
    const Eigen::Vector3d& accelerometer_bias,
    const Eigen::Vector3d& gyroscope_bias) const
{
    if (!accelerometer_bias.allFinite() ||
        !gyroscope_bias.allFinite()) {
        throw std::invalid_argument(
            "Cannot correct IMU preintegration with "
            "non-finite bias values");
    }

    const Eigen::Vector3d accelerometer_bias_delta =
        accelerometer_bias -
        linearized_accelerometer_bias_;

    const Eigen::Vector3d gyroscope_bias_delta =
        gyroscope_bias -
        linearized_gyroscope_bias_;

    const Eigen::Matrix3d position_accelerometer_bias_jacobian =
        jacobian_.block<3, 3>(
            ImuErrorStateIndex::position,
            ImuErrorStateIndex::accelerometer_bias);

    const Eigen::Matrix3d position_gyroscope_bias_jacobian =
        jacobian_.block<3, 3>(
            ImuErrorStateIndex::position,
            ImuErrorStateIndex::gyroscope_bias);

    const Eigen::Matrix3d rotation_gyroscope_bias_jacobian =
        jacobian_.block<3, 3>(
            ImuErrorStateIndex::rotation,
            ImuErrorStateIndex::gyroscope_bias);

    const Eigen::Matrix3d velocity_accelerometer_bias_jacobian =
        jacobian_.block<3, 3>(
            ImuErrorStateIndex::velocity,
            ImuErrorStateIndex::accelerometer_bias);

    const Eigen::Matrix3d velocity_gyroscope_bias_jacobian =
        jacobian_.block<3, 3>(
            ImuErrorStateIndex::velocity,
            ImuErrorStateIndex::gyroscope_bias);

    BiasCorrectedPreintegration corrected;

    corrected.delta_position =
        delta_position_ +
        position_accelerometer_bias_jacobian *
            accelerometer_bias_delta +
        position_gyroscope_bias_jacobian *
            gyroscope_bias_delta;

    corrected.delta_orientation =
        (delta_orientation_ *
         delta_quaternion(
             rotation_gyroscope_bias_jacobian *
             gyroscope_bias_delta))
            .normalized();

    corrected.delta_velocity =
        delta_velocity_ +
        velocity_accelerometer_bias_jacobian *
            accelerometer_bias_delta +
        velocity_gyroscope_bias_jacobian *
            gyroscope_bias_delta;

    return corrected;
}


}  // namespace imu_frontend
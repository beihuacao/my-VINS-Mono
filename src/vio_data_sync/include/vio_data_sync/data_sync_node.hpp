#pragma once

#include <condition_variable>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <functional>
#include <optional>
#include <thread>
#include <vector>

#include "imu_frontend/imu_interpolation.hpp"
#include "imu_frontend/imu_measurement.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "vio_data_sync/synchronized_measurement.hpp"
#include "vio_interfaces/msg/feature_frame.hpp"


namespace vio_data_sync {

class DataSyncNode : public rclcpp::Node
{
public:
	using MeasurementHandler =
        std::function<
            void(const SynchronizedMeasurement&)>;

	DataSyncNode(
		MeasurementHandler measurement_handler = {});

	~DataSyncNode() override;

private:
	void imu_callback(const sensor_msgs::msg::Imu::ConstSharedPtr msg);

	void feature_callback(const vio_interfaces::msg::FeatureFrame::ConstSharedPtr msg);

	static std::int64_t get_timestamp_ns(const builtin_interfaces::msg::Time& stamp);

	bool has_processable_data_locked() const;

	std::vector<SynchronizedMeasurement> get_measurements_locked();

	void log_measurements(const std::vector<SynchronizedMeasurement>& measurements);

	void process_loop();

	static imu_frontend::ImuMeasurement convert_imu_message(const sensor_msgs::msg::Imu& msg);

	static bool is_valid_imu_measurement(const imu_frontend::ImuMeasurement& measurement);



	rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_subscription_;
	std::int64_t last_imu_timestamp_ns_{-1};

	rclcpp::Subscription<vio_interfaces::msg::FeatureFrame>::SharedPtr feature_subscription_;
	std::int64_t last_feature_timestamp_ns_{-1};

	// 上一个已经建立同步边界的图像时间
	std::int64_t previous_feature_timestamp_ns_{-1};

	// 上一个图像时刻的插值IMU， 作为下一区间的起点
	std::optional<imu_frontend::ImuMeasurement> previous_boundary_imu_;

	std::deque<imu_frontend::ImuMeasurement> imu_buffer_;
	std::deque<vio_interfaces::msg::FeatureFrame::ConstSharedPtr> feature_buffer_;
	std::mutex buffer_mutex_;

	std::condition_variable data_condition_;
	std::thread process_thread_;
	bool running_{true};


	std::int64_t max_imu_interval_ns_{50'000'000};

	MeasurementHandler measurement_handler_;

};

} // namespace vio_data_sync

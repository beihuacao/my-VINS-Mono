#include "vio_data_sync/data_sync_node.hpp"

#include <functional>
#include <utility>

namespace vio_data_sync
{

DataSyncNode::DataSyncNode(
	MeasurementHandler measurement_handler)
	: rclcpp::Node("vio_data_sync"),
	  measurement_handler_(std::move(measurement_handler))
{
	RCLCPP_INFO(this->get_logger(), "VIO data synchronization node started");
	// ROS 参数：视觉特征和 IMU 话题。
	const std::string feature_topic =
		declare_parameter<std::string>("feature_topic", "/feature_tracker/features");
	const std::string imu_topic =
		declare_parameter<std::string>("imu_topic", "/imu0");

	const double max_imu_interval_sec =
		declare_parameter<double>("max_imu_interval_sec", 0.05);


	// 检查参数合法性
	if (max_imu_interval_sec <= 0.0)
		throw std::invalid_argument("max_imu_interval_sec must be positive");


	max_imu_interval_ns_ = static_cast<std::int64_t>(max_imu_interval_sec * 1e9);

	// qos
	auto imu_qos = rclcpp::SensorDataQoS();
	imu_qos.keep_last(2000);
	auto feature_qos = rclcpp::SensorDataQoS();
	feature_qos.keep_last(100);
	// 创建 IMU 和视觉特征订阅。
	imu_subscription_ = create_subscription<sensor_msgs::msg::Imu>(
		imu_topic,
		imu_qos,
		std::bind(&DataSyncNode::imu_callback, this, std::placeholders::_1)
	);

	feature_subscription_ =
		create_subscription<
			vio_interfaces::msg::FeatureFrame>(
			feature_topic,
			feature_qos,
			std::bind(
				&DataSyncNode::feature_callback,
				this,
				std::placeholders::_1));

	RCLCPP_INFO(get_logger(), "Subscribing to feature topic: %s", feature_topic.c_str());
	RCLCPP_INFO(get_logger(), "Subscribing to IMU topic: %s", imu_topic.c_str());
	process_thread_ = std::thread(&DataSyncNode::process_loop, this);
}

DataSyncNode::~DataSyncNode()
{
	{
		std::lock_guard<std::mutex> lock(buffer_mutex_);
		running_ = false;
	}
	data_condition_.notify_all();
	if (process_thread_.joinable()) {
		process_thread_.join();
	}
}

void DataSyncNode::feature_callback(const vio_interfaces::msg::FeatureFrame::ConstSharedPtr msg)
{
	const auto current_timestamp_ns = get_timestamp_ns(msg->header.stamp);

	if (last_feature_timestamp_ns_ != -1 && current_timestamp_ns <= last_feature_timestamp_ns_) {
		RCLCPP_WARN_STREAM(get_logger(), "Feature frame timestamp is not strictly increasing: current="
			<< current_timestamp_ns
			<< ", last="
			<< last_feature_timestamp_ns_
		);
		return;
	}
	last_feature_timestamp_ns_ = current_timestamp_ns;
	{
		std::lock_guard<std::mutex> lock(buffer_mutex_);
		feature_buffer_.push_back(msg);
	}
	data_condition_.notify_one();
}

void DataSyncNode::imu_callback(const sensor_msgs::msg::Imu::ConstSharedPtr msg)
{
	const auto measurement = convert_imu_message(*msg);
	if (!is_valid_imu_measurement(measurement)) {
		RCLCPP_WARN(get_logger(), "Dropping invalid IMU measurement");
		return;
	}
	if (last_imu_timestamp_ns_ != -1) {
		const auto interval_ns = measurement.timestamp_ns - last_imu_timestamp_ns_;

		if (interval_ns <= 0) {
			RCLCPP_WARN_STREAM(get_logger(), "IMU timestamp is not strictly increasing: current="
				<< measurement.timestamp_ns
				<< ", last="
				<< last_imu_timestamp_ns_
			);
			return;
		}

		if (interval_ns > max_imu_interval_ns_) {
			RCLCPP_WARN_STREAM(
				get_logger(),
				"Large IMU time gap: "
					<< static_cast<double>(interval_ns) * 1e-9
					<< " s");
		}

	}
	last_imu_timestamp_ns_ = measurement.timestamp_ns;

	{
		std::lock_guard<std::mutex> lock(buffer_mutex_);
		imu_buffer_.push_back(measurement);
	}
	data_condition_.notify_one();
}

std::int64_t DataSyncNode::get_timestamp_ns(const builtin_interfaces::msg::Time& stamp)
{
	return rclcpp::Time(stamp).nanoseconds();
}

bool DataSyncNode::has_processable_data_locked() const
{
	if (feature_buffer_.empty() || imu_buffer_.empty())
		return false;
	const auto target_time = get_timestamp_ns(feature_buffer_.front()->header.stamp);
	const auto oldest_imu_time = imu_buffer_.front().timestamp_ns;
	const auto newest_imu_time = imu_buffer_.back().timestamp_ns;
	return newest_imu_time > target_time || oldest_imu_time >= target_time;
}

std::vector<SynchronizedMeasurement> DataSyncNode::get_measurements_locked()
{
	std::vector<SynchronizedMeasurement> measurements;

	while (true) {
		// 不同时有 图像 和 IMU 数据，那么就没法配对
		if (feature_buffer_.empty() || imu_buffer_.empty())
			break;

		const auto feature_frame = feature_buffer_.front();
		// 获取图像时间
		const auto feature_timestamp_ns = get_timestamp_ns(feature_frame->header.stamp);

		// 获取imu_buffer中 最早的IMU时间 和 最晚的IMU时间
		const auto oldest_imu_time = imu_buffer_.front().timestamp_ns;
		const auto newest_imu_time = imu_buffer_.back().timestamp_ns;

		// 必须等到图像时间之后也存在一条 IMU， 才能完成边界插值
		if (newest_imu_time <= feature_timestamp_ns) {
			break;
		}

		imu_frontend::ImuMeasurement current_boundary_imu;

		// 最早的 IMU 时间晚于图像时间时，缺少图像时间之前的测量，无法同步。
		// 如果二者恰好相等，则直接使用该 IMU 作为图像时刻的边界测量。
		if (oldest_imu_time > feature_timestamp_ns) {
			RCLCPP_WARN_STREAM(
				get_logger(),
				"Dropping feature_frame because no earlier IMU is available:"
					<< " feature_frame=" << feature_timestamp_ns
					<< ", oldest_imu=" << oldest_imu_time
			);
			// 舍弃当前图像
			feature_buffer_.pop_front();

			// 当前连续区间已经中断， 下一幅有效图像重新作为起点。
			previous_feature_timestamp_ns_ = -1;
			previous_boundary_imu_.reset();

			continue;
		}

		// 存储起点和终点之间的 IMU 序列。
		std::vector<imu_frontend::ImuMeasurement> interior_imus;

		if (oldest_imu_time == feature_timestamp_ns) {
			current_boundary_imu = imu_buffer_.front();
		} else {
			// 最终保存当前图像时刻之前的一条 IMU。
			imu_frontend::ImuMeasurement before_image;
			bool has_before_image = false;

			// 弹出图像时刻之前的 IMU。最后弹出的一条是 before_image；
			// 位于上一图像和当前图像之间的测量保存到 interior_imus。
			while (!imu_buffer_.empty() &&
				imu_buffer_.front().timestamp_ns < feature_timestamp_ns) {
				before_image = imu_buffer_.front();
				has_before_image = true;

				if (previous_feature_timestamp_ns_ >= 0 &&
					before_image.timestamp_ns > previous_feature_timestamp_ns_) {
					interior_imus.push_back(before_image);
				}
				imu_buffer_.pop_front();
			}

			if (!has_before_image || imu_buffer_.empty())
				break;

			const auto& after_image = imu_buffer_.front();
			current_boundary_imu = imu_frontend::interpolate_imu_measurement(
				before_image,
				after_image,
				feature_timestamp_ns);
		}

		feature_buffer_.pop_front();

		// 如果第一幅图像没有上一图像，不能产生积分区间
		// 这里只保存它的时间和边界 IMU
		if (!previous_boundary_imu_.has_value()) {
			previous_feature_timestamp_ns_ =
                feature_timestamp_ns;

            previous_boundary_imu_ =
                current_boundary_imu;

            continue;
		}

		SynchronizedMeasurement measurement;
		measurement.feature_frame = feature_frame;
		measurement.start_timestamp_ns = previous_feature_timestamp_ns_;
        measurement.end_timestamp_ns = feature_timestamp_ns;

		// 起点： 上一图像时刻的插值 IMU
		measurement.imus.push_back(*previous_boundary_imu_);
		// 中间： 原始 IMU
		for (const auto& imu : interior_imus) {
			if (imu.timestamp_ns > measurement.start_timestamp_ns && imu.timestamp_ns < measurement.end_timestamp_ns)
				measurement.imus.push_back(imu);
		}
		// 终点：当前图像时刻的插值 IMU
		// 理论上终点一定晚于起点，但仍避免重复时间戳
		if (measurement.imus.back().timestamp_ns != current_boundary_imu.timestamp_ns)
			measurement.imus.push_back(current_boundary_imu);

		measurements.push_back(std::move(measurement));

		previous_feature_timestamp_ns_ = feature_timestamp_ns;
		previous_boundary_imu_ = current_boundary_imu;

	}
	return measurements;
}

void DataSyncNode::log_measurements(const std::vector<SynchronizedMeasurement>& measurements)
{
	for (const auto& measurement : measurements) {
		const auto feature_time = get_timestamp_ns(measurement.feature_frame->header.stamp);
		if (measurement.imus.empty()) {
			RCLCPP_ERROR(get_logger(), "Synchronized measurement contains no IMU data");
			continue;
		}
		const auto first_imu_time = measurement.imus.front().timestamp_ns;
		const auto last_imu_time = measurement.imus.back().timestamp_ns;
		const bool start_aligned =
			first_imu_time == measurement.start_timestamp_ns;
		const bool end_aligned =
			last_imu_time == measurement.end_timestamp_ns;

		std::int64_t accumulated_imu_interval_ns = 0;
		bool timestamps_increasing = true;

		for (std::size_t i = 1;
			i < measurement.imus.size();
			++i) {
			const auto dt =
				measurement.imus[i].timestamp_ns -
				measurement.imus[i - 1].timestamp_ns;

			if (dt <= 0) {
				timestamps_increasing = false;
				RCLCPP_ERROR_STREAM(
					get_logger(),
					"Non-increasing IMU timestamp inside interval:"
						<< " previous="
						<< measurement.imus[i - 1].timestamp_ns
						<< ", current="
						<< measurement.imus[i].timestamp_ns);
			}

			accumulated_imu_interval_ns += dt;
		}

		const auto feature_interval_ns =
			measurement.end_timestamp_ns - measurement.start_timestamp_ns;

		const bool duration_aligned =
			accumulated_imu_interval_ns == feature_interval_ns;
		const bool feature_aligned =
			feature_time == measurement.end_timestamp_ns;
		const bool interval_valid =
			start_aligned &&
			end_aligned &&
			duration_aligned &&
			feature_aligned &&
			timestamps_increasing;

		if (!interval_valid) {
			RCLCPP_ERROR_STREAM(
				get_logger(),
				"Invalid synchronized interval:"
					<< " feature_range=["
					<< measurement.start_timestamp_ns
					<< ", " << measurement.end_timestamp_ns << "]"
					<< ", imu_range=[" << first_imu_time
					<< ", " << last_imu_time << "]"
					<< ", accumulated_dt_ns=" << accumulated_imu_interval_ns
			);
			continue;
		}
		// RCLCPP_DEBUG_STREAM(
		// 	get_logger(),
		// 	"Synchronized interval:"
		// 		<< " feature_range=["
		// 		<< measurement.start_timestamp_ns
		// 		<< ", "
		// 		<< measurement.end_timestamp_ns
		// 		<< "]"
		// 		<< ", imu_count="
		// 		<< measurement.imus.size()
		// 		<< ", feature_count="
		// 		<< measurement.feature_frame->observations.size()
		// 		<< ", imu_range=["
		// 		<< first_imu_time
		// 		<< ", "
		// 		<< last_imu_time
		// 		<< "]"
		// 		<< ", accumulated_dt_ns="
		// 		<< accumulated_imu_interval_ns
		// 		<< ", start_aligned="
		// 		<< (start_aligned ? "true" : "false")
		// 		<< ", end_aligned="
		// 		<< (end_aligned ? "true" : "false")
		// 		<< ", duration_aligned="
		// 		<< (duration_aligned ? "true" : "false")
		// 		<< ", feature_aligned="
		// 		<< (feature_aligned ? "true" : "false"));

	}
}


void DataSyncNode::process_loop()
{
	while (true) {
		std::vector<SynchronizedMeasurement> measurements;
		
		{
			std::unique_lock<std::mutex> lock(buffer_mutex_);
			data_condition_.wait(
				lock,
				[this]() {
					return !running_ || has_processable_data_locked();
				}
			);
			if (!running_) {
				break;
			}
			measurements = get_measurements_locked();
		}
		log_measurements(measurements);

		if (!measurement_handler_) {
            continue;
        }

        for (const auto& measurement : measurements) {
            try {
                measurement_handler_(measurement);
            } catch (const std::exception& exception) {
                RCLCPP_ERROR_STREAM(
                    get_logger(),
                    "Synchronized measurement handler failed: "
                        << exception.what());
            }
        }
	}
}

imu_frontend::ImuMeasurement DataSyncNode::convert_imu_message(const sensor_msgs::msg::Imu& msg)
{
	imu_frontend::ImuMeasurement measurement;
	measurement.timestamp_ns = rclcpp::Time(msg.header.stamp).nanoseconds();
	measurement.acceleration = Eigen::Vector3d{
		msg.linear_acceleration.x,
		msg.linear_acceleration.y,
		msg.linear_acceleration.z
	};
	measurement.angular_velocity = Eigen::Vector3d{
		msg.angular_velocity.x,
		msg.angular_velocity.y,
		msg.angular_velocity.z
	};
	return measurement;
}

bool DataSyncNode::is_valid_imu_measurement(const imu_frontend::ImuMeasurement& measurement)
{
	return measurement.timestamp_ns > 0 &&
		   measurement.acceleration.allFinite() &&
		   measurement.angular_velocity.allFinite();
}

} // namespace vio_data_sync

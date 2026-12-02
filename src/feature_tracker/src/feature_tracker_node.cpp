#include <algorithm>
#include <cassert>
#include <chrono>
#include <cstdint>
#include <cv_bridge/cv_bridge.hpp>
#include <functional>
#include <numeric>
#include <opencv2/core/mat.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <stdexcept>
#include <string>
#include <vector>

#include "feature_tracker/feature_tracker.hpp"

#include <vio_interfaces/msg/feature_frame.hpp>
#include <vio_interfaces/msg/feature_observation.hpp>

class FeatureTrackerNode : public rclcpp::Node
{

public:
	FeatureTrackerNode()
        : rclcpp::Node("feature_tracker")
    {
        RCLCPP_INFO(get_logger(), "Feature tracker node started.");

		// 读取参数
		const std::string image_topic = 
			declare_parameter<std::string>("image_topic", "/cam0/image_raw");
		const std::string visualization_topic =
			declare_parameter<std::string>("visualization_topic", "/feature_tracker/visualization");
		const std::string feature_topic =
    		declare_parameter<std::string>("feature_topic", "/feature_tracker/features");	
			
		large_image_interval_sec_ =
			declare_parameter<double>("large_image_interval_sec", 0.06);
		reset_image_interval_sec_ = 
			declare_parameter<double>("reset_image_interval_sec", 1.0);

		feature_tracker::FeatureTrackerConfig tracker_config;
		tracker_config.max_feature_count =
			declare_parameter<int>("max_feature_count", 150);
		tracker_config.quality_level =
			declare_parameter<double>("quality_level", 0.01);
		tracker_config.min_feature_distance =
			declare_parameter<double>("min_feature_distance", 30.0);
		tracker_config.f_ransac_threshold = 
			declare_parameter<double>("f_ransac_threshold", 1.0);
		tracker_config.f_ransac_confidence =
			declare_parameter<double>("f_ransac_confidence", 0.99);
		tracker_config.virtual_focal_length =
			declare_parameter<double>("virtual_focal_length", 460.0);
		feature_tracker::CameraCalibration camera_calibration;


		camera_calibration.image_width =
			declare_parameter<int>("camera.image_width", 0);
		camera_calibration.image_height =
			declare_parameter<int>("camera.image_height", 0);

		camera_calibration.fx =
			declare_parameter<double>("camera.fx", 0.0);
		camera_calibration.fy =
			declare_parameter<double>("camera.fy", 0.0);
		camera_calibration.cx =
			declare_parameter<double>("camera.cx", 0.0);
		camera_calibration.cy =
			declare_parameter<double>("camera.cy", 0.0);

		camera_calibration.k1 =
			declare_parameter<double>("camera.k1", 0.0);
		camera_calibration.k2 =
			declare_parameter<double>("camera.k2", 0.0);
		camera_calibration.p1 =
			declare_parameter<double>("camera.p1", 0.0);
		camera_calibration.p2 =
			declare_parameter<double>("camera.p2", 0.0);

		camera_calibration.image_is_rectified =
			declare_parameter<bool>("camera.image_is_rectified", false);


		// 检查参数
		if (tracker_config.max_feature_count <= 0)
			throw std::invalid_argument("max_feature_count must be greater than zero");

		if (tracker_config.quality_level <= 0.0 || tracker_config.quality_level > 1.0)
			throw std::invalid_argument("quality_level must be in the range (0, 1]");

		if (tracker_config.min_feature_distance <= 0.0)
			throw std::invalid_argument("min_feature_distance must be greater than zero");

		if (tracker_config.f_ransac_threshold <= 0.0)
			throw std::invalid_argument("f_ransac_threshold must be greater than zero");

		if (tracker_config.f_ransac_confidence <= 0.0 || tracker_config.f_ransac_confidence >= 1.0)
			throw std::invalid_argument("f_ransac_confidence must be in the range (0, 1)");

		if (tracker_config.virtual_focal_length <= 0.0)
			throw std::invalid_argument("virtual_focal_length must be greater than zero");

		if (large_image_interval_sec_ <= 0.0)
			throw std::invalid_argument("large_image_interval_sec must be greater than zero");
		if (reset_image_interval_sec_ <= 0.0)
			throw std::invalid_argument("reset_image_interval_sec must be greater than zero");

		if (camera_calibration.image_width <= 0 || camera_calibration.image_height <= 0)
			throw std::invalid_argument("Camera image size must be greater than zero");

		if (camera_calibration.fx <= 0.0 || camera_calibration.fy <= 0.0)
			throw std::invalid_argument("Camera focal lengths must be greater than zero");


		// 打印实际加载的配置
		RCLCPP_INFO(
			get_logger(),
			"Feature tracker configuration: "
			"image_topic=%s, visualization_topic=%s, "
			"max_feature_count=%d, quality_level=%.4f, "
			"min_feature_distance=%.2f, "
			"large_image_interval_sec=%.3f",
			image_topic.c_str(),
			visualization_topic.c_str(),
			tracker_config.max_feature_count,
			tracker_config.quality_level,
			tracker_config.min_feature_distance,
			large_image_interval_sec_);

		// 创建跟踪器
		feature_tracker_ = std::make_unique<feature_tracker::FeatureTracker>(tracker_config, camera_calibration);

		// quality of service
        auto image_qos = rclcpp::SensorDataQoS();
        image_qos.keep_last(10);

		// 创建图像话题订阅
        image_subscription_ = create_subscription<sensor_msgs::msg::Image>(
            image_topic,
            image_qos,
            std::bind(&FeatureTrackerNode::image_callback, this, std::placeholders::_1)
        );

		// 创建可视化图像话题发布
		visualization_publisher_ = create_publisher<sensor_msgs::msg::Image>(
			visualization_topic,
			10);
		

		// 创建特征观测信息发布
		auto feature_qos = rclcpp::SensorDataQoS();
		feature_qos.keep_last(10);
		feature_publisher_ = 
			create_publisher<vio_interfaces::msg::FeatureFrame>(
				feature_topic,
				feature_qos);
		
		RCLCPP_INFO(get_logger(), "Subscribing to image topic: %s", image_topic.c_str());
    }

	~FeatureTrackerNode() override
	{
		RCLCPP_INFO(
			get_logger(),
			"Received %zu images",
			received_image_count_
		);
	}

private:
    void image_callback(const sensor_msgs::msg::Image::ConstSharedPtr &message)
    {
		try {
			const auto cv_image = cv_bridge::toCvShare(
				message,
				sensor_msgs::image_encodings::MONO8);
			
        	const cv::Mat &gray_image = cv_image->image;
			++received_image_count_;

			const std::int64_t current_timestamp_ns = rclcpp::Time(message->header.stamp).nanoseconds();
			
			if (previous_timestamp_ns_ >= 0) {
				const double interval = static_cast<double>(current_timestamp_ns - previous_timestamp_ns_) / 1.0e9;
				if (interval > large_image_interval_sec_) {
					RCLCPP_WARN(
						get_logger(), "Large image interval: %.6f s", interval);
				}
				if (interval > reset_image_interval_sec_ || interval <= 0.0) {
					RCLCPP_WARN(get_logger(), "Image timestamp is not strictly increasing");
					feature_tracker_->reset();
				}
			}

			previous_timestamp_ns_ = current_timestamp_ns;

			const auto start_time = std::chrono::steady_clock::now();

			const double timestamp = static_cast<double>(current_timestamp_ns) / 1.0e9;

			const feature_tracker::TrackingResult result = 
				feature_tracker_->process_image(gray_image, timestamp);
			
			if (!result.is_first_frame) {
				auto feature_message =
					create_feature_frame_message(message->header, result);
				feature_publisher_->publish(feature_message);
			}

			cv::Mat visualization_image = 
				draw_tracking_result(gray_image, result);

			auto visualization_message = cv_bridge::CvImage(
				message->header,
				sensor_msgs::image_encodings::BGR8,
				visualization_image).toImageMsg();

			visualization_publisher_->publish(*visualization_message);
			
			const auto end_time = std::chrono::steady_clock::now();

			const double elapsed_ms = std::chrono::duration<double, std::milli>(end_time - start_time).count();

			RCLCPP_INFO_THROTTLE(
				get_logger(),
				*get_clock(),
				1000,
				"LK=%zu, ransac_removed=%zu, spatial_removed=%zu, added=%zu, total=%zu, time=%.3fms",
				result.optical_flow_count,
				result.ransac_removed_count,
				result.spatially_removed_count,
				result.added_count,
				result.current_points.size(),
				elapsed_ms);

			if (!result.observations.empty()) {
				const auto &observation =
					result.observations.front();

				RCLCPP_INFO_THROTTLE(
					get_logger(),
					*get_clock(),
					1000,
					"id=%d, pixel=(%.2f, %.2f), "
					"normalized=(%.6f, %.6f), "
					"velocity=(%.6f, %.6f), track=%d",
					observation.feature_id,
					observation.pixel_point.x,
					observation.pixel_point.y,
					observation.normalized_point.x,
					observation.normalized_point.y,
					observation.normalized_velocity.x,
					observation.normalized_velocity.y,
					observation.track_count);
			}

		} catch (const cv_bridge::Exception &exception) {
			RCLCPP_ERROR(
				get_logger(),
				"Failed to convert image: %s",
				exception.what()
			);
		} catch (const std::exception &exception) {
			RCLCPP_ERROR(
				get_logger(),
				"Feature tracker error: %s",
				exception.what());
		}

		
    }   

	vio_interfaces::msg::FeatureFrame
	create_feature_frame_message(
		const std_msgs::msg::Header &header,
		const feature_tracker::TrackingResult &result) const
	{
		vio_interfaces::msg::FeatureFrame message;
		message.header = header;

		message.observations.reserve(result.observations.size());

		for (const auto &observation : result.observations) {
			// 原版只把至少连续观测两帧的点发给估计器
			if (observation.track_count <= 1) {
				continue;
			}
			vio_interfaces::msg::FeatureObservation observation_message;
			observation_message.feature_id = observation.feature_id;
			observation_message.normalized_x = observation.normalized_point.x;
			observation_message.normalized_y = observation.normalized_point.y;
			observation_message.pixel_u = observation.pixel_point.x;
			observation_message.pixel_v = observation.pixel_point.y;
			observation_message.velocity_x = observation.normalized_velocity.x;
			observation_message.velocity_y = observation.normalized_velocity.y;
			observation_message.track_count = static_cast<std::uint32_t>(observation.track_count);
			message.observations.push_back(observation_message);
		}

		return message;
	}

	cv::Mat draw_tracking_result(
		const cv::Mat &gray_image,
		const feature_tracker::TrackingResult &result) const
	{
		assert(
			result.tracked_previous_points.size() ==
			result.tracked_current_points.size());

		assert(
			result.current_points.size() ==
			result.track_counts.size());

		cv::Mat visualization_image;
		cv::cvtColor(
			gray_image,
			visualization_image,
			cv::COLOR_GRAY2BGR);

		// 只给成功跟踪的老特征画帧间运动线
		for (std::size_t i = 0;
			i < result.tracked_current_points.size();
			++i) {
			cv::line(
				visualization_image,
				result.tracked_previous_points[i],
				result.tracked_current_points[i],
				cv::Scalar(0, 255, 0),
				1);
		}

		// 给本帧最终保留的所有特征画点
		for (std::size_t i = 0;
			i < result.current_points.size();
			++i) {
			const float ratio = std::min(
				1.0F,
				static_cast<float>(result.track_counts[i]) / 20.0F);

			const cv::Scalar color(
				255.0 * (1.0F - ratio),
				0.0,
				255.0 * ratio);

			cv::circle(
				visualization_image,
				result.current_points[i],
				3,
				color,
				-1);
		}

		return visualization_image;
	}

	
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_subscription_;

	std::size_t received_image_count_ = 0;
	std::int64_t previous_timestamp_ns_ = -1;

	rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr visualization_publisher_;

	std::unique_ptr<feature_tracker::FeatureTracker> feature_tracker_;

	double large_image_interval_sec_ = 0.06;
	double reset_image_interval_sec_ = 1.0;

	rclcpp::Publisher<vio_interfaces::msg::FeatureFrame>::SharedPtr feature_publisher_;

	
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<FeatureTrackerNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();

    return 0;
}
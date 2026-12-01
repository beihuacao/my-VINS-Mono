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
#include <string>
#include <vector>

#include "feature_tracker/feature_tracker.hpp"


class FeatureTrackerNode : public rclcpp::Node
{

public:
	FeatureTrackerNode()
        : rclcpp::Node("feature_tracker")
    {
        RCLCPP_INFO(get_logger(), "Feature tracker node started.");

		const std::string image_topic = 
			declare_parameter<std::string>("image_topic", "/cam0/image_raw");

        auto image_qos = rclcpp::SensorDataQoS();
        image_qos.keep_last(10);

        image_subscription_ = create_subscription<sensor_msgs::msg::Image>(
            image_topic,
            image_qos,
            std::bind(&FeatureTrackerNode::image_callback, this, std::placeholders::_1)
        );

		
		visualization_publisher_ = create_publisher<sensor_msgs::msg::Image>(
			"feature_tracker/visualization",
			10);
		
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
				if (interval > 0.06) {
					RCLCPP_WARN(
						get_logger(), "Large image interval: %.6f s", interval);
				}
				if (current_timestamp_ns <= previous_timestamp_ns_) {
					RCLCPP_WARN(get_logger(), "Image timestamp is not strictly increasing");

					feature_tracker_.reset();
				}
			}

			previous_timestamp_ns_ = current_timestamp_ns;

			const auto start_time = std::chrono::steady_clock::now();

			const double timestamp = static_cast<double>(current_timestamp_ns) / 1.0e9;

			const feature_tracker::TrackingResult result = 
				feature_tracker_.process_image(gray_image, timestamp);
				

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
				"LK=%zu, removed=%zu, added=%zu, total=%zu, time=%.3fms",
				result.optical_flow_count,
				result.spatially_removed_count,
				result.added_count,
				result.current_points.size(),
				elapsed_ms);

		} catch (const cv_bridge::Exception &exception) {
			RCLCPP_ERROR(
				get_logger(),
				"Failed to convert image: %s",
				exception.what()
			);
		}

		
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

	feature_tracker::FeatureTracker feature_tracker_{
		feature_tracker::FeatureTrackerConfig{}};

};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<FeatureTrackerNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();

    return 0;
}
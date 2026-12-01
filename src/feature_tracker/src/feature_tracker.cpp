#include <algorithm>
#include <cassert>
#include <numeric>

#include "feature_tracker/feature_tracker.hpp"


namespace feature_tracker
{

FeatureTracker::FeatureTracker(const FeatureTrackerConfig &config)
    : config_(config)
{

}

void FeatureTracker::reset()
{
    previous_image_.release();
    previous_points_.clear();
    feature_ids_.clear();
    track_counts_.clear();
    previous_timestamp_ = -1.0;
}


TrackingResult FeatureTracker::process_image(const cv::Mat &gray_image, double timestamp)
{
    (void)timestamp;
    TrackingResult result;
    // 首帧检测
    if (previous_image_.empty()) {
		initialize_features(gray_image);
		previous_image_ = gray_image.clone();

        result.new_points = previous_points_;
        result.current_points = previous_points_;
        result.feature_ids = feature_ids_;
        result.track_counts = track_counts_;
        result.added_count = previous_points_.size();
        result.is_first_frame = true;

		return result;
	}

    // LK 光流跟踪
    std::vector<cv::Point2f> current_points;
	std::vector<unsigned char> status;
	std::vector<float> errors;

    // 上一帧已有的特征，到当前帧哪里去了： current_points
	cv::calcOpticalFlowPyrLK(
		previous_image_,
		gray_image,
		previous_points_,
		current_points,
		status,
		errors
	);

    // 边界过滤 与 跟踪成功检测
    std::vector<cv::Point2f> valid_current_points;
	std::vector<cv::Point2f> valid_previous_points;
	std::vector<int> valid_feature_ids;
	std::vector<int> valid_track_counts;
    // 删除跟踪失败和越界点
	for (std::size_t i = 0; i < current_points.size(); ++i) {
		if (status[i] && is_inside_image(current_points[i], gray_image)) {
			valid_current_points.push_back(current_points[i]);
			valid_previous_points.push_back(previous_points_[i]);

			valid_feature_ids.push_back(feature_ids_[i]);
			valid_track_counts.push_back(track_counts_[i] + 1);
		}
	}

    // LK 跟踪成功，并且当前坐标仍然在图像范围内的特征数量
    const std::size_t optical_flow_count =
		valid_current_points.size();

    // mask空间筛选：过于密集时，优先保留跟踪更久的点
    // LK 成功的区域可能集中挤在图像的一小块区域，需要让特征在整幅图像中分布的更加均匀
	const cv::Mat feature_mask = apply_feature_mask(
		gray_image,
		valid_previous_points,
		valid_current_points,
		valid_feature_ids,
		valid_track_counts);
    // 空间优化后剩余的点
    const std::size_t selected_count =
		valid_current_points.size();
    // 需要新增的点的数量
	const std::size_t spatially_removed_count = optical_flow_count - selected_count;

    result.tracked_previous_points = valid_previous_points;
    result.tracked_current_points = valid_current_points;
    result.optical_flow_count = optical_flow_count;
    result.spatially_removed_count = spatially_removed_count;

    // 补点
    const int required_feature_count = std::max(0, config_.max_feature_count - static_cast<int>(valid_current_points.size()));
    // 在空白区域检测新点
	const std::vector<cv::Point2f> new_points = detect_features(gray_image, required_feature_count, feature_mask);

	for (const auto &point : new_points) {
		valid_current_points.push_back(point);
		valid_feature_ids.push_back(next_feature_id_++);
		valid_track_counts.push_back(1);
	}

    result.new_points = new_points;
    result.current_points = valid_current_points;
    result.feature_ids = valid_feature_ids;
    result.track_counts = valid_track_counts;
    result.added_count = new_points.size();

    // 更新内部状态
	previous_image_ = gray_image.clone();
	previous_points_ = valid_current_points;
	feature_ids_ = valid_feature_ids;
	track_counts_ = valid_track_counts;


    return result;
}

std::vector<cv::Point2f> FeatureTracker::detect_features(
	const cv::Mat &gray_image, int max_feature_count, const cv::Mat &mask) const
	{
		std::vector<cv::Point2f> feature_points;

		if (max_feature_count <= 0) {
			return feature_points;
		}
		cv::goodFeaturesToTrack(gray_image, feature_points, max_feature_count, config_.quality_level, config_.min_feature_distance, mask);

		return feature_points;
	}


bool FeatureTracker::is_inside_image(const cv::Point2f &point, const cv::Mat &image) const
{
	return point.x >= 1.0F &&
		point.y >= 1.0F &&
		point.x < static_cast<float>(image.cols - 1) &&
		point.y < static_cast<float>(image.rows - 1);
}


void FeatureTracker::initialize_features(const cv::Mat &gray_image)
	{
		previous_points_ = detect_features(gray_image, config_.max_feature_count);

		feature_ids_.clear();
		track_counts_.clear();

		for (std::size_t i = 0; i < previous_points_.size(); ++i) {
			feature_ids_.push_back(next_feature_id_++);
			track_counts_.push_back(1);
		}

	}


cv::Mat FeatureTracker::apply_feature_mask(const cv::Mat &gray_image, std::vector<cv::Point2f> &previous_points,
	std::vector<cv::Point2f> &current_points, std::vector<int> &feature_ids, std::vector<int> &track_counts) const
{
	assert(previous_points.size() == current_points.size());
	assert(current_points.size() == feature_ids.size());
	assert(current_points.size() == track_counts.size());
	
	std::vector<std::size_t> indices(current_points.size());
	
	std::iota(indices.begin(), indices.end(), 0);
	std::stable_sort(
		indices.begin(),
		indices.end(),
		[&track_counts](std::size_t left, std::size_t right) {
			return track_counts[left] > track_counts[right];
		});
	
	cv::Mat mask(gray_image.rows, gray_image.cols, CV_8UC1, cv::Scalar(255));
	std::vector<cv::Point2f> selected_previous_points;
	std::vector<cv::Point2f> selected_current_points;
	std::vector<int> selected_feature_ids;
	std::vector<int> selected_track_counts;
	selected_previous_points.reserve(previous_points.size());
	selected_current_points.reserve(current_points.size());
	selected_feature_ids.reserve(feature_ids.size());
	selected_track_counts.reserve(track_counts.size());
	for (const std::size_t index : indices) {
		const cv::Point2f &point = current_points[index];
		const int x = static_cast<int>(point.x);
		const int y = static_cast<int>(point.y);
		assert(x >= 0 && x < mask.cols);
		assert(y >= 0 && y < mask.rows);
		if (mask.at<unsigned char>(y, x) == 0) {
			continue;
		}
        
		selected_previous_points.push_back(
			previous_points[index]);
		selected_current_points.push_back(
			current_points[index]);
		selected_feature_ids.push_back(
			feature_ids[index]);
		selected_track_counts.push_back(
			track_counts[index]);

        cv::circle(
            mask,
            point,
            static_cast<int>(config_.min_feature_distance),
            cv::Scalar(0),
            -1);
	}
	
	previous_points.swap(selected_previous_points);
	current_points.swap(selected_current_points);
	feature_ids.swap(selected_feature_ids);
	track_counts.swap(selected_track_counts);

	return mask;
}







}   // namespace feature_tracker
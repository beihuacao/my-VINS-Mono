#include <algorithm>
#include <cassert>
#include <numeric>
#include <opencv2/calib3d.hpp>

#include "feature_tracker/feature_tracker.hpp"


namespace feature_tracker
{

FeatureTracker::FeatureTracker(const FeatureTrackerConfig &config, const CameraCalibration &camera_calibration)
    : config_(config),
	  camera_model_(camera_calibration)
{

}

void FeatureTracker::reset()
{
    previous_image_.release();
    previous_points_.clear();
    feature_ids_.clear();
    track_counts_.clear();

	previous_normalized_points_.clear();
    previous_timestamp_ = -1.0;
}


TrackingResult FeatureTracker::process_image(const cv::Mat &gray_image, double timestamp)
{
	if (gray_image.empty())
		throw std::invalid_argument("Input image is empty");

	if (gray_image.type() != CV_8UC1)
		throw std::invalid_argument("FeatureTracker expects a CV_8UC1 image");

	if (!camera_model_.matches_image_size(gray_image.cols, gray_image.rows))
		throw std::invalid_argument("Input image size does not match camera calibration");

    TrackingResult result;
    // 首帧检测
    if (previous_image_.empty() || previous_points_.empty()) {
		initialize_features(gray_image);
		previous_image_ = gray_image.clone();

        result.new_points = previous_points_;
        result.current_points = previous_points_;
        result.feature_ids = feature_ids_;
        result.track_counts = track_counts_;
        result.added_count = previous_points_.size();
        result.is_first_frame = true;

		result.observations = build_observations(
			previous_points_,
			feature_ids_,
			track_counts_,
			timestamp);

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

	// 几何外点删除
	const std::size_t ransac_removed_count = 
		reject_outliers_with_f(
			valid_previous_points,
			valid_current_points,
			valid_feature_ids,
			valid_track_counts);

	const std::size_t ransac_inlier_count = 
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
	const std::size_t spatially_removed_count = ransac_inlier_count - selected_count;

    result.tracked_previous_points = valid_previous_points;
    result.tracked_current_points = valid_current_points;
    result.optical_flow_count = optical_flow_count;
	result.ransac_removed_count = ransac_removed_count;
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

	result.observations = build_observations(
		valid_current_points,
		valid_feature_ids,
		valid_track_counts,
		timestamp);
	
    // 更新内部状态
	previous_image_ = gray_image.clone();
	previous_points_ = valid_current_points;
	feature_ids_ = valid_feature_ids;
	track_counts_ = valid_track_counts;

	
    return result;
}	// end of process_image()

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


std::vector<FeatureObservation> FeatureTracker::build_observations(
    const std::vector<cv::Point2f> &pixel_points,
    const std::vector<int> &feature_ids,
    const std::vector<int> &track_counts,
	double timestamp)
{
	assert(pixel_points.size() == feature_ids.size());
    assert(pixel_points.size() == track_counts.size());

    const std::vector<cv::Point2f> normalized_points =
        camera_model_.pixels_to_normalized(pixel_points);

    assert(normalized_points.size() == pixel_points.size());

	const double delta_time = 
		previous_timestamp_ >= 0.0 ? timestamp - previous_timestamp_ : 0.0;

	std::unordered_map<int, cv::Point2f> current_normalized_points;
	current_normalized_points.reserve(feature_ids.size());

    std::vector<FeatureObservation> observations;
    observations.reserve(pixel_points.size());

    for (std::size_t i = 0; i < pixel_points.size(); ++i) {
        FeatureObservation observation;

        observation.feature_id = feature_ids[i];
        observation.pixel_point = pixel_points[i];
        observation.normalized_point = normalized_points[i];
        observation.track_count = track_counts[i];

		observation.normalized_velocity = cv::Point2f(0.0F, 0.0F);

		const auto previous_iterator = previous_normalized_points_.find(feature_ids[i]);

		if (delta_time > 0.0 && previous_iterator != previous_normalized_points_.end()) {
			observation.normalized_velocity = 
				(normalized_points[i] - previous_iterator->second) / static_cast<float>(delta_time);
		}

        observations.push_back(observation);

		current_normalized_points.emplace(
			feature_ids[i],
			normalized_points[i]);
    }

	previous_normalized_points_.swap(current_normalized_points);

	previous_timestamp_ = timestamp;

    return observations;

}

std::size_t FeatureTracker::reject_outliers_with_f(
    std::vector<cv::Point2f> &previous_points,
    std::vector<cv::Point2f> &current_points,
    std::vector<int> &feature_ids,
    std::vector<int> &track_counts) const
{
	assert(previous_points.size() == current_points.size());
    assert(current_points.size() == feature_ids.size());
    assert(current_points.size() == track_counts.size());

	const std::size_t original_count = current_points.size();

	// 至少有八对匹配，才进行RANSAC F 剔除外点
	if (original_count < 8)
		return 0;

	const std::vector<cv::Point2f> normalized_previous_points = 
		camera_model_.pixels_to_normalized(previous_points);

	const std::vector<cv::Point2f> normalized_current_points = 
		camera_model_.pixels_to_normalized(current_points);

	assert(normalized_previous_points.size() == original_count);
	assert(normalized_current_points.size() == original_count);

	const float virtual_focal_length = 
		static_cast<float>(config_.virtual_focal_length);
	const float virtual_center_x = 
		static_cast<float>(camera_model_.image_width()) / 2.0F;
	const float virtual_center_y = 
		static_cast<float>(camera_model_.image_height()) / 2.0F;

	std::vector<cv::Point2f> virtual_previous_points;
	std::vector<cv::Point2f> virtual_current_points;
	virtual_previous_points.reserve(original_count);
	virtual_current_points.reserve(original_count);

	for (std::size_t i = 0; i < original_count; ++i) {
        const cv::Point2f &previous_normalized =
            normalized_previous_points[i];
        const cv::Point2f &current_normalized =
            normalized_current_points[i];

        virtual_previous_points.emplace_back(
            virtual_focal_length * previous_normalized.x + virtual_center_x,
            virtual_focal_length * previous_normalized.y + virtual_center_y);

        virtual_current_points.emplace_back(
            virtual_focal_length * current_normalized.x + virtual_center_x,
            virtual_focal_length * current_normalized.y + virtual_center_y);
    }

	std::vector<unsigned char> inlier_status;

	const cv::Mat fundamental_matrix = 
		cv::findFundamentalMat(
			virtual_previous_points,
			virtual_current_points,
			cv::FM_RANSAC,
			config_.f_ransac_threshold,
			config_.f_ransac_confidence,
			inlier_status);

	// 几何模型估计失败时，不要误删除整帧特征
	if (fundamental_matrix.empty() || inlier_status.size() != original_count)
		return 0;

	std::vector<cv::Point2f> selected_previous_points;

    std::vector<cv::Point2f> selected_current_points;

    std::vector<int> selected_feature_ids;
    std::vector<int> selected_track_counts;

    selected_previous_points.reserve(original_count);
    selected_current_points.reserve(original_count);
    selected_feature_ids.reserve(original_count);
    selected_track_counts.reserve(original_count);

	for (std::size_t i = 0; i < original_count; ++i) {
        if (inlier_status[i] == 0) {
            continue;
        }
        selected_previous_points.push_back(previous_points[i]);
        selected_current_points.push_back(current_points[i]);
        selected_feature_ids.push_back(feature_ids[i]);
        selected_track_counts.push_back(track_counts[i]);
    }

	previous_points.swap(selected_previous_points);
    current_points.swap(selected_current_points);
    feature_ids.swap(selected_feature_ids);
    track_counts.swap(selected_track_counts);

    return original_count - current_points.size();
}





}   // namespace feature_tracker